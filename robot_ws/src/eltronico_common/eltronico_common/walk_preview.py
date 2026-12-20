"""Panel de pruebas para el lifecycle y las consignas de WALK en simulación."""
import curses
import math
import os
import threading
import time

import rclpy
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray


COMMAND_TOPIC = '/forward_position_controller/commands'
JOINTS = ('Cadera izq.', 'Rodilla izq.', 'Cadera der.', 'Rodilla der.', 'Apoyo delantero')


def require_simulation_domain():
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if (not domain.isdecimal() or not 1 <= int(domain) <= 232
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise SystemExit('Usa un dominio aislado para la simulación: ROS_DOMAIN_ID=92 '
                         'ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST.')


class WalkPreview:
    def __init__(self, node):
        self.node = node
        self.state = self.behavior = 'desconocido'
        self.simulation_seen = 0.0
        self.angle_stamp = 0.0
        self.angles = None
        self.message = 'Esperando /eltronico.'
        self.calls = {}
        self.get_state = node.create_client(GetState, '/eltronico/get_state')
        self.change_state = node.create_client(ChangeState, '/eltronico/change_state')
        self.get_parameters = node.create_client(GetParameters, '/eltronico/get_parameters')
        self.set_parameters = node.create_client(SetParameters, '/eltronico/set_parameters')
        node.create_subscription(Float64MultiArray, COMMAND_TOPIC, self.on_angles, qos_profile_sensor_data)
        node.create_timer(.25, self.poll)

    def call(self, kind, client, request, done):
        pending = self.calls.get(kind)
        if pending and not pending.done():
            return False
        if not client.service_is_ready():
            return False
        future = client.call_async(request)
        self.calls[kind] = future

        def response(result):
            try:
                done(result.result())
            except Exception as exc:
                self.message = f'Error de ROS: {exc}'

        future.add_done_callback(response)
        return True

    def poll(self):
        def read_state(response):
            self.state = response.current_state.label

        self.call('state', self.get_state, GetState.Request(), read_state)
        request = GetParameters.Request(names=['use_sim_time', 'behavior'])
        self.call('parameters', self.get_parameters, request, self.update_parameters)
        if not self.get_state.service_is_ready():
            self.state = 'desconectado'

    def update_parameters(self, response):
        if len(response.values) == 2:
            simulation, behavior = response.values
            self.simulation_seen = (time.monotonic() if simulation.type == ParameterType.PARAMETER_BOOL
                                    and simulation.bool_value else 0.0)
            self.behavior = behavior.string_value or 'desconocido'

    def on_angles(self, message):
        if len(message.data) == len(JOINTS) and all(math.isfinite(angle) for angle in message.data):
            self.angles = tuple(math.degrees(angle) for angle in message.data)
            self.angle_stamp = time.monotonic()

    def current_angles(self):
        return self.angles if time.monotonic() - self.angle_stamp < .5 else None

    def simulation_available(self, *, requires_clock):
        names = {name for name, _ in self.node.get_node_names_and_namespaces()}
        if names & {'eltronico_devices', 'eltronico_posicion'}:
            self.message = 'Dominio ocupado por el servidor de motores o el nodo de posición.'
            return False
        if time.monotonic() - self.simulation_seen > 1.0:
            self.message = 'Esperando /eltronico con use_sim_time activado.'
            return False
        if requires_clock and self.node.count_publishers('/clock') == 0:
            self.message = 'Esperando el reloj de Gazebo en /clock.'
            return False
        return True

    def transition(self, transition, source, destination):
        if not self.simulation_available(requires_clock=destination == 'active'):
            return
        if self.state != source:
            self.message = f'Para pasar a {destination}, el nodo debe estar en {source}.'
            return
        request = ChangeState.Request(transition=Transition(id=transition))

        def response(reply):
            self.message = (f'Transición a {destination} solicitada.' if reply.success
                            else f'El nodo rechazó la transición a {destination}.')

        if not self.call('command', self.change_state, request, response):
            self.message = 'Servicio de lifecycle no disponible o petición pendiente.'

    def set_behavior(self, behavior):
        if not self.simulation_available(requires_clock=behavior == 'walk'):
            return
        if self.state != 'active':
            self.message = 'Activa el lifecycle antes de cambiar el comportamiento.'
            return
        parameter = Parameter('behavior', value=behavior).to_parameter_msg()
        request = SetParameters.Request(parameters=[parameter])

        def response(reply):
            if reply.results and reply.results[0].successful:
                self.message = f'Comportamiento solicitado: {behavior.upper()}.'
            else:
                self.message = reply.results[0].reason if reply.results else 'Petición sin respuesta.'

        if not self.call('command', self.set_parameters, request, response):
            self.message = 'Servicio de parámetros no disponible o petición pendiente.'


def screen(stdscr, preview):
    curses.curs_set(0)
    stdscr.timeout(80)
    frozen = None
    transitions = {
        'c': (Transition.TRANSITION_CONFIGURE, 'unconfigured', 'inactive'),
        'a': (Transition.TRANSITION_ACTIVATE, 'inactive', 'active'),
        'd': (Transition.TRANSITION_DEACTIVATE, 'active', 'inactive'),
    }
    while True:
        stdscr.erase()
        height, width = stdscr.getmaxyx()

        def put(row, line):
            if row < height - 1 and width > 2:
                stdscr.addnstr(row, 1, line, width - 2)

        put(0, 'ELTRONICO | WALK EN GAZEBO')
        put(2, f'Lifecycle: {preview.state} | Comportamiento: {preview.behavior.upper()}')
        angles = frozen if frozen is not None else preview.current_angles()
        if angles is None:
            put(4, 'Esperando consignas de /forward_position_controller/commands.')
        else:
            put(4, 'Consigna capturada [°]' if frozen is not None else 'Consigna en directo [°]')
            for row, (joint, angle) in enumerate(zip(JOINTS, angles), 5):
                put(row, f'{joint:<18} {angle:+7.2f}')
        put(11, 'C: configurar | A: activar | D: desactivar')
        put(12, 'W: WALK | I o Espacio: IDLE | F: capturar / volver al directo | Q: salir')
        put(14, preview.message)
        stdscr.refresh()
        code = stdscr.getch()
        key = chr(code).lower() if 0 <= code < 128 else ''
        if key in ('q', '\x03'):
            return
        if key in transitions:
            preview.transition(*transitions[key])
        elif key in ('w', 'i', ' '):
            preview.set_behavior('walk' if key == 'w' else 'idle')
        elif key == 'f':
            frozen = preview.current_angles() if frozen is None else None


def run():
    node = rclpy.create_node('eltronico_tui_walk')
    preview = WalkPreview(node)

    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()

    def wait_command():
        pending = preview.calls.get('command')
        if pending and not pending.done():
            arrived = threading.Event()
            pending.add_done_callback(lambda _: arrived.set())
            arrived.wait(.5)

    try:
        curses.wrapper(screen, preview)
    finally:
        wait_command()
        if rclpy.ok() and preview.state == 'active':
            preview.set_behavior('idle')
            wait_command()
        rclpy.try_shutdown()
        thread.join(timeout=2)
        node.destroy_node()
