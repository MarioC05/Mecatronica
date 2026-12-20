"""Nodo /eltronico_posicion: consignas de posición articular (rad) -> velocidad de servos continuos.
Entra /forward_position_controller/commands y /robot/state; sale /servos/servoN/set y /joint_states.
front_pitch (5º valor) no tiene feedback: /joint_states repite su última consigna para /eltronico.
Servicios ~/arm, ~/stop, ~/set_zero, ~/calibrate (guarda la referencia en calibration_file).
No usar a la vez que la TUI."""
import json
import math
import os
import time

import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, Float64MultiArray, String
from std_srvs.srv import Trigger

from eltronico_common.posicion import Joint, PositionLoop

JOINT_NAMES = ['hip_left', 'knee_left', 'hip_right', 'knee_right']
FRONT_PITCH = 'front_pitch'


class PositionNode(Node):
    def __init__(self):
        super().__init__('eltronico_posicion')
        p = self.declare_parameter
        # Servo N de /servos/servoN por articulación (orden JOINT_NAMES), indicado por el usuario.
        self.servos = list(p('servos', [2, 4, 1, 3]).value)
        gear_ratio = list(p('gear_ratio', [-3.0] * 4).value)
        motor_sign = list(p('motor_sign', [1] * 4).value)
        initial = list(p('initial_position_deg', [0.0] * 4).value)
        # Por defecto, recorrido verificado (caderas ±3°, rodillas -38..0°). Ampliar sólo validado.
        lower = list(p('lower_limit_deg', [-3.0, -38.0, -3.0, -38.0]).value)
        upper = list(p('upper_limit_deg', [3.0, 0.0, 3.0, 0.0]).value)
        self.rate = p('rate', 20.0).value
        self.auto_zero = p('auto_zero', True).value
        self.max_state_age = p('max_state_age_s', 0.3).value
        topic = p('command_topic', '/forward_position_controller/commands').value
        self.calibration_file = os.path.expanduser(
            p('calibration_file', '~/.config/eltronico/calibracion_posicion.yaml').value)
        tuning = dict(
            kp=p('kp', 0.5).value,
            max_speed=p('max_speed', 0.1).value,
            tolerance=math.radians(p('tolerance_deg', 1.0).value),
            limit_margin=math.radians(p('limit_margin_deg', 3.0).value),
            ramp=math.radians(p('ramp_deg_s', 10.0).value),
            max_error=math.radians(p('max_error_deg', 15.0).value),
        )
        for name, values in (('servos', self.servos), ('gear_ratio', gear_ratio),
                             ('motor_sign', motor_sign), ('initial_position_deg', initial),
                             ('lower_limit_deg', lower), ('upper_limit_deg', upper)):
            if len(values) != 4:
                raise ValueError(f'{name} necesita 4 valores ({", ".join(JOINT_NAMES)})')
        if sorted(self.servos) != [1, 2, 3, 4]:
            raise ValueError('servos debe ser una permutación de 1 2 3 4')
        if not 0 < tuning['max_speed'] <= 1 or not 1 <= self.rate <= 100:
            raise ValueError('max_speed en (0,1] y rate en [1,100] Hz')

        self.loops = [
            PositionLoop(Joint(n, gear_ratio[i], int(motor_sign[i]), math.radians(lower[i]),
                               math.radians(upper[i]), math.radians(initial[i])), **tuning)
            for i, n in enumerate(JOINT_NAMES)]
        self.server_armed = False
        self.requested = False   # el usuario pidió armar a este nodo
        self.fault = None
        self.last_state = None
        self.server_message = ''
        self.arm_requested_at = None
        self.last_arm_sent = None
        self.limit_warned = False
        self.front_pitch = 0.0   # sin sensor: última consigna, en rad
        self.calibration = self.load_calibration()

        self.pub_servo = [self.create_publisher(Float64, f'/servos/servo{n}/set', 10)
                          for n in range(1, 5)]
        self.pub_heartbeat = self.create_publisher(Empty, '/robot/heartbeat/set', 10)
        self.pub_robot = self.create_publisher(String, '/robot/set', 10)
        self.pub_joints = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(String, '/robot/state', self.on_state, 10)
        # Best effort: acepta el publicador de /eltronico y también ros2 topic pub.
        self.create_subscription(Float64MultiArray, topic, self.on_command, qos_profile_sensor_data)
        self.create_service(Trigger, '~/arm', self.srv_arm)
        self.create_service(Trigger, '~/stop', self.srv_stop)
        self.create_service(Trigger, '~/set_zero', self.srv_set_zero)
        self.create_service(Trigger, '~/calibrate', self.srv_calibrate)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            f'Servos por articulación {dict(zip(JOINT_NAMES, self.servos))}; consignas en {topic}. '
            'Límites ' + ', '.join(f'{n} [{lo:g},{hi:g}]°'
                                   for n, lo, hi in zip(JOINT_NAMES, lower, upper)))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------- entradas ----------
    def on_state(self, msg):
        try:
            state = json.loads(msg.data)
            servos = state['servos']
            armed = bool(state['armed'])
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().error(f'/robot/state no válido: {exc}')
            return
        if len(servos) < 4:
            self.halt('El servidor no tiene 4 servos (¿--channels 0 1?)')
            return
        now = self.now()
        for loop, n in zip(self.loops, self.servos):
            s = servos[n - 1]
            age = s.get('feedback_age_s')
            if age is None or age > 0.25 or not loop.joint.measure(s.get('angle_deg'), now):
                if self.requested:
                    self.halt(f'{loop.joint.name}: sin feedback del servo {n}')
        joints = [loop.joint for loop in self.loops]
        if all(j.referenced for j in joints) or any(j.motor_previous is None for j in joints):
            pass
        elif self.calibration:
            for j in joints:
                j.set_reference(self.calibration[j.name])
            self.get_logger().info(
                'Referencia de ' + self.calibration_file + ': ' + ', '.join(
                    f'{j.name}={math.degrees(j.position):.1f}°' for j in joints))
        elif self.auto_zero:
            for j in joints:
                j.set_zero()
            self.get_logger().warn(
                'Cero automático: se asume que el robot arrancó en initial_position_deg. '
                'Si no es así, colocar la postura y llamar a ~/set_zero.')
        if self.server_armed and not armed and self.requested:
            self.requested = False
            self.get_logger().warn(f'El servidor ha desarmado: {state.get("message", "")}')
        self.server_armed = armed
        self.server_message = state.get('message', '')
        self.last_state = now
        self.publish_joints()

    def on_command(self, msg):
        if len(msg.data) < 4:
            self.get_logger().error('La consigna necesita al menos 4 valores (rad)')
            return
        if any(not math.isfinite(v) for v in msg.data[:4]):
            self.get_logger().error('Consigna no finita ignorada')
            return
        if len(msg.data) >= 5 and math.isfinite(msg.data[4]):
            self.front_pitch = msg.data[4]
        clipped = False
        for loop, value in zip(self.loops, msg.data[:4]):
            clipped |= loop.set_target(value)
        if clipped and not self.limit_warned:
            self.get_logger().warn('Consigna recortada a los límites configurados')
        self.limit_warned = clipped

    # ---------- servicios ----------
    def srv_arm(self, _req, res):
        if not all(loop.joint.referenced for loop in self.loops):
            res.success, res.message = False, 'Sin referencia: esperar feedback o llamar a ~/set_zero'
            return res
        self.fault = None
        for loop in self.loops:
            loop.target = None   # mantener la postura actual hasta recibir consigna nueva
            loop.reset()
        # El servidor exige heartbeat reciente: se manda ya y 'arm' después, en tick.
        self.requested = True
        self.arm_requested_at = self.now()
        self.last_arm_sent = None
        self.pub_heartbeat.publish(Empty())
        res.success, res.message = True, 'Armado solicitado; mantiene la postura hasta nueva consigna'
        return res

    def srv_stop(self, _req, res):
        self.halt('Parada solicitada por servicio', fault=False)
        res.success, res.message = True, 'Parado'
        return res

    def srv_set_zero(self, _req, res):
        if self.requested:
            res.success, res.message = False, 'Parar antes de fijar el cero'
            return res
        ok = all(loop.joint.set_zero() for loop in self.loops)
        res.success = ok
        res.message = 'Posición actual = initial_position_deg' if ok else 'Falta feedback de algún servo'
        return res

    def srv_calibrate(self, _req, res):
        if self.requested:
            res.success, res.message = False, 'Parar antes de calibrar'
            return res
        joints = [loop.joint for loop in self.loops]
        if any(j.motor_previous is None for j in joints):
            res.success, res.message = False, 'Falta feedback de algún servo'
            return res
        data = {
            'motor_reference_deg': {j.name: round(float(j.motor_previous), 2) for j in joints},
            'servos': dict(zip(JOINT_NAMES, self.servos)),
            'initial_position_deg': {j.name: round(math.degrees(j.initial), 3) for j in joints},
            'date': time.strftime('%Y-%m-%d %H:%M:%S'),
        }
        try:
            os.makedirs(os.path.dirname(self.calibration_file) or '.', exist_ok=True)
            tmp = self.calibration_file + '.tmp'
            with open(tmp, 'w') as f:
                f.write('# Ángulo de motor (0..360°) con cada articulación en initial_position_deg.\n'
                        '# Generado por ~/calibrate. Repetir si se reengrana algún piñón.\n')
                yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
            os.replace(tmp, self.calibration_file)
        except OSError as exc:
            res.success, res.message = False, f'No se pudo guardar: {exc}'
            return res
        self.calibration = data['motor_reference_deg']
        for j in joints:
            j.set_reference(self.calibration[j.name])
        res.success = True
        res.message = f'Guardado en {self.calibration_file}: {data["motor_reference_deg"]}'
        self.get_logger().info(res.message)
        return res

    def load_calibration(self):
        """Devuelve {articulación: grados de motor} o None (se usa auto_zero)."""
        if not os.path.exists(self.calibration_file):
            self.get_logger().warn(f'Sin calibración en {self.calibration_file}; usar ~/calibrate')
            return None
        try:
            with open(self.calibration_file) as f:
                data = yaml.safe_load(f)
            reference = {n: float(data['motor_reference_deg'][n]) for n in JOINT_NAMES}
            saved = {n: int(v) for n, v in data['servos'].items()}
            saved_initial = {n: float(v) for n, v in data['initial_position_deg'].items()}
        except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError) as exc:
            self.get_logger().error(f'Calibración no válida en {self.calibration_file}: {exc}')
            return None
        # Si cambió el mapa de servos o la postura de referencia, el archivo ya no sirve.
        if saved != dict(zip(JOINT_NAMES, self.servos)) or any(
                abs(saved_initial.get(l.joint.name, math.nan) - math.degrees(l.joint.initial)) > 1e-3
                for l in self.loops):
            self.get_logger().error('La calibración no coincide con servos/initial_position_deg; '
                                    'se ignora. Repetir ~/calibrate')
            return None
        return reference

    # ---------- ciclo ----------
    def halt(self, reason, fault=True):
        for pub in self.pub_servo:
            pub.publish(Float64(data=0.0))
        self.pub_robot.publish(String(data=json.dumps({'op': 'stop', 'message': reason})))
        if self.requested or fault:
            (self.get_logger().error if fault else self.get_logger().info)(reason)
        self.requested = False
        if fault:
            self.fault = reason
        for loop in self.loops:
            loop.command = 0.0

    def tick(self):
        if not self.requested:
            return
        now = self.now()
        if self.last_state is None or now - self.last_state > self.max_state_age:
            self.halt('/robot/state caducado: ¿servidor en marcha?')
            return
        self.pub_heartbeat.publish(Empty())
        if not self.server_armed:
            # El servidor rechaza armar con RPM altas o sin feedback: reintentar hasta 2 s.
            waited = now - self.arm_requested_at
            if waited > 2.0:
                self.halt(f'El servidor no ha armado: {self.server_message}')
            elif waited >= 0.15 and (self.last_arm_sent is None or now - self.last_arm_sent > 0.5):
                self.pub_robot.publish(String(data=json.dumps({'op': 'arm'})))
                self.last_arm_sent = now
            return
        dt = 1.0 / self.rate
        for loop, n in zip(self.loops, self.servos):
            command, fault = loop.step(dt)
            if fault:
                self.halt(fault)
                return
            self.pub_servo[n - 1].publish(Float64(data=float(command)))

    def publish_joints(self):
        if not all(loop.joint.position is not None for loop in self.loops):
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        # /eltronico exige las 5 articulaciones; front_pitch no es una medida real.
        js.name = list(JOINT_NAMES) + [FRONT_PITCH]
        js.position = [loop.joint.position for loop in self.loops] + [self.front_pitch]
        js.velocity = [loop.joint.velocity for loop in self.loops] + [0.0]
        self.pub_joints.publish(js)


def main():
    rclpy.init()
    node = PositionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.halt('Nodo de posición cerrado', fault=False)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
