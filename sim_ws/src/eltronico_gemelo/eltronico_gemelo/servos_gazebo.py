"""Nodo /eltronico_servos_gazebo: hace de servidor de servos en Gazebo, con la misma interfaz
que el real (/servos/servoN/set, /robot/set, /robot/state) y mueve las patas por VELOCIDAD.
Modelo ideal del servo de --simulate: sin par real, holgura ni retardo del PWM."""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, Float64MultiArray, String

LEG_JOINTS = ['hip_left', 'knee_left', 'hip_right', 'knee_right']
SPAN_US = 220.0        # desvío de pulso a mando 1
STOP_ZONE_US = 20.0    # desvío por debajo del cual el motor no gira
MAX_RPM = 120.0        # rpm del motor a mando 1


def servo_rpm(command, deadband_us=25.0):
    """rpm del motor para un mando -1..1, igual que speed_pulse + SimFeedback de servos_tui."""
    if abs(command) < 1e-9:
        return 0.0
    command = max(-1.0, min(1.0, command))
    offset = min(deadband_us + (SPAN_US - deadband_us) * abs(command), 500.0)
    if offset <= STOP_ZONE_US:
        return 0.0
    return math.copysign(offset / SPAN_US * MAX_RPM, command)


def joint_speed(command, gear_ratio, deadband_us=25.0):
    """rad/s de la articulación para un mando del servo."""
    return math.radians(servo_rpm(command, deadband_us) * 6.0 / gear_ratio)


def motor_angle(joint_position, gear_ratio):
    """Lectura del feedback del motor (0..360 °) para una posición articular en rad."""
    return math.degrees(joint_position * gear_ratio) % 360.0


class SimServer:
    """Armado, heartbeat y mandos como Control de servos_tui.py. Sin ROS, para probarlo."""

    def __init__(self, n_servos=4, limit=1.0, heartbeat_timeout=0.5):
        self.commands = [0.0] * n_servos
        self.armed = False
        self.message = 'Desarmado'
        self.limit = limit
        self.heartbeat_timeout = heartbeat_timeout
        self.last_heartbeat = None

    def stop(self, message='Parada solicitada'):
        self.commands = [0.0] * len(self.commands)
        self.armed = False
        self.message = message

    def arm(self, now, feedback_ok, rpms):
        if not feedback_ok:
            self.message = 'Falta feedback: movimiento bloqueado.'
        elif any(abs(r) > 4 for r in rpms):
            self.message = 'RPM altas: el motor no está parado.'
        else:
            self.commands = [0.0] * len(self.commands)
            self.armed = True
            self.last_heartbeat = now
            self.message = 'Habilitado (Gazebo).'

    def heartbeat(self, now):
        self.last_heartbeat = now

    def set_command(self, i, value):
        """False si se rechaza (mismo criterio que set_speed del servidor real)."""
        if not math.isfinite(value) or abs(value) > self.limit:
            return False
        if self.armed:
            self.commands[i] = value
        return True

    def check(self, now):
        if self.armed and (self.last_heartbeat is None
                           or now - self.last_heartbeat > self.heartbeat_timeout):
            self.stop('Parada: interfaz sin respuesta.')


class GazeboServosNode(Node):
    def __init__(self):
        super().__init__('eltronico_servos_gazebo')
        p = self.declare_parameter
        # Servo N por articulación (orden LEG_JOINTS); igual que `servos` del nodo de posición.
        self.servos = list(p('servos', [2, 4, 1, 3]).value)
        # Engranaje físico 36/12, que invierte el giro. Los ejes mimic del URDF (+3) no se usan.
        self.gear_ratio = list(p('gear_ratio', [-3.0] * 4).value)
        self.deadband_us = p('deadband_us', 25.0).value
        self.rate = p('rate', 50.0).value
        if sorted(self.servos) != [1, 2, 3, 4] or len(self.gear_ratio) != 4:
            raise ValueError('servos debe ser una permutación de 1 2 3 4 y gear_ratio tener 4 valores')
        self.server = SimServer(4, p('limit', 1.0).value)
        self.positions = None
        self.velocities = [0.0] * 4
        self.joints_stamp = None

        self.pub_state = self.create_publisher(String, '/robot/state', 10)
        self.pub_servo_state = [self.create_publisher(String, f'/servos/servo{n}/state', 10)
                                for n in range(1, 5)]
        self.pub_velocity = self.create_publisher(
            Float64MultiArray, '/leg_velocity_controller/commands', 10)
        self.pub_front_pitch = self.create_publisher(
            Float64MultiArray, '/front_pitch_controller/commands', 10)
        for n in range(1, 5):
            self.create_subscription(Float64, f'/servos/servo{n}/set',
                                     lambda m, i=n - 1: self.on_servo_command(i, m.data), 10)
        self.create_subscription(String, '/robot/set', self.on_robot_command, 10)
        self.create_subscription(Empty, '/robot/heartbeat/set',
                                 lambda _m: self.server.heartbeat(self.now()), 10)
        self.create_subscription(Empty, '/robot/stop/set',
                                 lambda _m: self.server.stop('Parada ROS'), 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/forward_position_controller/commands',
                                 self.on_position_command, qos_profile_sensor_data)
        self.create_timer(1.0 / self.rate, self.tick)
        self.create_timer(0.05, self.publish_state)
        self.get_logger().info(
            f'Servos simulados en Gazebo {dict(zip(LEG_JOINTS, self.servos))}, relación '
            f'{self.gear_ratio}, margen {self.deadband_us:g} µs. Mando por VELOCIDAD.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------- entradas ----------
    def on_servo_command(self, i, value):
        if not self.server.set_command(i, value):
            self.get_logger().error('Velocidad fuera de rango')

    def on_robot_command(self, msg):
        try:
            data = json.loads(msg.data)
            op = data['op']
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().error(f'/robot/set no válido: {exc}')
            return
        if op == 'stop':
            self.server.stop(data.get('message', 'Parada ROS'))
        elif op == 'arm':
            now = self.now()
            rpms = [s['rpm'] or 0.0 for s in self.servo_states(now)]
            self.server.arm(now, self.feedback_fresh(now), rpms)
        else:
            self.get_logger().warn(f'Operación {op} no disponible en Gazebo')

    def on_joints(self, msg):
        index = {n: i for i, n in enumerate(msg.name)}
        if not all(n in index for n in LEG_JOINTS) or len(msg.position) != len(msg.name):
            return
        self.positions = [msg.position[index[n]] for n in LEG_JOINTS]
        if len(msg.velocity) == len(msg.name):
            self.velocities = [msg.velocity[index[n]] for n in LEG_JOINTS]
        self.joints_stamp = self.now()

    def on_position_command(self, msg):
        # La palanca es un microservo de POSICIÓN (PCA4): se reenvía la consigna tal cual.
        if len(msg.data) >= 5 and math.isfinite(msg.data[4]):
            angle = max(0.0, min(math.pi / 2, msg.data[4]))
            self.pub_front_pitch.publish(Float64MultiArray(data=[angle]))

    # ---------- salidas ----------
    def feedback_fresh(self, now):
        return self.joints_stamp is not None and now - self.joints_stamp <= 0.25

    def servo_states(self, now):
        """Estado por servo (índice servo-1) con los campos que usa el nodo de posición."""
        states = [None] * 4
        fresh = self.feedback_fresh(now)
        for j, n in enumerate(self.servos):
            angle = rpm = None
            if fresh:
                angle = motor_angle(self.positions[j], self.gear_ratio[j])
                rpm = math.degrees(self.velocities[j] * self.gear_ratio[j]) / 6.0
            states[n - 1] = dict(
                servo=n, joint=LEG_JOINTS[j], command=self.server.commands[n - 1],
                angle_deg=angle, rpm=rpm, feedback_ok=fresh,
                feedback_age_s=None if self.joints_stamp is None else max(0.0, now - self.joints_stamp))
        return states

    def publish_state(self):
        servos = self.servo_states(self.now())
        state = dict(simulate='gazebo', armed=self.server.armed, message=self.server.message,
                     fault=None, servos=servos)
        self.pub_state.publish(String(data=json.dumps(state, allow_nan=False)))
        for pub, s in zip(self.pub_servo_state, servos):
            pub.publish(String(data=json.dumps(s, allow_nan=False)))

    def tick(self):
        now = self.now()
        self.server.check(now)
        if self.server.armed and not self.feedback_fresh(now):
            self.server.stop('Parada: feedback perdido.')
        speeds = [joint_speed(self.server.commands[n - 1], self.gear_ratio[j], self.deadband_us)
                  for j, n in enumerate(self.servos)]
        self.pub_velocity.publish(Float64MultiArray(data=speeds))


def main():
    rclpy.init()
    node = GazeboServosNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub_velocity.publish(Float64MultiArray(data=[0.0] * 4))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
