"""Nodo /eltronico_esquivar: esquiva obstáculos en Gazebo andando por arrastre (modo rueda).
Entradas: IMU (giróscopo) y ultrasonido simulado. Odometría sólo para el registro.
Salida: 5 posiciones en /forward_position_controller/commands (orden de eltronico)."""
import json
import math
from dataclasses import fields

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Float64MultiArray, String

from eltronico_sim.esquivar_arrastre import JOINTS, DragAvoider, DragParams


def world_yaw_rate_deg(msg, bias=(0.0, 0.0, 0.0)):
    """Velocidad de giro vertical: quita el sesgo de cada eje y gira el vector con la inclinación de la IMU."""
    q = msg.orientation
    w = msg.angular_velocity
    wx, wy, wz = w.x - bias[0], w.y - bias[1], w.z - bias[2]
    # Tercera fila de la matriz de rotación cuerpo->mundo.
    r20 = 2 * (q.x * q.z - q.w * q.y)
    r21 = 2 * (q.y * q.z + q.w * q.x)
    r22 = 1 - 2 * (q.x * q.x + q.y * q.y)
    return math.degrees(r20 * wx + r21 * wy + r22 * wz)


def scan_min(msg):
    """Como un HC-SR04: la distancia más corta dentro del cono; None si no hay eco."""
    valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
    return min(valid) if valid else None


class AvoidNode(Node):
    def __init__(self):
        super().__init__('eltronico_esquivar')
        params = DragParams()
        for f in fields(DragParams):
            default = getattr(params, f.name)
            setattr(params, f.name, type(default)(self.declare_parameter(f.name, default).value))
        self.rate = float(self.declare_parameter('rate', 50.0).value)
        self.log_path = str(self.declare_parameter('log_file', '').value)
        self.params = params
        self.core = None
        self.range = None
        self.range_stamp = None
        self.gyro_deg = 0.0          # giro vertical integrado con los sellos de la IMU
        self.imu_stamp = None
        # Sesgo por eje (rad/s), medido quieto en CALIBRATE: con el robot inclinado el sesgo
        # vertical cambia, así que se resta antes de girar el vector.
        self.body_bias = (0.0, 0.0, 0.0)
        self.bias_sum = [0.0, 0.0, 0.0]
        self.bias_n = 0
        self.odom = None
        self.joints = {}
        self.last_time = None
        self.last_state = None
        self.log = open(self.log_path, 'w', encoding='utf-8') if self.log_path else None
        self.log_count = 0
        self.pub = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        self.state_pub = self.create_publisher(String, '/eltronico_esquivar/state', 10)
        # Cola larga: la IMU llega a 1 kHz y perder muestras vuelve a falsear la integración.
        imu_qos = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, '/eltronico/imu', self._imu, imu_qos)
        self.create_subscription(LaserScan, '/eltronico/ultrasonido', self._scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/eltronico/odom', self._odom, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._joints, 10)
        self.create_timer(1.0 / self.rate, self._cycle)

    def _imu(self, msg):
        # Integra aquí, con el sello de cada medida: no depende de que el ciclo de control vaya a tiempo.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.core is not None and self.core.state == 'CALIBRATE':
            w = msg.angular_velocity
            self.bias_sum = [self.bias_sum[0] + w.x, self.bias_sum[1] + w.y, self.bias_sum[2] + w.z]
            self.bias_n += 1
        if self.imu_stamp is not None and 0.0 < stamp - self.imu_stamp < 0.5:
            self.gyro_deg += world_yaw_rate_deg(msg, self.body_bias) * (stamp - self.imu_stamp)
        self.imu_stamp = stamp

    def _scan(self, msg):
        self.range = scan_min(msg)
        self.range_stamp = self.get_clock().now()

    def _odom(self, msg):
        self.odom = msg

    def _joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.joints[name] = pos

    def _cycle(self):
        now = self.get_clock().now()
        if self.core is None:
            # Arranca desde la postura medida para no dar saltos.
            if self.imu_stamp is None or not all(j in self.joints for j in JOINTS):
                return
            self.core = DragAvoider(self.params, [self.joints[j] for j in JOINTS])
            self.last_time = now
            self.get_logger().info('Pose de arrastre: retráctil recogida y caderas a %.0f°' % self.params.hip_deg)
            return
        if now <= self.last_time:
            return
        self.last_time = now
        # Un eco de más de 0,5 s se considera perdido.
        rng = self.range
        if self.range_stamp is None or (now - self.range_stamp).nanoseconds > 5e8:
            rng = None
        measured = [self.joints[j] for j in JOINTS[:4]]
        q = self.core.step(now.nanoseconds * 1e-9, rng, self.gyro_deg, measured)
        if self.last_state == 'CALIBRATE' and self.core.state != 'CALIBRATE' and self.bias_n:
            # A partir de aquí el sesgo se quita por eje en la integración, no en el núcleo.
            self.body_bias = tuple(v / self.bias_n for v in self.bias_sum)
            self.core.bias = 0.0
            self.get_logger().info('Sesgo del giróscopo (°/s): %.2f %.2f %.2f' % tuple(
                math.degrees(v) for v in self.body_bias))
        self.pub.publish(Float64MultiArray(data=q))
        if self.core.state != self.last_state:
            self.get_logger().info('Estado %s (rumbo %.1f°, ultrasonido %s)' % (
                self.core.state, self.core.heading, 'sin eco' if rng is None else '%.2f m' % rng))
            self.last_state = self.core.state
        row = {'t': round(now.nanoseconds * 1e-9, 2), 'state': self.core.state,
               'heading_imu': round(self.core.heading, 1),
               'range_m': None if rng is None else round(rng, 3),
               'cmd_deg': [round(math.degrees(v), 1) for v in q],
               'meas_deg': [round(math.degrees(v), 1) for v in measured]}
        if getattr(self.core, 'leg_gain', None) is not None:
            # Giro del cuerpo por grado de rodilla (izq., der.) y pasos del ciclo actual.
            row['leg_gain'] = [round(g, 4) for g in self.core.leg_gain]
            row['steps_deg'] = [round(self.core.step_l, 1), round(self.core.step_r, 1)]
        if self.odom is not None:
            o = self.odom.pose.pose
            qo = o.orientation
            row.update({'x': round(o.position.x, 3), 'y': round(o.position.y, 3), 'z': round(o.position.z, 3),
                        'yaw': round(math.degrees(math.atan2(2 * (qo.w * qo.z + qo.x * qo.y),
                                                             1 - 2 * (qo.y * qo.y + qo.z * qo.z))), 1),
                        'pitch': round(math.degrees(math.asin(max(-1, min(1, 2 * (qo.w * qo.y - qo.z * qo.x))))), 1),
                        'roll': round(math.degrees(math.atan2(2 * (qo.w * qo.x + qo.y * qo.z),
                                                              1 - 2 * (qo.x * qo.x + qo.y * qo.y))), 1)})
        self.log_count += 1
        if self.log_count % 10 == 0:
            self.state_pub.publish(String(data=json.dumps(row)))
            if self.log:
                self.log.write(json.dumps(row) + '\n')
                self.log.flush()

    def destroy_node(self):
        if self.log:
            self.log.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AvoidNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
