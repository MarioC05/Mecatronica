"""Nodo /eltronico_gemelo: copia la postura calibrada del robot real al modelo de Gazebo.
Publica en un controlador propio del gemelo, nunca en /forward_position_controller/commands,
que es la entrada de consignas del robot real."""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

OUTPUT_JOINTS = ['hip_left', 'knee_left', 'hip_right', 'knee_right', 'front_pitch']
REAL_COMMAND_TOPIC = '/forward_position_controller/commands'


def twin_targets(joints, gear_ratio=3.0, swap_sides=False):
    """9 consignas en el orden de controllers_gemelo.yaml: 5 salidas y los 4 piñones."""
    q = [joints[name] for name in OUTPUT_JOINTS]
    if swap_sides:
        # En el URDF, *_left está en -Y (lado derecho mirando a +X): la pata real izquierda va a *_right.
        q = [q[2], q[3], q[0], q[1], q[4]]
    # Mismo acoplamiento que eltronico (GearTransmission.hpp): piñón = 3 · salida.
    return q + [gear_ratio * q[0], gear_ratio * q[1], gear_ratio * q[2], gear_ratio * q[3]]


def update_joints(joints, names, positions):
    """Actualiza las posiciones conocidas; ignora nombres ajenos y valores no finitos."""
    changed = False
    for name, value in zip(names, positions):
        if name in joints and math.isfinite(value):
            joints[name] = float(value)
            changed = True
    return changed


def calibrated_joints(state, servo_map):
    """Convierte ángulos articulares de CERO al convenio en radianes del gemelo."""
    zero = state.get('cero_ir') or {}
    # El gemelo es de solo lectura y puede reproducir la referencia provisional de la TUI.
    if not (zero.get('configured') or zero.get('preview_zero')):
        return {}
    servos = {servo['servo']: servo for servo in state['servos']}
    joints = {}
    for name, number in zip(OUTPUT_JOINTS, servo_map):
        servo = servos.get(number, {})
        angle = servo.get('angle_relative_deg')
        age = servo.get('feedback_age_s')
        if (servo.get('orientation_calibrated') and angle is not None
                and math.isfinite(angle) and age is not None and 0 <= age <= 0.25):
            joints[name] = math.radians(angle)
    return joints


class TwinNode(Node):
    def __init__(self):
        super().__init__('eltronico_gemelo')
        source = self.declare_parameter('source_topic', '/joint_states').value
        target = self.declare_parameter(
            'command_topic', '/gemelo_position_controller/commands').value
        self.gear_ratio = float(self.declare_parameter('gear_ratio', 3.0).value)
        self.swap_sides = bool(self.declare_parameter('swap_sides', True).value)
        calibrated = self.declare_parameter('use_tui_calibration', False).value
        self.servo_map = list(self.declare_parameter('servos', [2, 4, 1, 3]).value)
        if sorted(self.servo_map) != [1, 2, 3, 4]:
            raise ValueError('servos debe ser una permutación de 1 2 3 4')
        if target == REAL_COMMAND_TOPIC:
            raise ValueError(f'{target} manda el robot real: usar el controlador del gemelo')
        self.joints = {name: 0.0 for name in OUTPUT_JOINTS}
        self.received = False
        self.publisher = self.create_publisher(Float64MultiArray, target, 10)
        if calibrated:
            source = '/robot/state'
            self.create_subscription(String, source, self.on_calibrated_state, qos_profile_sensor_data)
        else:
            self.create_subscription(JointState, source, self.on_state, qos_profile_sensor_data)
        self.get_logger().info(f'Gemelo: {source} -> {target} (swap_sides={self.swap_sides})')

    def on_state(self, msg):
        if len(msg.name) != len(msg.position):
            return
        if not update_joints(self.joints, msg.name, msg.position):
            return
        self.publish_targets()

    def on_calibrated_state(self, msg):
        try:
            joints = calibrated_joints(json.loads(msg.data), self.servo_map)
        except (AttributeError, KeyError, TypeError, ValueError):
            return
        if joints:
            self.joints.update(joints)
            self.publish_targets()

    def publish_targets(self):
        if not self.received:
            self.received = True
            self.get_logger().info('Recibido el primer estado del robot')
        self.publisher.publish(Float64MultiArray(data=twin_targets(
            self.joints, self.gear_ratio, self.swap_sides)))


def main(args=None):
    rclpy.init(args=args)
    node = TwinNode()
    mode = node.declare_parameter('physics_mode', 'physics').value
    show_selector = node.declare_parameter('physics_selector', False).value
    try:
        if show_selector or mode == 'imu':
            from .gemelo_fisica import TwinPhysics, run_selector

            physics = TwinPhysics(node, mode)
            if show_selector:
                run_selector(node, physics)
            else:
                rclpy.spin(node)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
