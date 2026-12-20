"""Nodo /eltronico_mando: deslizadores (joint_state_publisher_gui) -> consignas del nodo posicion.
Las articulaciones sin tocar se mandan con su medida actual, para que no salten a la posición
del deslizador. No arma el robot: hay que llamar a /eltronico_posicion/arm.
En modo simulación (/gemelo/modo) no manda nada al robot real."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from eltronico_gemelo.modo_gemelo import MODE_QOS, MODE_TOPIC, TWIN, parse_mode

JOINTS = ['hip_left', 'knee_left', 'hip_right', 'knee_right']


def read_joints(msg):
    """Posiciones finitas de JOINTS que trae un JointState."""
    if len(msg.name) != len(msg.position):
        return {}
    return {name: float(value) for name, value in zip(msg.name, msg.position)
            if name in JOINTS and math.isfinite(value)}


class SliderCommand:
    """Decide qué consigna mandar. Sin ROS, para probarlo."""

    def __init__(self, threshold_rad):
        self.threshold = threshold_rad
        self.baseline = None
        self.touched = set()
        self.last_sent = None

    def update(self, sliders, measured):
        """Devuelve la consigna [hip_left, knee_left, hip_right, knee_right] o None."""
        if any(name not in sliders for name in JOINTS):
            return None
        if self.baseline is None:
            # La primera lectura es la posición inicial de los deslizadores: no se manda.
            self.baseline = dict(sliders)
            return None
        for name in JOINTS:
            if abs(sliders[name] - self.baseline[name]) > self.threshold:
                self.touched.add(name)
        if not self.touched:
            return None
        if any(name not in self.touched and name not in measured for name in JOINTS):
            return None
        command = [sliders[n] if n in self.touched else measured[n] for n in JOINTS]
        if self.last_sent is not None and all(
                abs(a - b) <= self.threshold for a, b in zip(command, self.last_sent)):
            return None
        self.last_sent = command
        return command


class SliderNode(Node):
    def __init__(self):
        super().__init__('eltronico_mando')
        slider_topic = self.declare_parameter('slider_topic', '/mando/joint_states').value
        state_topic = self.declare_parameter('state_topic', '/joint_states').value
        command_topic = self.declare_parameter(
            'command_topic', '/forward_position_controller/commands').value
        threshold = math.radians(float(self.declare_parameter('threshold_deg', 0.2).value))
        self.threshold = threshold
        self.logic = SliderCommand(threshold)
        self.mode = TWIN
        self.measured = {}
        self.publisher = self.create_publisher(Float64MultiArray, command_topic, 10)
        self.create_subscription(JointState, state_topic, self.on_state, qos_profile_sensor_data)
        self.create_subscription(JointState, slider_topic, self.on_slider, 10)
        self.create_subscription(String, MODE_TOPIC, self.on_mode, MODE_QOS)
        self.get_logger().info(f'Mando: {slider_topic} -> {command_topic} (armar con /eltronico_posicion/arm)')

    def on_state(self, msg):
        self.measured.update(read_joints(msg))

    def on_mode(self, msg):
        mode = parse_mode(msg.data)
        if mode is None or mode == self.mode:
            return
        self.mode = mode
        # Al volver al robot real, los deslizadores movidos en simulación no cuentan como consigna.
        self.logic = SliderCommand(self.threshold)
        self.get_logger().info('Robot real: ' + ('recibe los deslizadores' if mode == TWIN
                                                 else 'NO recibe nada (simulación)'))

    def on_slider(self, msg):
        if self.mode != TWIN:
            return
        command = self.logic.update(read_joints(msg), self.measured)
        if command is None:
            return
        self.publisher.publish(Float64MultiArray(data=command))
        self.get_logger().info('Consigna (°): ' + ', '.join(
            f'{n}={math.degrees(v):.1f}' for n, v in zip(JOINTS, command)))


def main(args=None):
    rclpy.init(args=args)
    node = SliderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Con Ctrl+C, ROS puede estar ya apagado: entonces no se destruye nada.
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
