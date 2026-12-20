"""Nodo /eltronico_cubo: comprueba EN DIRECTO, durante toda la simulación, que Eltronico cabe en el cubo
de 250 mm. Usa cubo.py del gemelo (geometría visual del CAD, caja alineada con la base: conservador).

Se evalúa cada postura de /joint_states en cuanto alguna articulación se mueve más de `paso_deg` desde la
última evaluada (así no se salta posturas entre muestras), y como mucho cada `periodo_min_s`.
Publica /eltronico_cubo/state (JSON) y, con `registro`, escribe un registro que se puede re-verificar:
    ros2 run eltronico_sim verificar_cubo registro.jsonl --stl-peor peor/
"""
import json
import math
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from eltronico_sim.cubo import ARTICULACIONES, LADO_MM, Registro, caja_mm
from eltronico_sim.geometry import Model

AXES = 'XYZ'


class CubeTracker:
    """Caja actual, máximo acumulado (total y por modo) y posturas fuera. Sin ROS para probarlo."""

    def __init__(self, model, side_mm=LADO_MM, step_deg=2.0, registro=None):
        self.model, self.side, self.step = model, side_mm, step_deg
        self.registro = registro
        self.last_pose = None
        self.current = None
        self.max = np.zeros(3)
        self.by_mode = {}
        self.outside = 0
        self.samples = 0
        self.worst = None              # (tamaño máx., t, modo, postura)
        self.first_out = None

    def moved(self, pose_deg):
        return self.last_pose is None or any(
            abs(pose_deg[j] - self.last_pose[j]) >= self.step for j in pose_deg)

    def evaluate(self, t, pose_deg, mode=None):
        if self.registro is not None:
            record = self.registro.postura(t, pose_deg, modo=mode)
            low, high = np.asarray(record['caja_mm']['min']), np.asarray(record['caja_mm']['max'])
            size = high - low
        else:
            low, high, size = caja_mm(self.model, pose_deg)
        self.last_pose = dict(pose_deg)
        fits = bool(np.all(size <= self.side + 1e-9))
        self.current = {'t': round(t, 2), 'size': size, 'low': low, 'high': high, 'fits': fits}
        self.max = np.maximum(self.max, size)
        if mode:
            self.by_mode[mode] = np.maximum(self.by_mode.get(mode, np.zeros(3)), size)
        self.samples += 1
        if not fits:
            self.outside += 1
            if self.first_out is None:
                self.first_out = {'t': round(t, 2), 'mode': mode, 'size': np.round(size, 1).tolist()}
        if self.worst is None or size.max() > self.worst[0]:
            self.worst = (float(size.max()), round(t, 2), mode, {k: round(v, 1) for k, v in pose_deg.items()})
        return self.current

    def state(self):
        cur = self.current
        r = lambda a: np.round(a, 1).tolist()
        return {'side_mm': self.side, 'samples': self.samples, 'outside': self.outside,
                'fits_always': self.samples > 0 and self.outside == 0,
                'now': None if cur is None else {'t': cur['t'], 'size': r(cur['size']), 'fits': cur['fits'],
                                                 'low': r(cur['low']), 'high': r(cur['high'])},
                'max': r(self.max), 'margin_mm': round(self.side - float(self.max.max()), 1),
                'axis_max': AXES[int(np.argmax(self.max))],
                'by_mode': {m: r(v) for m, v in self.by_mode.items()}, 'first_out': self.first_out,
                'worst': None if self.worst is None else {'size': round(self.worst[0], 1), 't': self.worst[1],
                                                          'mode': self.worst[2], 'pose_deg': self.worst[3]}}


class CubeNode(Node):
    def __init__(self):
        super().__init__('eltronico_cubo')
        p = self.declare_parameter
        urdf = p('urdf', '').value or str(Path(get_package_share_directory('eltronico')) / 'urdf' / 'eltronico.urdf')
        step = float(p('paso_deg', 2.0).value)
        self.min_period = float(p('periodo_min_s', 0.02).value)
        path = p('registro', '').value
        model = Model(urdf)
        registro = Registro(path, urdf, model, origen='eltronico_sim cubo_sim') if path else None
        self.tracker = CubeTracker(model, step_deg=step, registro=registro)
        self.mode = None
        self.last_eval = None
        self.pub = self.create_publisher(String, '/eltronico_cubo/state', 10)
        self.create_subscription(JointState, '/joint_states', self._joints, 50)
        self.create_subscription(String, '/eltronico_andar/state', self._mode, 10)
        self.create_timer(0.2, self._report)
        self.get_logger().info(f'Cubo {LADO_MM:.0f} mm: {urdf}' + (f', registro {path}' if path else ''))

    def _mode(self, msg):
        try:
            s = json.loads(msg.data)
            self.mode = s.get('sim_mode') or s.get('mode')
        except ValueError:
            pass

    def _joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(j in pos for j in ARTICULACIONES):
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = {j: math.degrees(pos[j]) for j in ARTICULACIONES}
        if self.last_eval is not None and t - self.last_eval < self.min_period:
            return
        if self.tracker.moved(pose):
            self.last_eval = t
            cur = self.tracker.evaluate(t, pose, self.mode)
            if not cur['fits'] and self.tracker.outside == 1:
                self.get_logger().warn(f'FUERA del cubo en t={t:.1f} s ({self.mode}): '
                                       f'{np.round(cur["size"], 1).tolist()} mm')

    def _report(self):
        self.pub.publish(String(data=json.dumps(self.tracker.state(), ensure_ascii=False)))

    def close(self):
        if self.tracker.registro is not None:
            summary = self.tracker.registro.cerrar()
            self.get_logger().info(f'Registro cerrado: {summary}')


def main():
    rclpy.init()
    node = CubeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
