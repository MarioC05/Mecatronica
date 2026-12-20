"""Copia del URDF de `eltronico` adaptada al gemelo. El archivo original no se modifica.
El cuerpo se sujeta al mundo con articulaciones virtuales: altura (body_z) e inclinación
(imu_pitch, imu_roll). Se quitan las colisiones: el gemelo copia posturas, no simula choques."""
import math
import re
import xml.etree.ElementTree as ET

import numpy as np

CONTROLLERS_MARKER = '$(find eltronico)/config/controllers.yaml'
IMU_JOINTS = ['imu_pitch', 'imu_roll']
BODY_Z_JOINT = 'body_z'
VIRTUAL_JOINTS = IMU_JOINTS + [BODY_Z_JOINT]

_TINY_INERTIAL = ('<inertial><mass value="0.001"/>'
                  '<inertia ixx="1e-7" ixy="0" ixz="0" iyy="1e-7" iyz="0" izz="1e-7"/></inertial>')

# Mundo -> altura (Z) -> pitch (Y) -> roll (X) -> base: R = Ry·Rx, el mismo convenio que el
# roll/pitch que calcula el servidor con el acelerómetro. Pivote en el origen de base.
_IMU_CHAIN = f'''
  <link name="world"/>
  <link name="body_z_link">{_TINY_INERTIAL}</link>
  <link name="imu_pitch_link">{_TINY_INERTIAL}</link>
  <link name="imu_roll_link">{_TINY_INERTIAL}</link>
  <joint name="body_z" type="prismatic">
    <parent link="world"/><child link="body_z_link"/>
    <axis xyz="0 0 1"/><limit lower="-0.3" upper="0.3" effort="500" velocity="5"/>
  </joint>
  <joint name="imu_pitch" type="revolute">
    <parent link="body_z_link"/><child link="imu_pitch_link"/>
    <axis xyz="0 1 0"/><limit lower="-1.5708" upper="1.5708" effort="200" velocity="10"/>
  </joint>
  <joint name="imu_roll" type="revolute">
    <parent link="imu_pitch_link"/><child link="imu_roll_link"/>
    <axis xyz="1 0 0"/><limit lower="-1.5708" upper="1.5708" effort="200" velocity="10"/>
  </joint>
  <joint name="imu_base_fixed" type="fixed">
    <parent link="imu_roll_link"/><child link="base"/>
  </joint>
'''

_IMU_CONTROL = ''.join(
    f'''
    <joint name="{name}">
      <command_interface name="position" />
      <state_interface name="position" />
      <state_interface name="velocity" />
    </joint>''' for name in VIRTUAL_JOINTS)


def build_twin_urdf(urdf_text, controllers_yaml):
    """Devuelve el URDF del gemelo. Lanza RuntimeError si el original no tiene lo esperado."""
    for marker in (CONTROLLERS_MARKER, '</ros2_control>', '</robot>'):
        if urdf_text.count(marker) != 1:
            raise RuntimeError(f'No se encuentra una única vez «{marker}» en el URDF')
    text = urdf_text.replace(CONTROLLERS_MARKER, str(controllers_yaml))
    text = re.sub(r'<collision\b.*?</collision>', '', text, flags=re.S)
    # Los sensores de contacto dependen de colisiones que ya no existen.
    text = re.sub(r'<sensor\b[^>]*type="contact".*?</sensor>', '', text, flags=re.S)
    text = text.replace('</ros2_control>', _IMU_CONTROL + '\n  </ros2_control>')
    return text.replace('</robot>', _IMU_CHAIN + '</robot>')


def _rpy(values):
    r, p, y = values
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_rotation(axis, angle):
    x, y, z = axis
    c, s, t = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return np.array([[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                     [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                     [t * x * z - s * y, t * y * z + s * x, t * z * z + c]])


def _origin(element):
    o = element.find('origin') if element is not None else None
    xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
    rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
    return np.array(xyz), _rpy(rpy)


def _shape_points(geometry):
    """Puntos de la forma en su marco y radio a restar: esquinas de cajas, bordes de cilindros."""
    if geometry.tag == 'box':
        sx, sy, sz = (float(v) / 2 for v in geometry.get('size').split())
        return np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)]), 0.0
    if geometry.tag == 'sphere':
        return np.zeros((1, 3)), float(geometry.get('radius'))
    if geometry.tag == 'cylinder':
        r, h = float(geometry.get('radius')), float(geometry.get('length')) / 2
        a = np.linspace(0.0, 2 * math.pi, 16, endpoint=False)
        ring = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
        return np.vstack([np.column_stack([ring, np.full(16, z)]) for z in (-h, h)]), 0.0
    return None, 0.0


class GroundModel:
    """Punto más bajo de las formas de colisión del URDF para una postura e inclinación dadas."""

    def __init__(self, urdf_text, root='base'):
        robot = ET.fromstring(urdf_text)
        self.joints = []     # (nombre, tipo, padre, hijo, xyz, R, eje) en orden padre -> hijo
        children = {}
        for j in robot.findall('joint'):
            xyz, rot = _origin(j)
            axis = j.find('axis')
            axis = np.array([float(v) for v in axis.get('xyz').split()]) if axis is not None else None
            children.setdefault(j.find('parent').get('link'), []).append(
                (j.get('name'), j.get('type'), j.find('child').get('link'), xyz, rot, axis))
        self.shapes = {}
        for link in robot.findall('link'):
            for collision in link.findall('collision'):
                points, radius = _shape_points(collision.find('geometry')[0])
                if points is not None:
                    xyz, rot = _origin(collision)
                    self.shapes.setdefault(link.get('name'), []).append((points @ rot.T + xyz, radius))
        pending = [root]
        while pending:
            parent = pending.pop()
            for name, kind, child, xyz, rot, axis in children.get(parent, []):
                self.joints.append((name, kind, parent, child, xyz, rot, axis))
                pending.append(child)
        self.root = root
        if not self.shapes:
            raise RuntimeError('El URDF no tiene formas de colisión')

    def lowest_z(self, positions, pitch=0.0, roll=0.0):
        """Z mínima (m) en el marco sin desplazar, con base girada R = Ry(pitch)·Rx(roll)."""
        tilt = _axis_rotation((0, 1, 0), pitch) @ _axis_rotation((1, 0, 0), roll)
        frames = {self.root: (np.zeros(3), tilt)}
        for name, kind, parent, child, xyz, rot, axis in self.joints:
            p, r = frames[parent]
            p, r = p + r @ xyz, r @ rot
            q = positions.get(name, 0.0)
            if kind in ('revolute', 'continuous') and axis is not None:
                r = r @ _axis_rotation(axis, q)
            elif kind == 'prismatic' and axis is not None:
                p = p + r @ (axis * q)
            frames[child] = (p, r)
        lowest = math.inf
        for link, shapes in self.shapes.items():
            if link not in frames:
                continue
            p, r = frames[link]
            for points, radius in shapes:
                lowest = min(lowest, float(np.min((points @ r.T)[:, 2] + p[2])) - radius)
        return lowest
