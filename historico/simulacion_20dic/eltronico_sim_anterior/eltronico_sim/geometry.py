# Copia literal de perro_in/eltronico_twin (commit 25fc91d) para el simulador: no editar aquí, recopiar.
"""Cinemática URDF y exportación STL en el marco de la base."""
from dataclasses import dataclass
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np


STL_RECORD = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('flags', '<u2')])


def vector(text):
    return np.array([float(part) for part in text.split()])


def rotation(axis, angle):
    x, y, z = np.asarray(axis) / np.linalg.norm(axis)
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)


def origin(element):
    transform = np.eye(4)
    if element is not None:
        roll, pitch, yaw = vector(element.get('rpy', '0 0 0'))
        transform[:3, :3] = (rotation((0, 0, 1), yaw) @ rotation((0, 1, 0), pitch)
                             @ rotation((1, 0, 0), roll))
        transform[:3, 3] = vector(element.get('xyz', '0 0 0'))
    return transform


def transform_points(points, transform):
    return np.einsum('ij,...j->...i', transform[:3, :3], points) + transform[:3, 3]


def read_stl(path):
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from('<I', data, 80)[0]
        if len(data) == 84 + 50 * count:
            return np.frombuffer(data, STL_RECORD, count, 84)['vertices']
    vertices = [line.split()[1:] for line in data.decode('ascii').splitlines()
                if line.lstrip().startswith('vertex ')]
    return np.asarray(vertices, dtype=float).reshape(-1, 3, 3)


def write_stl(path, groups):
    groups = list(groups)
    with path.open('wb') as out:
        out.write(b'Eltronico; coordenadas en milimetros'.ljust(80, b' '))
        out.write(struct.pack('<I', sum(len(group) for group in groups)))
        for triangles in groups:
            records = np.zeros(len(triangles), dtype=STL_RECORD)
            records['vertices'] = triangles * 1000
            normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
            lengths = np.linalg.norm(normals, axis=1)
            np.divide(normals, lengths[:, None], out=records['normal'], where=lengths[:, None] > 0)
            out.write(records.tobytes())


@dataclass(frozen=True)
class Bounds:
    low: np.ndarray
    high: np.ndarray

    def union(self, other):
        return Bounds(np.minimum(self.low, other.low), np.maximum(self.high, other.high))

    def as_dict(self):
        return {'min_m': self.low.tolist(), 'max_m': self.high.tolist(),
                'size_m': (self.high - self.low).tolist(),
                'volume_m3': float(np.prod(self.high - self.low))}

    def corners(self):
        x0, y0, z0 = self.low
        x1, y1, z1 = self.high
        return np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
                         [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])

    def triangles(self):
        return self.corners()[[[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
                               [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
                               [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]]]


class Model:
    def __init__(self, path):
        path = Path(path)
        root = ET.parse(path).getroot()
        self.joints = {j.attrib['name']: j for j in root.findall('joint')}
        self.children = {}
        self.meshes = {}
        self.vertices = {}
        for joint in self.joints.values():
            parent = joint.find('parent').attrib['link']
            self.children.setdefault(parent, []).append(joint)
        for link in root.findall('link'):
            name = link.attrib['name']
            pieces = []
            for visual in link.findall('visual'):
                mesh = visual.find('geometry/mesh')
                if mesh is None:
                    raise ValueError(f'Geometría visual sin malla en {name}')
                filename = mesh.attrib['filename']
                if filename.startswith('package://eltronico/'):
                    mesh_path = path.parent.parent / filename.removeprefix('package://eltronico/')
                elif '://' in filename:
                    raise ValueError(f'Ruta de malla sin soporte: {filename}')
                else:
                    mesh_path = path.parent / filename
                triangles = read_stl(mesh_path) * vector(mesh.get('scale', '1 1 1'))
                pieces.append(transform_points(triangles, origin(visual.find('origin'))))
            if pieces:
                self.meshes[name] = np.concatenate(pieces)
                self.vertices[name] = np.unique(self.meshes[name].reshape(-1, 3), axis=0)

    def joint_angle(self, name, pose):
        joint = self.joints[name]
        mimic = joint.find('mimic')
        if mimic is not None:
            return (self.joint_angle(mimic.attrib['joint'], pose) *
                    float(mimic.get('multiplier', 1)) + float(mimic.get('offset', 0)))
        angle = pose.get(name, 0.0)
        if joint.attrib['type'] == 'revolute':
            limits = joint.find('limit')
            return min(float(limits.attrib['upper']), max(float(limits.attrib['lower']), angle))
        return angle

    def link_transforms(self, pose):
        transforms = {'base': np.eye(4)}
        for parent in transforms_order(self.children):
            for joint in self.children[parent]:
                child = joint.find('child').attrib['link']
                local = origin(joint.find('origin'))
                if joint.attrib['type'] in ('continuous', 'revolute'):
                    local[:3, :3] = local[:3, :3] @ rotation(
                        vector(joint.find('axis').attrib['xyz']), self.joint_angle(joint.attrib['name'], pose))
                transforms[child] = transforms[parent] @ local
        return transforms

    def bounds(self, transforms):
        positions = [transform_points(vertices, transforms[name]) for name, vertices in self.vertices.items()]
        return Bounds(np.min([np.min(p, axis=0) for p in positions], axis=0),
                      np.max([np.max(p, axis=0) for p in positions], axis=0))

    def export(self, directory, transforms, bounds, swept):
        directory.mkdir(parents=True, exist_ok=True)
        write_stl(directory / 'robot.stl', (transform_points(mesh, transforms[name])
                                          for name, mesh in self.meshes.items()))
        write_stl(directory / 'envolvente.stl', [bounds.triangles()])
        write_stl(directory / 'envolvente_observada.stl', [swept.triangles()])


def transforms_order(children, parent='base'):
    if parent in children:
        yield parent
        for joint in children[parent]:
            yield from transforms_order(children, joint.find('child').attrib['link'])
