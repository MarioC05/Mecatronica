"""Eltronico en PyBullet para probar la marcha arrastrando (retráctil recogida).

Usa el URDF vigente (control/eltronico_ws/src/eltronico/urdf/eltronico.urdf) solo con las
colisiones primitivas (sin mallas visuales). Ángulos de articulación en grados con el convenio
del controlador: positivo = pie hacia delante (eje URDF 0,-1,0).
"""
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import pybullet as p

URDF = Path.home() / 'Desktop/Mecatronica/control/eltronico_ws/src/eltronico/urdf/eltronico.urdf'
JOINT_TORQUE = .8          # N·m en la articulación: Feedback 360 (~0,27 N·m) × reducción 3
JOINT_SPEED = 4.0          # rad/s en la articulación: 120 rpm de motor / 3
FOOT_FRICTION = .6
CASTER_FRICTION = .02      # bola loca: rueda en cualquier dirección
FLOOR_FRICTION = .6


def clean_urdf(out):
    root = ET.parse(URDF).getroot()
    for link in root.findall('link'):
        for visual in link.findall('visual'):
            link.remove(visual)
    for joint in root.findall('joint'):
        mimic = joint.find('mimic')
        if mimic is not None:
            joint.remove(mimic)
    Path(out).write_text(ET.tostring(root, encoding='unicode'))
    return out


class Robot:
    def __init__(self, tmp, gui=False, dt=1 / 240, base_z=.03):
        self.client = p.connect(p.GUI if gui else p.DIRECT)
        p.setGravity(0, 0, -9.81)
        p.setTimeStep(dt)
        self.dt = dt
        plane = p.createCollisionShape(p.GEOM_PLANE)
        self.floor = p.createMultiBody(0, plane)
        p.changeDynamics(self.floor, -1, lateralFriction=FLOOR_FRICTION)
        self.id = p.loadURDF(str(clean_urdf(Path(tmp) / 'eltronico_pb.urdf')), [0, 0, base_z],
                             flags=p.URDF_USE_INERTIA_FROM_FILE)
        self.joints = {}
        for i in range(p.getNumJoints(self.id)):
            info = p.getJointInfo(self.id, i)
            self.joints[info[1].decode()] = i
            p.setJointMotorControl2(self.id, i, p.VELOCITY_CONTROL, force=0)
        self.links = {p.getJointInfo(self.id, i)[12].decode(): i for i in range(p.getNumJoints(self.id))}
        for name, i in self.links.items():
            friction = CASTER_FRICTION if name.startswith('caster') else FOOT_FRICTION
            p.changeDynamics(self.id, i, lateralFriction=friction, rollingFriction=0.0, spinningFriction=0.0)
        p.changeDynamics(self.id, -1, lateralFriction=.4)   # chasis contra el suelo, si roza

    def command(self, pose_deg, front_deg=90.0):
        """pose_deg: {'hip_left','knee_left','hip_right','knee_right'} en grados (convenio del controlador)."""
        for name, deg in pose_deg.items():
            p.setJointMotorControl2(self.id, self.joints[name], p.POSITION_CONTROL, math.radians(deg),
                                    force=JOINT_TORQUE, maxVelocity=JOINT_SPEED)
        p.setJointMotorControl2(self.id, self.joints['front_pitch'], p.POSITION_CONTROL,
                                math.radians(front_deg), force=.18, maxVelocity=.8)

    def step(self, seconds):
        for _ in range(int(round(seconds / self.dt))):
            p.stepSimulation()

    def pose(self):
        pos, quat = p.getBasePositionAndOrientation(self.id)
        roll, pitch, yaw = p.getEulerFromQuaternion(quat)
        return pos, (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))

    def contacts(self, other=None):
        other = self.floor if other is None else other
        names = {i: n for n, i in self.links.items()}
        names[-1] = 'base'
        return sorted({names[c[3]] for c in p.getContactPoints(self.id, other)})

    def joint_deg(self, name):
        return math.degrees(p.getJointState(self.id, self.joints[name])[0])
