#!/usr/bin/env python3
"""Barrido geométrico del límite 250 × 250 × 250 mm, sin dinámica."""
import json
import math
from pathlib import Path

import numpy as np
import pybullet as p

from control_viabilidad import Envelope, URDF

OUT = Path(__file__).with_name('estudio_envolvente.json')
client = p.connect(p.DIRECT)
try:
    robot = p.loadURDF(str(URDF), physicsClientId=client)
    joints = {}
    links = {'base': -1}
    for idx in range(p.getNumJoints(robot, physicsClientId=client)):
        info = p.getJointInfo(robot, idx, physicsClientId=client)
        joints[info[1].decode()] = idx
        links[info[12].decode()] = idx
    envelope = Envelope(URDF, links)

    def measure(pose):
        for name in ('hip_left', 'hip_right', 'knee_left', 'knee_right', 'front_pitch'):
            p.resetJointState(robot, joints[name], math.radians(pose.get(name, 0)),
                              physicsClientId=client)
        _, _, dimensions = envelope.measure(robot, client)
        dims = np.round(dimensions * 1000, 3)
        return {'dimensiones_mm': dims.tolist(),
                'exceso_mm': np.maximum(dims - 250, 0).tolist()}

    examples = {
        'reposo': {},
        'pata_frontal_recogida': {'front_pitch': 90},
        'caderas_menos20_rodilla_izq_menos20': {
            'hip_left': -20, 'hip_right': -20, 'knee_left': -20},
        'caderas_menos20_rodilla_izq_mas70': {
            'hip_left': -20, 'hip_right': -20, 'knee_left': 70},
    }
    report = {'limite_mm': [250, 250, 250], 'posturas': {}, 'trayectorias': {}}
    for name, pose in examples.items():
        report['posturas'][name] = {'angulos_deg': pose, **measure(pose)}

    for label, start, end in (
        ('plegado_frontal_0_a_90', {}, {'front_pitch': 90}),
        ('flexion_atras_con_caderas_menos20',
         {'hip_left': -20, 'hip_right': -20},
         {'hip_left': -20, 'hip_right': -20, 'knee_left': -20}),
        ('flexion_adelante_con_caderas_menos20',
         {'hip_left': -20, 'hip_right': -20},
         {'hip_left': -20, 'hip_right': -20, 'knee_left': 70}),
    ):
        peak = np.zeros(3)
        worst_fraction = 0
        for fraction in np.linspace(0, 1, 181):
            pose = {key: start.get(key, 0) * (1 - fraction) + end.get(key, 0) * fraction
                    for key in set(start) | set(end)}
            dimensions = np.asarray(measure(pose)['dimensiones_mm'])
            if max(dimensions - peak) > 0:
                worst_fraction = float(fraction)
            peak = np.maximum(peak, dimensions)
        report['trayectorias'][label] = {
            'maximo_mm': np.round(peak, 3).tolist(),
            'exceso_mm': np.maximum(np.round(peak, 3) - 250, 0).tolist(),
            'fraccion_peor': round(worst_fraction, 3),
        }
    OUT.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
finally:
    p.disconnect(physicsClientId=client)
