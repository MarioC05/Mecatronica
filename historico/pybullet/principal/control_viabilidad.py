#!/usr/bin/env python3
"""Control conservador y medición de envolvente del Eltronico v4."""
from __future__ import annotations

import argparse
import json
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pybullet as p
import pybullet_data
from limites_patas import limitar_angulo
from scipy.spatial import ConvexHull, QhullError

from simulacion_estatica_escalon import load_stairs, read_stair_profile

HERE = Path(__file__).resolve().parent
URDF = HERE / 'eltronico.urdf'
DT = 1 / 240
LIMIT = 0.250
MAX_TILT = math.radians(13)
OUTPUT_TORQUE = 0.2157 * 3 * 0.8
FRONT_TORQUE = 0.18


def stl_vertices(path: Path) -> np.ndarray:
    data = path.read_bytes()
    if len(data) >= 84:
        count = int.from_bytes(data[80:84], 'little')
        if 84 + 50 * count == len(data):
            records = np.frombuffer(data, dtype=np.dtype([
                ('normal', 'V12'), ('vertices', '<f4', (3, 3)), ('attr', 'V2')]), offset=84)
            return records['vertices'].reshape(-1, 3).astype(np.float64)
    points = []
    for line in data.decode('ascii').splitlines():
        words = line.strip().split()
        if len(words) == 4 and words[0] == 'vertex':
            points.append([float(x) for x in words[1:]])
    return np.asarray(points, dtype=np.float64)


def hull_vertices(points: np.ndarray) -> np.ndarray:
    if len(points) <= 8:
        return points
    try:
        return points[ConvexHull(points, qhull_options='QJ').vertices]
    except QhullError:
        low, high = points.min(axis=0), points.max(axis=0)
        return np.asarray([[x, y, z] for x in (low[0], high[0])
                           for y in (low[1], high[1]) for z in (low[2], high[2])])


class Envelope:
    def __init__(self, urdf: Path, link_indices: dict[str, int]):
        root = ET.parse(urdf).getroot()
        self.meshes = {}
        for link in root.findall('link'):
            name = link.get('name')
            if name not in link_indices:
                continue
            pieces = []
            for visual in link.findall('visual'):
                mesh = visual.find('./geometry/mesh')
                if mesh is None:
                    continue
                path = urdf.parent / mesh.get('filename')
                pts = stl_vertices(path)
                scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
                pts *= scale
                origin = visual.find('origin')
                if origin is not None:
                    xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
                    rpy = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
                    rot = np.asarray(p.getMatrixFromQuaternion(p.getQuaternionFromEuler(rpy))).reshape(3, 3)
                    pts = pts @ rot.T + xyz
                pieces.append(hull_vertices(pts))
            if pieces:
                self.meshes[link_indices[name]] = hull_vertices(np.concatenate(pieces))
        if not self.meshes:
            raise RuntimeError('El URDF no contiene mallas para medir la envolvente')

    def measure(self, robot: int, client: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        low = np.full(3, np.inf)
        high = np.full(3, -np.inf)
        base_pos, base_quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
        inertial = p.getDynamicsInfo(robot, -1, physicsClientId=client)
        inverse = p.invertTransform(inertial[3], inertial[4])
        base_pos, base_quat = p.multiplyTransforms(base_pos, base_quat, *inverse)
        base_rot = np.asarray(p.getMatrixFromQuaternion(base_quat)).reshape(3, 3)
        for idx, points in self.meshes.items():
            if idx < 0:
                pos, quat = base_pos, base_quat
            else:
                state = p.getLinkState(robot, idx, computeForwardKinematics=True,
                                       physicsClientId=client)
                pos, quat = state[4], state[5]
            rot = np.asarray(p.getMatrixFromQuaternion(quat)).reshape(3, 3)
            world = points @ rot.T + pos
            in_body = (world - base_pos) @ base_rot
            low = np.minimum(low, in_body.min(axis=0))
            high = np.maximum(high, in_body.max(axis=0))
        return low, high, high - low


def contacts_for(client: int, robot: int, link: int, environment: set[int]) -> float:
    return sum(float(c[9]) for c in p.getContactPoints(bodyA=robot,
                 linkIndexA=link, physicsClientId=client) if c[2] in environment)


def run(args):
    client = p.connect(p.DIRECT if args.direct else p.GUI)
    try:
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=client)
        p.setTimeStep(DT, physicsClientId=client)
        p.setGravity(0, 0, -9.81, physicsClientId=client)
        p.setPhysicsEngineParameter(numSolverIterations=150, erp=0.2,
                                    contactERP=0.15, physicsClientId=client)
        plane_col = p.createCollisionShape(p.GEOM_PLANE, physicsClientId=client)
        ground = p.createMultiBody(0, plane_col, physicsClientId=client)
        p.changeDynamics(ground, -1, lateralFriction=0.8, physicsClientId=client)
        stairs = load_stairs(client, read_stair_profile(), 0.8)
        environment = set(stairs) | {ground}
        robot = p.loadURDF(str(URDF), basePosition=(0, 0, 0),
                           useFixedBase=False,
                           flags=p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT,
                           physicsClientId=client)
        joints = {}
        links = {'base': -1}
        for idx in range(p.getNumJoints(robot, physicsClientId=client)):
            info = p.getJointInfo(robot, idx, physicsClientId=client)
            joints[info[1].decode()] = idx
            links[info[12].decode()] = idx
        for name in ('hip_left', 'hip_right', 'knee_left', 'knee_right', 'front_pitch'):
            p.resetJointState(robot, joints[name], 0, physicsClientId=client)
        # Situar la nariz a 20 cm de la contrahuella, como en la simulación estática.
        for idx in range(-1, p.getNumJoints(robot, physicsClientId=client)):
            p.changeDynamics(robot, idx, lateralFriction=0.65, restitution=0,
                             linearDamping=0.06, angularDamping=0.1,
                             rollingFriction=0.001, physicsClientId=client)
        for name in ('caster_left_roll', 'caster_right_roll'):
            p.setJointMotorControl2(robot, joints[name], p.VELOCITY_CONTROL,
                                    targetVelocity=0, force=0, physicsClientId=client)
        for name in ('hip_left', 'hip_right', 'knee_left', 'knee_right'):
            motor = joints['motor_' + name]
            output = joints[name]
            p.setJointMotorControl2(robot, motor, p.VELOCITY_CONTROL,
                                    targetVelocity=0, force=0, physicsClientId=client)
            gear = p.createConstraint(robot, motor, robot, output, p.JOINT_GEAR,
                                      jointAxis=(0, 1, 0), parentFramePosition=(0, 0, 0),
                                      childFramePosition=(0, 0, 0), physicsClientId=client)
            p.changeConstraint(gear, gearRatio=3, maxForce=OUTPUT_TORQUE,
                               erp=0.2, physicsClientId=client)
        envelope = Envelope(URDF, links)
        _, high_at_origin, _ = envelope.measure(robot, client)
        p.resetBasePositionAndOrientation(robot, (-0.2 - high_at_origin[0], 0, 0),
                                          (0, 0, 0, 1), physicsClientId=client)
        if not args.direct:
            p.resetDebugVisualizerCamera(cameraDistance=1.5, cameraYaw=40,
                                         cameraPitch=-20, cameraTargetPosition=(-0.15, 0, 0.2),
                                         physicsClientId=client)

        targets = {name: 0.0 for name in ('hip_left', 'hip_right', 'knee_left',
                                         'knee_right', 'front_pitch')}
        phases = [('asentar', 2.0, {})]
        for cycle in range(args.cycles):
            phases.append((f'{cycle+1}: empujar', 1.5,
                           {'hip_left': math.radians(args.push_deg),
                            'hip_right': math.radians(args.push_deg)}))
            if args.mode == 'push':
                break
            for side in ('left', 'right'):
                phases.extend([
                    (f'{cycle+1}: recoger {side}', 1.2,
                     {'knee_' + side: math.radians(args.knee_deg)}),
                    (f'{cycle+1}: adelantar {side}', 1.0,
                     {'hip_' + side: math.radians(args.swing_deg)}),
                    (f'{cycle+1}: apoyar {side}', 1.2, {'knee_' + side: 0.0}),
                ])
            phases.append((f'{cycle+1}: recuperar', 1.0,
                           {'hip_left': 0.0, 'hip_right': 0.0}))
        phases.append(('comprobar apoyo torso', 0.5, {}))
        samples = []
        peak = np.zeros(3)
        peak_excess = np.zeros(3)
        worst = None
        stop = None
        initial_x = None
        initial_dims = None
        total_steps = 0
        last_report = time.monotonic()
        for phase, duration, changes in phases:
            targets.update(changes)
            travel = max(abs(targets[name] - p.getJointState(robot, joints[name],
                         physicsClientId=client)[0]) / (0.25 if name == 'front_pitch' else 0.30)
                         for name in targets)
            duration = max(duration, travel + 1.0)
            for step in range(round(duration / DT)):
                for name, target in targets.items():
                    p.setJointMotorControl2(robot, joints[name], p.POSITION_CONTROL,
                                            targetPosition=limitar_angulo(name, target), targetVelocity=0,
                                            force=args.front_torque if name == 'front_pitch' else OUTPUT_TORQUE,
                                            positionGain=0.12, velocityGain=0.35,
                                            maxVelocity=0.25 if name == 'front_pitch' else 0.30,
                                            physicsClientId=client)
                saved = p.saveState(physicsClientId=client)
                p.stepSimulation(physicsClientId=client)
                total_steps += 1
                base, quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
                roll, pitch, yaw = p.getEulerFromQuaternion(quat)
                _, _, dims = envelope.measure(robot, client)
                if initial_x is None:
                    initial_x, initial_dims = base[0], dims.copy()
                excess = np.maximum(dims - LIMIT, 0)
                baseline_excess = np.maximum(initial_dims - LIMIT, 0)
                if np.any(excess > baseline_excess + args.allow_excess_mm / 1000 + 1e-6):
                    rejected = np.round(dims * 1000, 3).tolist()
                    p.restoreState(saved, physicsClientId=client)
                    p.removeState(saved, physicsClientId=client)
                    stop = f'paso rechazado por envolvente en {phase}: {rejected} mm'
                    base, quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
                    roll, pitch, yaw = p.getEulerFromQuaternion(quat)
                    _, _, dims = envelope.measure(robot, client)
                    break
                p.removeState(saved, physicsClientId=client)
                peak = np.maximum(peak, dims)
                if np.max(excess) > np.max(peak_excess):
                    worst = {'fase': phase, 't_s': round(total_steps * DT, 3),
                             'dimensiones_mm': np.round(dims * 1000, 2).tolist(),
                             'articulaciones_deg': {name: round(math.degrees(p.getJointState(
                                 robot, joints[name], physicsClientId=client)[0]), 2)
                                 for name in targets}}
                peak_excess = np.maximum(peak_excess, excess)
                if abs(roll) > MAX_TILT or abs(pitch) > MAX_TILT:
                    stop = f'inclinación excesiva en {phase}: roll={math.degrees(roll):.1f}°, pitch={math.degrees(pitch):.1f}°'
                if abs(yaw) > math.radians(15):
                    stop = f'deriva de yaw en {phase}: {math.degrees(yaw):.1f}°'
                front_angle = p.getJointState(robot, joints['front_pitch'],
                                               physicsClientId=client)[0]
                if abs(front_angle - targets['front_pitch']) > math.radians(args.front_error_deg):
                    stop = (f'cede la pata retráctil en {phase}: orden '
                            f'{math.degrees(targets["front_pitch"]):.1f}°, '
                            f'medida {math.degrees(front_angle):.1f}°')
                if base[2] < -0.03:
                    stop = f'caída del torso en {phase}'
                # El controlador detiene la marcha si agrava más de 1 mm una
                # salida del límite ya existente en la geometría en reposo.
                if stop:
                    break
                if not args.direct:
                    time.sleep(DT)
            if not stop:
                misses = {name: round(math.degrees(targets[name] - p.getJointState(
                    robot, joints[name], physicsClientId=client)[0]), 1)
                    for name in targets if abs(targets[name] - p.getJointState(
                        robot, joints[name], physicsClientId=client)[0]) > math.radians(3)}
                if misses:
                    stop = f'articulación no alcanza la consigna en {phase}: {misses}'
            caster_force = sum(contacts_for(client, robot, links['caster_' + side], environment)
                               for side in ('left', 'right'))
            sample = {'fase': phase, 'tiempo_s': round(total_steps * DT, 2),
                      'avance_mm': round((base[0] - initial_x) * 1000, 2),
                      'rpy_deg': [round(math.degrees(v), 2) for v in (roll, pitch, yaw)],
                      'envolvente_mm': np.round(dims * 1000, 2).tolist(),
                      'fuerza_bolas_torso_N': round(caster_force, 3),
                      'contacto_pies_N': {side: round(contacts_for(client, robot,
                          links['shin_' + side], environment), 2) for side in ('left', 'right')},
                      'articulaciones_deg': {name: round(math.degrees(p.getJointState(
                          robot, joints[name], physicsClientId=client)[0]), 2) for name in targets},
                      'par_servo_frontal_Nm': round(p.getJointState(
                          robot, joints['front_pitch'], physicsClientId=client)[3], 4)}
            samples.append(sample)
            print(json.dumps(sample, ensure_ascii=False), flush=True)
            if stop:
                break
            if not args.direct and time.monotonic() - last_report > 5:
                last_report = time.monotonic()
        if not stop and caster_force < 0.5:
            stop = 'las bolas del torso no apoyan en la primera huella; no se ordena el repliegue'
        if not stop and args.retract:
            targets['front_pitch'] = math.radians(90)
            for step in range(round(6 / DT)):
                for name, target in targets.items():
                    p.setJointMotorControl2(robot, joints[name], p.POSITION_CONTROL,
                                            targetPosition=limitar_angulo(name, target), force=args.front_torque if name == 'front_pitch'
                                            else OUTPUT_TORQUE, positionGain=0.12,
                                            velocityGain=0.35, maxVelocity=0.25,
                                            physicsClientId=client)
                saved = p.saveState(physicsClientId=client)
                p.stepSimulation(physicsClientId=client)
                total_steps += 1
                base, quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
                roll, pitch, yaw = p.getEulerFromQuaternion(quat)
                _, _, dims = envelope.measure(robot, client)
                excess = np.maximum(dims - LIMIT, 0)
                if np.any(excess > np.maximum(initial_dims - LIMIT, 0) +
                          args.allow_excess_mm / 1000 + 1e-6):
                    rejected = np.round(dims * 1000, 3).tolist()
                    p.restoreState(saved, physicsClientId=client)
                    p.removeState(saved, physicsClientId=client)
                    stop = f'paso rechazado por envolvente durante repliegue: {rejected} mm'
                    base, quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
                    roll, pitch, yaw = p.getEulerFromQuaternion(quat)
                    _, _, dims = envelope.measure(robot, client)
                    break
                p.removeState(saved, physicsClientId=client)
                peak = np.maximum(peak, dims)
                peak_excess = np.maximum(peak_excess, excess)
                if abs(roll) > MAX_TILT or abs(pitch) > MAX_TILT:
                    stop = 'inclinación excesiva durante el repliegue'
                if stop:
                    break
                if not args.direct:
                    time.sleep(DT)
        report = {'modelo': str(URDF), 'resultado': stop or 'acercamiento estable; subida aún no ensayada',
                  'envolvente_inicial_mm': np.round(initial_dims * 1000, 2).tolist(),
                  'envolvente_maxima_mm': np.round(peak * 1000, 2).tolist(),
                  'exceso_maximo_mm': np.round(peak_excess * 1000, 2).tolist(),
                  'postura_peor': worst, 'avance_final_mm': round((base[0]-initial_x)*1000, 2),
                  'fases': samples,
                  'limites_modelo': 'Inercias y rozamiento estimados; mallas de CAD v4 para piezas modificadas; colisiones simplificadas; par de servo nominal reducido al 80 %.'}
        output = Path(args.informe).expanduser().resolve() if args.informe else HERE / 'informe_viabilidad.json'
        output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
        print(f'INFORME {output}', flush=True)
        print(f'RESULTADO {report["resultado"]}', flush=True)
        print(f'ENVOLVENTE MÁXIMA {report["envolvente_maxima_mm"]} mm', flush=True)
        print(f'EXCESO MÁXIMO {report["exceso_maximo_mm"]} mm', flush=True)
        if not args.direct:
            while p.isConnected(client):
                time.sleep(0.2)
    finally:
        if p.isConnected(client):
            p.disconnect(physicsClientId=client)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--direct', action='store_true', help='simulación sin ventana')
    parser.add_argument('--cycles', type=int, default=8, help='ciclos de acercamiento')
    parser.add_argument('--mode', choices=('gait', 'push'), default='gait')
    parser.add_argument('--allow-excess-mm', type=float, default=0.0)
    parser.add_argument('--front-error-deg', type=float, default=5.0)
    parser.add_argument('--front-torque', type=float, default=FRONT_TORQUE,
                        help='par máximo de la articulación frontal, N·m')
    parser.add_argument('--push-deg', type=float, default=-12)
    parser.add_argument('--knee-deg', type=float, default=70)
    parser.add_argument('--swing-deg', type=float, default=10)
    parser.add_argument('--retract', action='store_true', help='recoger pata si apoyan bolas del torso')
    parser.add_argument('--informe', help='ruta del JSON de salida')
    run(parser.parse_args())
