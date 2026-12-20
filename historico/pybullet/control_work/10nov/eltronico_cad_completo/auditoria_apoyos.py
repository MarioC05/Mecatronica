"""Mediciones físicas; no modifica estados, fuerzas ni articulaciones."""
from __future__ import annotations

import numpy as np
import pybullet as p
from scipy.spatial import ConvexHull, QhullError


def support_margin(points, center):
    points = np.unique(np.round(np.asarray(points, dtype=float), 7), axis=0)
    if len(points) < 3:
        return None
    try:
        hull = ConvexHull(points)
    except QhullError:
        return None
    distances = -(hull.equations[:, :2] @ np.asarray(center) + hull.equations[:, 2])
    return float(distances.min())


def measure(ctrl, with_geometry=True):
    robot, client = ctrl.robot, ctrl.client
    mass = 0.0
    weighted = np.zeros(3)
    for link in ctrl.links:
        m = p.getDynamicsInfo(robot, link, physicsClientId=client)[0]
        pos = (p.getBasePositionAndOrientation(robot, physicsClientId=client)[0]
               if link == -1 else p.getLinkState(robot, link, physicsClientId=client)[0])
        mass += m
        weighted += m * np.asarray(pos)
    center = weighted / mass
    supports, bad, self_contacts = [], [], []
    for c in p.getContactPoints(bodyA=robot, physicsClientId=client):
        if c[9] < 0.05:
            continue
        name = ctrl.links[c[3]]
        record = dict(link=name, position_m=list(c[5]), normal=list(c[7]),
                      normal_force_n=c[9], penetration_mm=max(0, -c[8] * 1000))
        if c[2] == robot:
            record['other_link'] = ctrl.links[c[4]]
            self_contacts.append(record)
            continue
        if c[2] not in [ctrl.ground, *ctrl.steps]:
            continue
        record['surface'] = 'ground' if c[2] == ctrl.ground else f'step_{ctrl.steps.index(c[2])+1}'
        allowed = name in ('caster_left', 'caster_right')
        # The TPU torso underside may deliberately bear on the tread.
        if name == 'base' and record['surface'].startswith('step_'):
            allowed = c[7][2] > .98
        if name in ('front_leg', 'shin_left', 'shin_right'):
            state = p.getLinkState(robot, c[3], computeForwardKinematics=True, physicsClientId=client)
            inverse = p.invertTransform(state[4], state[5])
            local, _ = p.multiplyTransforms(*inverse, c[5], (0, 0, 0, 1))
            allowed = (local[2] < (-0.185 if name == 'front_leg' else -0.105)
                       and c[7][2] > .98)
            if allowed and record['surface'].startswith('step_'):
                step_index = int(record['surface'].split('_')[1]) - 1
                tread_z = p.getAABB(ctrl.steps[step_index], physicsClientId=client)[1][2]
                # A 45-degree bevel can have a large vertical normal component;
                # require contact on the horizontal tread itself.
                allowed = c[5][2] >= tread_z - .002
        # The caster balls may roll over the bevel, which is a real support
        # contact. Shin/base support, in contrast, must be on a flat surface.
        min_up = .7 if name in ('caster_left', 'caster_right') else .98
        if allowed and c[7][2] > min_up:
            supports.append(record)
        else:
            bad.append(record)
    margin = support_margin([c['position_m'][:2] for c in supports], center[:2])
    if not with_geometry:
        return dict(mass_kg=mass, center_of_mass_m=center.tolist(),
                    support_margin_mm=None if margin is None else margin * 1000,
                    supports=supports, forbidden_contacts=bad, self_contacts=self_contacts)
    # World bounds are measured separately from the body-aligned size limit.
    base_pos, base_quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
    dyn = p.getDynamicsInfo(robot, -1, physicsClientId=client)
    base_frame = p.multiplyTransforms(base_pos, base_quat, *p.invertTransform(dyn[3], dyn[4]))
    low, high = np.full(3, np.inf), np.full(3, -np.inf)
    for idx, vertices in ctrl.envelope.meshes.items():
        frame = base_frame if idx == -1 else p.getLinkState(robot, idx, computeForwardKinematics=True, physicsClientId=client)[4:6]
        rotation = np.asarray(p.getMatrixFromQuaternion(frame[1])).reshape(3, 3)
        world = vertices @ rotation.T + frame[0]
        low, high = np.minimum(low, world.min(0)), np.maximum(high, world.max(0))
    return dict(mass_kg=mass, center_of_mass_m=center.tolist(),
                support_margin_mm=None if margin is None else margin * 1000,
                supports=supports, forbidden_contacts=bad, self_contacts=self_contacts,
                world_bounds_m=[low.tolist(), high.tolist()],
                world_size_mm=((high-low)*1000).tolist())


def step_is_supported(ctrl, measurement, height=.179):
    first_step = {c['link'] for c in measurement['supports'] if c['surface'] == 'step_1'}
    velocity, omega = p.getBaseVelocity(ctrl.robot, physicsClientId=ctrl.client)
    return bool(
        {'shin_left', 'shin_right'} <= first_step
        and not any(c['surface'] == 'ground' for c in measurement['supports'])
        and not measurement['forbidden_contacts'] and not measurement['self_contacts']
        and measurement['world_bounds_m'][0][2] >= height - .002
        and np.linalg.norm(velocity) < .01 and np.linalg.norm(omega) < .05
        and not ctrl.fault and not ctrl.envelope_fault)


def release_margin(ctrl, side):
    """Margen estático previsto al descargar una pata; admite contacto a 0,5 mm."""
    audit = measure(ctrl)
    points = [c['position_m'][:2] for c in audit['supports'] if c['link'] != 'shin_' + side]
    for idx, name in ctrl.links.items():
        if name not in ('caster_left', 'caster_right'):
            continue
        for step in ctrl.steps:
            for contact in p.getClosestPoints(ctrl.robot, step, distance=.0005,
                                               linkIndexA=idx, physicsClientId=ctrl.client):
                if contact[7][2] > .98:
                    points.append(contact[6][:2])
    margin = support_margin(points, audit['center_of_mass_m'][:2])
    return None if margin is None else margin * 1000


def release_equilibrium(ctrl, side):
    """Equilibrio de fuerzas y momentos con fricción: condición necesaria, no trayectoria."""
    from scipy.optimize import linprog
    audit = measure(ctrl, with_geometry=False)
    contacts = [x for x in audit['supports'] if x['link'] != 'shin_' + side]
    for idx, name in ctrl.links.items():
        if name not in ('caster_left', 'caster_right') or any(x['link'] == name for x in contacts):
            continue
        for step in ctrl.steps:
            for cp in p.getClosestPoints(ctrl.robot, step, distance=.0005, linkIndexA=idx, physicsClientId=ctrl.client):
                if cp[7][2] > .98:
                    contacts.append(dict(link=name, position_m=list(cp[6]), normal=list(cp[7])))
    if not contacts:
        return dict(feasible=False, reason='sin apoyos')
    count = len(contacts)
    equilibrium = np.zeros((6, 3 * count))
    inequalities = []
    center = np.asarray(audit['center_of_mass_m'])
    inverse = {name: idx for idx, name in ctrl.links.items()}
    for i, contact in enumerate(contacts):
        pos = np.asarray(contact['position_m']) - center
        normal = np.asarray(contact['normal'])
        normal /= np.linalg.norm(normal)
        tangent = np.cross(normal, (1, 0, 0))
        if np.linalg.norm(tangent) < .1:
            tangent = np.cross(normal, (0, 1, 0))
        tangent /= np.linalg.norm(tangent)
        second = np.cross(normal, tangent)
        mu_robot = p.getDynamicsInfo(ctrl.robot, inverse[contact['link']], physicsClientId=ctrl.client)[1]
        mu = mu_robot * .8
        block = slice(3*i, 3*i+3)
        equilibrium[:3, block] = np.eye(3)
        x, y, z = pos
        equilibrium[3:, block] = [[0, -z, y], [z, 0, -x], [-y, x, 0]]
        row = np.zeros(3*count)
        row[block] = -normal
        inequalities.append(row)
        for angle in np.linspace(0, 2*np.pi, 8, endpoint=False):
            row = np.zeros(3*count)
            row[block] = np.cos(angle)*tangent + np.sin(angle)*second - mu*np.cos(np.pi/8)*normal
            inequalities.append(row)
    target = np.asarray([0, 0, audit['mass_kg'] * 9.81, 0, 0, 0])
    result = linprog(np.zeros(3*count), A_ub=inequalities, b_ub=np.zeros(len(inequalities)),
                     A_eq=equilibrium, b_eq=target, bounds=[(None, None)]*(3*count), method='highs')
    return dict(feasible=bool(result.success), solver_status=int(result.status),
                contacts=[x['link'] for x in contacts],
                forces_n=None if not result.success else result.x.reshape(-1, 3).tolist(),
                assumption='Conos de fricción poligonales. No impone límites de par ni libertad de rodadura; una solución no garantiza estabilidad ni ejecución.')
