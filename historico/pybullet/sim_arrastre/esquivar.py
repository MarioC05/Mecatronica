"""Prueba de esquivar: marcha hacia delante + ultrasonido frontal + giro sobre sí mismo."""
import json, math, sys
sys.path.insert(0, '.')
import pybullet as p
from robot_pb import Robot
from barrido import gait, PERIOD, TMP
from giros import BASES

SENSOR = (.126, 0.0, .218)          # placa delantera, marco URDF de la base
CONE = (-15, 0, 15)                 # HC-SR04 ~±15°
NEAR, CLEAR = .20, .40


def link_frame(r):
    com_pos, com_q = p.getBasePositionAndOrientation(r.id)
    inert = p.getDynamicsInfo(r.id, -1)[3:5]
    inv = p.invertTransform(inert[0], inert[1])
    return p.multiplyTransforms(com_pos, com_q, inv[0], inv[1])


def ultrasound(r, obstacle):
    pos, q = link_frame(r)
    best = 4.0
    for ang in CONE:
        a = math.radians(ang)
        start, _ = p.multiplyTransforms(pos, q, SENSOR, [0, 0, 0, 1])
        end, _ = p.multiplyTransforms(pos, q, (SENSOR[0] + 4 * math.cos(a), 4 * math.sin(a), SENSOR[2]), [0, 0, 0, 1])
        hit = p.rayTest(start, end)[0]
        if hit[0] == obstacle:
            best = min(best, hit[2] * 4)
    return best


def scenario(box_x=.55, box_y=.05, box_h=.15, cycles=60, dt=.02):
    r = Robot(TMP, base_z=.004)
    pos0 = p.getBasePositionAndOrientation(r.id)[0]
    p.resetBasePositionAndOrientation(r.id, pos0, p.getQuaternionFromEuler([0, math.radians(4), 0]))
    p.resetJointState(r.id, r.joints['front_pitch'], math.radians(90))
    fwd, turn = BASES['adelante_max'], BASES['atras_parejas']
    g = lambda base, ph, amp: gait(ph, base['centro'], amp, base['rodilla'], reverse=base['invertida'])
    hl, kl = g(fwd, 0, 40); hr, kr = g(fwd, .5, 40)
    r.command({'hip_left': hl, 'knee_left': kl, 'hip_right': hr, 'knee_right': kr}); r.step(2)
    (x0, y0, _), _ = r.pose()
    shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[.15, .15, box_h / 2])
    box = p.createMultiBody(0, shape, basePosition=[x0 + box_x + .15, y0 + box_y, box_h / 2])
    log, mode, hits, flipped = [], 'avanzar', 0, False
    for c in range(cycles):
        d = ultrasound(r, box)
        if mode == 'avanzar' and d < NEAR:
            mode = 'girar'
        elif mode == 'girar' and d > CLEAR:
            mode = 'avanzar'
        t = 0.0
        while t < PERIOD:
            ph = t / PERIOD
            if mode == 'avanzar':
                hl, kl = g(fwd, ph, 40); hr, kr = g(fwd, ph + .5, 40)
            else:
                hl, kl = g(turn, ph, 40); hr, kr = g(turn, ph, -40)
            r.command({'hip_left': hl, 'knee_left': kl, 'hip_right': hr, 'knee_right': kr}); r.step(dt); t += dt
            hits += bool(p.getContactPoints(r.id, box))
        (x, y, z), rpy = r.pose()
        flipped = flipped or abs(rpy[0]) > 60
        log.append({'ciclo': c + 1, 'modo': mode, 'dist_us_m': round(d, 2), 'x_cm': round(100 * (x - x0), 1),
                    'y_cm': round(100 * (y - y0), 1), 'yaw': round(rpy[2], 1), 'roll': round(rpy[0], 1)})
    p.disconnect()
    passed = (log[-1]['x_cm'] / 100) > box_x + .30 + .05
    return {'paso_la_caja': passed, 'toques_con_caja_pasos': hits, 'volcado': flipped, 'log': log}


if __name__ == '__main__':
    res = scenario()
    json.dump(res, open('esquivar.json', 'w'), indent=1)
    print({k: v for k, v in res.items() if k != 'log'})
    for row in res['log'][::3] + res['log'][-1:]:
        print(row)
