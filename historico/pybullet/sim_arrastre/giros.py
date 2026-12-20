"""Giros: misma marcha con distinta amplitud por pata (izquierda/derecha)."""
import json, math, sys
sys.path.insert(0, '.')
import pybullet as p
from robot_pb import Robot
from barrido import gait, PERIOD, TMP, STARTS


def run_lr(base, amp_l, amp_r, cycles=4, dt=.02):
    r = Robot(TMP, base_z=.004)
    pos0 = p.getBasePositionAndOrientation(r.id)[0]
    p.resetBasePositionAndOrientation(r.id, pos0, p.getQuaternionFromEuler([0, math.radians(4), 0]))
    p.resetJointState(r.id, r.joints['front_pitch'], math.radians(90))
    g = lambda ph, amp: gait(ph, base['centro'], amp, base['rodilla'], reverse=base['invertida'])
    hl, kl = g(0, amp_l); hr, kr = g(0 if base['parejas'] else .5, amp_r)
    r.command({'hip_left': hl, 'knee_left': kl, 'hip_right': hr, 'knee_right': kr}); r.step(2)
    (x0, y0, _), rpy0 = r.pose()
    t = 0.0
    while t < cycles * PERIOD:
        hl, kl = g(t / PERIOD, amp_l); hr, kr = g(t / PERIOD + (0 if base['parejas'] else .5), amp_r)
        r.command({'hip_left': hl, 'knee_left': kl, 'hip_right': hr, 'knee_right': kr}); r.step(dt); t += dt
    (x1, y1, _), rpy1 = r.pose(); p.disconnect()
    yaw0 = math.radians(rpy0[2]); dx, dy = x1 - x0, y1 - y0
    return {'amp_izq': amp_l, 'amp_der': amp_r,
            'avance_cm_ciclo': round(100 * (dx * math.cos(yaw0) + dy * math.sin(yaw0)) / cycles, 2),
            'giro_deg_ciclo': round((rpy1[2] - rpy0[2]) / cycles, 1), 'roll': round(rpy1[0], 1), 'pitch': round(rpy1[1], 1)}


BASES = {
    'atras_parejas': {'invertida': True, 'centro': -20, 'rodilla': 40, 'parejas': True, 'amp': 40},
    'adelante_ruedas': {'invertida': True, 'centro': -80, 'rodilla': 0, 'parejas': False, 'amp': 40},
    'adelante_max': {'invertida': False, 'centro': -60, 'rodilla': 0, 'parejas': False, 'amp': 40},
}
if __name__ == '__main__':
    out = {}
    for name, base in BASES.items():
        a = base['amp']
        out[name] = [run_lr(base, l, r) for l, r in ((a, a), (a, a / 2), (a / 2, a), (a, 0), (0, a), (a, -a), (-a, a))]
        print(name)
        for row in out[name]:
            print('  ', row)
    json.dump(out, open('giros.json', 'w'), indent=1)
