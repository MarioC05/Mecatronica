"""Barrido de marchas arrastrando con la retráctil recogida (90° = PCA4 a 180°)."""
import itertools, json, math, sys
sys.path.insert(0, '.')
import pybullet as p
from robot_pb import Robot

TMP = '/tmp/claude-1000/s/680518126852/scratchpad'
PERIOD = 3.0


def gait(phase, center, amp, knee, stance=.7, knee_stance=0.0, reverse=False):
    """Cadera: apoyo de center+amp a center-amp (empuja el cuerpo adelante); vuelo con rodilla `knee`.
    reverse=True: apoyo de center-amp a center+amp (la cadera empuja hacia el otro lado)."""
    if reverse:
        hip, k = gait(phase, center, -amp, knee, stance, knee_stance)
        return hip, k
    phase %= 1.0
    if phase < stance:
        s = phase / stance
        return center + amp * math.cos(math.pi * s), knee_stance
    s = (phase - stance) / (1 - stance)
    return center - amp * math.cos(math.pi * s), knee_stance + knee * math.sin(math.pi * s)


def run(center, amp, knee, paired, start, cycles=4, dt_ctrl=.02, record=None, reverse=False):
    r = Robot(TMP, base_z=start['z'])
    pos0 = p.getBasePositionAndOrientation(r.id)[0]
    p.resetBasePositionAndOrientation(r.id, pos0, p.getQuaternionFromEuler([0, math.radians(start['pitch']), 0]))
    h0, k0 = gait(0, center, amp, knee, reverse=reverse)
    for name in ('hip_left', 'hip_right'):
        p.resetJointState(r.id, r.joints[name], math.radians(h0))
    p.resetJointState(r.id, r.joints['front_pitch'], math.radians(90))
    r.command({'hip_left': h0, 'knee_left': k0, 'hip_right': h0, 'knee_right': k0})
    r.step(2.0)
    (x0, y0, _), rpy0 = r.pose()
    touched = set()
    t = 0.0
    while t < cycles * PERIOD:
        ph = t / PERIOD
        hl, kl = gait(ph, center, amp, knee, reverse=reverse)
        hr, kr = gait(ph + (0 if paired else .5), center, amp, knee, reverse=reverse)
        r.command({'hip_left': hl, 'knee_left': kl, 'hip_right': hr, 'knee_right': kr})
        r.step(dt_ctrl)
        t += dt_ctrl
        if int(t / dt_ctrl) % 10 == 0:
            touched.update(r.contacts())
            if record is not None:
                record.append((t, *r.pose()[0], *r.pose()[1]))
    (x1, y1, z1), rpy1 = r.pose()
    p.disconnect()
    yaw0 = math.radians(rpy0[2])
    dx, dy = x1 - x0, y1 - y0
    fwd = dx * math.cos(yaw0) + dy * math.sin(yaw0)
    side = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
    return {'invertida': reverse, 'centro': center, 'amp': amp, 'rodilla': knee, 'parejas': paired, 'inicio': start['name'],
            'avance_cm_ciclo': round(100 * fwd / cycles, 2), 'lateral_cm': round(100 * side, 1),
            'giro_deg': round(rpy1[2] - rpy0[2], 1), 'cabeceo_final': round(rpy1[1], 1),
            'volcado': abs(rpy1[0]) > 45 or abs(rpy1[1]) > 85, 'apoyos': sorted(touched)}


STARTS = [{'name': 'de_pie', 'z': .004, 'pitch': 4.0}]

if __name__ == '__main__':
    results = []
    for start, center, amp, knee, paired, rev in itertools.product(
            STARTS, (-80, -60, -40, -20, 0, 20), (10, 20, 30, 40), (0, 20, 40), (True, False), (False, True)):
        results.append(run(center, amp, knee, paired, start, reverse=rev))
    json.dump(results, open('barrido.json', 'w'), indent=1, ensure_ascii=False)
    good = sorted((r for r in results if not r['volcado']), key=lambda r: -r['avance_cm_ciclo'])
    print('total', len(results), 'volcados', sum(r['volcado'] for r in results))
    for r in good[:12]:
        print(r)
    print('peores:')
    for r in good[-3:]:
        print(r)
