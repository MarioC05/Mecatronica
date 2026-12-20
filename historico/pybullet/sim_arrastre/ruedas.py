"""Caderas fijas (p. ej. 180°) y rodillas girando sin parar (propuesta del usuario, 17/12/2026)."""
import itertools, json, math, sys
sys.path.insert(0, '.')
import pybullet as p
import robot_pb
from robot_pb import Robot
from barrido import TMP

KNEE_TORQUE = robot_pb.JOINT_TORQUE


def run(hip, w_l, w_r, offset_deg=0.0, seconds=12.0, settle=2.0, record=None):
    """w_l, w_r: velocidad de rodilla (rad/s, convenio del controlador: + = pie hacia delante)."""
    r = Robot(TMP, base_z=.004)
    pos0 = p.getBasePositionAndOrientation(r.id)[0]
    p.resetBasePositionAndOrientation(r.id, pos0, p.getQuaternionFromEuler([0, math.radians(4), 0]))
    p.resetJointState(r.id, r.joints['front_pitch'], math.radians(90))
    p.resetJointState(r.id, r.joints['knee_right'], math.radians(offset_deg))
    for name in ('hip_left', 'hip_right'):
        p.setJointMotorControl2(r.id, r.joints[name], p.POSITION_CONTROL, math.radians(hip),
                                force=robot_pb.JOINT_TORQUE, maxVelocity=robot_pb.JOINT_SPEED)
    p.setJointMotorControl2(r.id, r.joints['front_pitch'], p.POSITION_CONTROL, math.radians(90), force=.18)
    for name in ('knee_left', 'knee_right'):
        p.setJointMotorControl2(r.id, r.joints[name], p.POSITION_CONTROL, p.getJointState(r.id, r.joints[name])[0],
                                force=KNEE_TORQUE)
    r.step(settle)
    (x0, y0, _), rpy0 = r.pose()
    for name, w in (('knee_left', w_l), ('knee_right', w_r)):
        p.setJointMotorControl2(r.id, r.joints[name], p.VELOCITY_CONTROL, targetVelocity=w, force=KNEE_TORQUE)
    touched, rolls, t = set(), [], 0.0
    while t < seconds:
        r.step(.05); t += .05
        touched.update(r.contacts()); rolls.append(abs(r.pose()[1][0]))
        if record is not None:
            record.append((round(t, 2), *[round(v, 4) for v in r.pose()[0]], *[round(v, 1) for v in r.pose()[1]]))
    (x1, y1, _), rpy1 = r.pose()
    spin = math.degrees(p.getJointState(r.id, r.joints['knee_left'])[1])
    p.disconnect()
    yaw0 = math.radians(rpy0[2]); dx, dy = x1 - x0, y1 - y0
    return {'cadera': hip, 'w_izq': w_l, 'w_der': w_r, 'desfase': offset_deg,
            'avance_cm_s': round(100 * (dx * math.cos(yaw0) + dy * math.sin(yaw0)) / seconds, 2),
            'giro_deg_s': round((rpy1[2] - rpy0[2]) / seconds, 2),
            'alabeo_max': round(max(rolls), 1), 'cabeceo_final': round(rpy1[1], 1),
            'rodilla_real_rad_s': round(math.radians(spin), 2), 'apoyos': sorted(touched)}


if __name__ == '__main__':
    out = []
    for hip, w, off in itertools.product((180, 150, 210, 120, 240), (-4.2, -2.0, -1.0, 1.0, 2.0, 4.2), (0, 180)):
        out.append(run(hip, w, w, off))
    json.dump(out, open('ruedas.json', 'w'), indent=1)
    for row in sorted(out, key=lambda r: -abs(r['avance_cm_s']))[:14]:
        print(row)
