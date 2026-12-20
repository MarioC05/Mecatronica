"""Esquivar con el modo rueda: caderas a 120°, rodillas girando; giro sobre sí mismo con el ultrasonido."""
import json, math, sys
sys.path.insert(0, '.')
import pybullet as p
import robot_pb
from robot_pb import Robot
from barrido import TMP
from esquivar import ultrasound, NEAR, CLEAR

HIP, FWD_W, TURN_W, DT = 120, -2.0, 2.0, .25


def knees(r, wl, wr):
    for name, w in (('knee_left', wl), ('knee_right', wr)):
        p.setJointMotorControl2(r.id, r.joints[name], p.VELOCITY_CONTROL, targetVelocity=w, force=robot_pb.JOINT_TORQUE)


def scenario(box_x=.55, box_y=.05, box_h=.15, seconds=120):
    r = Robot(TMP, base_z=.004)
    pos0 = p.getBasePositionAndOrientation(r.id)[0]
    p.resetBasePositionAndOrientation(r.id, pos0, p.getQuaternionFromEuler([0, math.radians(4), 0]))
    p.resetJointState(r.id, r.joints['front_pitch'], math.radians(90))
    p.resetJointState(r.id, r.joints['knee_right'], math.pi)
    for name in ('hip_left', 'hip_right'):
        p.setJointMotorControl2(r.id, r.joints[name], p.POSITION_CONTROL, math.radians(HIP),
                                force=robot_pb.JOINT_TORQUE, maxVelocity=robot_pb.JOINT_SPEED)
    p.setJointMotorControl2(r.id, r.joints['front_pitch'], p.POSITION_CONTROL, math.radians(90), force=.18)
    knees(r, 0, 0); r.step(2)
    (x0, y0, _), _ = r.pose()
    shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[.15, .15, box_h / 2])
    box = p.createMultiBody(0, shape, basePosition=[x0 + box_x + .15, y0 + box_y, box_h / 2])
    mode, hits, flipped, log, t = 'avanzar', 0, False, [], 0.0
    while t < seconds:
        d = ultrasound(r, box)
        if mode == 'avanzar' and d < NEAR:
            mode = 'girar'
        elif mode == 'girar' and d > CLEAR:
            mode = 'avanzar'
        knees(r, FWD_W, FWD_W) if mode == 'avanzar' else knees(r, -TURN_W, TURN_W)
        r.step(DT); t += DT
        hits += bool(p.getContactPoints(r.id, box))
        (x, y, z), rpy = r.pose()
        flipped = flipped or abs(rpy[0]) > 60
        if int(t / DT) % 8 == 0:
            log.append({'t': round(t, 1), 'modo': mode, 'us_m': round(d, 2), 'x_cm': round(100 * (x - x0), 1),
                        'y_cm': round(100 * (y - y0), 1), 'yaw': round(rpy[2], 1), 'roll': round(rpy[0], 1)})
        if (x - x0) > box_x + .35:
            break
    p.disconnect()
    return {'paso_la_caja': (x - x0) > box_x + .35, 'tiempo_s': round(t, 1), 'toques_con_caja': hits,
            'volcado': flipped, 'log': log}


if __name__ == '__main__':
    res = scenario()
    json.dump(res, open('esquivar_ruedas.json', 'w'), indent=1)
    print({k: v for k, v in res.items() if k != 'log'})
    for row in res['log'][::2] + res['log'][-1:]:
        print(row)
