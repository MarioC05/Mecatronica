"""Rumbo con las caderas: rodillas sincronizadas (posición = w0·t + desfase) y caderas cadera0 ± δ."""
import json, math, random, sys
sys.path.insert(0, '.')
import pybullet as p
import robot_pb
from robot_pb import Robot
from barrido import TMP
from rumbo import setup, CTRL_DT, GYRO_BIAS_DEG_S, GYRO_NOISE_DEG_S


def heading_deg(r):
    """Rumbo real: dirección del eje X del cuerpo proyectado en el suelo."""
    m = p.getMatrixFromQuaternion(p.getBasePositionAndOrientation(r.id)[1])
    return math.degrees(math.atan2(m[3], m[0]))


def unwrap(prev, new):
    return prev + (new - prev + 180) % 360 - 180


class Gyro:
    """Giróscopo con compensación de inclinación (velocidad de giro vertical) + sesgo + ruido; calibrado quieto."""
    def __init__(self, seed=0):
        self.rng, self.offset, self.heading = random.Random(seed), 0.0, 0.0

    def rate(self, r):
        return math.degrees(p.getBaseVelocity(r.id)[1][2]) + GYRO_BIAS_DEG_S + self.rng.gauss(0, GYRO_NOISE_DEG_S)

    def calibrate(self, r, seconds=1.0):
        s = []
        for _ in range(int(seconds / CTRL_DT)):
            r.step(CTRL_DT); s.append(self.rate(r))
        self.offset = sum(s) / len(s)

    def update(self, r):
        self.heading += (self.rate(r) - self.offset) * CTRL_DT
        return self.heading


def command(r, hip0, delta, knee_l, knee_r):
    for name, deg in (('hip_left', hip0 + delta), ('hip_right', hip0 - delta)):
        p.setJointMotorControl2(r.id, r.joints[name], p.POSITION_CONTROL, math.radians(deg),
                                force=robot_pb.JOINT_TORQUE, maxVelocity=robot_pb.JOINT_SPEED)
    for name, ang in (('knee_left', knee_l), ('knee_right', knee_r)):
        p.setJointMotorControl2(r.id, r.joints[name], p.POSITION_CONTROL, ang,
                                force=robot_pb.JOINT_TORQUE, maxVelocity=robot_pb.JOINT_SPEED)


def run(hip0, w0, offset_deg, seconds=20.0, kp=0.0, ki=0.0, fixed_delta=0.0, limit=20.0, seed=0,
        target=lambda t: 0.0, steer='caderas'):
    """steer='caderas': cadera0±δ (grados). steer='fase': rodilla izq. adelantada δ/2 y der. retrasada δ/2."""
    r = setup(hip0, offset_deg)
    gyro = Gyro(seed); gyro.calibrate(r)
    (x0, y0, _), _ = r.pose()
    h0 = heading_deg(r); true_h = 0.0
    k0l = p.getJointState(r.id, r.joints['knee_left'])[0]; k0r = p.getJointState(r.id, r.joints['knee_right'])[0]
    integral, t, log, errs = 0.0, 0.0, [], []
    while t < seconds:
        est = gyro.update(r)
        err = target(t) - est
        integral = max(-limit / max(ki, 1e-9), min(limit / max(ki, 1e-9), integral + err * CTRL_DT))
        delta = fixed_delta if not (kp or ki) else max(-limit, min(limit, kp * err + ki * integral))
        if steer == 'caderas':
            command(r, hip0, delta, k0l + w0 * t, k0r + w0 * t)
        else:
            half = math.radians(delta) / 2
            command(r, hip0, 0.0, k0l + w0 * t + half, k0r + w0 * t - half)
        r.step(CTRL_DT); t += CTRL_DT
        true_h = unwrap(true_h, heading_deg(r) - h0)
        (x, y, _), rpy = r.pose()
        errs.append(target(t) - true_h)
        log.append((round(t, 2), round(100 * (x - x0), 1), round(100 * (y - y0), 1), round(true_h, 1), round(est, 1),
                    round(delta, 1), round(rpy[0], 1)))
    p.disconnect()
    a = math.radians(h0)
    along = log[-1][1] * math.cos(a) + log[-1][2] * math.sin(a)
    lateral = max(abs(-row[1] * math.sin(a) + row[2] * math.cos(a)) for row in log)
    return {'direccion': steer, 'cadera': hip0, 'w0': w0, 'desfase': offset_deg, 'kp': kp, 'ki': ki, 'delta_fijo': fixed_delta,
            'recorrido_cm': round(along, 1), 'vel_cm_s': round(along / seconds, 2),
            'giro_deg_s': round(log[-1][3] / seconds, 2), 'desvio_lateral_max_cm': round(lateral, 1),
            'error_rumbo_rms': round(math.sqrt(sum(e * e for e in errs) / len(errs)), 1),
            'error_rumbo_final': round(errs[-1], 1), 'deriva_imu': round(log[-1][4] - log[-1][3], 1),
            'alabeo_max': max(abs(row[6]) for row in log), 'log': log}


if __name__ == '__main__':
    out = []
    for hip0, w0, off in ((120, -2.0, 180), (240, 2.0, 0)):
        for d in (-60, -30, 0, 30, 60):
            res = run(hip0, w0, off, seconds=12, fixed_delta=d, steer='fase'); out.append(res)
            print({k: v for k, v in res.items() if k in ('cadera', 'delta_fijo', 'vel_cm_s', 'giro_deg_s', 'alabeo_max')})
    json.dump(out, open('rumbo_fase_respuesta.json', 'w'))
