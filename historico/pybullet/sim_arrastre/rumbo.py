"""Modo rueda con control de rumbo por giróscopo (IMU simulada), 17/12/2026.

Rodillas girando sin parar; la diferencia de velocidad entre rodillas corrige el rumbo:
w_izq = w0 - u, w_der = w0 + u, con u = Kp·error + Ki·∫error (u>0 gira a +yaw, medido en ruedas_giros).
IMU: giróscopo a 20 Hz con sesgo y ruido como un MPU6050 en reposo; el rumbo se integra.
"""
import json, math, random, sys
sys.path.insert(0, '.')
import pybullet as p
import robot_pb
from robot_pb import Robot
from barrido import TMP

CTRL_DT = .05
GYRO_BIAS_DEG_S = .5
GYRO_NOISE_DEG_S = .3


class Gyro:
    def __init__(self, seed=0, bias=GYRO_BIAS_DEG_S, calibrate=True):
        self.rng = random.Random(seed)
        self.bias = bias
        self.offset = 0.0
        self.heading = 0.0
        self.calibrate = calibrate

    def rate(self, r):
        wz = math.degrees(p.getBaseVelocity(r.id)[1][2])
        return wz + self.bias + self.rng.gauss(0, GYRO_NOISE_DEG_S)

    def calibrate_still(self, r, seconds=1.0):
        """Como en el robot: media del giróscopo quieto al arrancar (quita casi todo el sesgo)."""
        samples = []
        for _ in range(int(seconds / CTRL_DT)):
            r.step(CTRL_DT)
            samples.append(self.rate(r))
        self.offset = sum(samples) / len(samples) if self.calibrate else 0.0

    def update(self, r):
        self.heading += (self.rate(r) - self.offset) * CTRL_DT
        return self.heading


def knees(r, wl, wr):
    for name, w in (('knee_left', wl), ('knee_right', wr)):
        p.setJointMotorControl2(r.id, r.joints[name], p.VELOCITY_CONTROL, targetVelocity=w, force=robot_pb.JOINT_TORQUE)


def setup(hip, offset_deg):
    r = Robot(TMP, base_z=.004)
    pos0 = p.getBasePositionAndOrientation(r.id)[0]
    p.resetBasePositionAndOrientation(r.id, pos0, p.getQuaternionFromEuler([0, math.radians(4), 0]))
    p.resetJointState(r.id, r.joints['front_pitch'], math.radians(90))
    p.resetJointState(r.id, r.joints['knee_right'], math.radians(offset_deg))
    for name in ('hip_left', 'hip_right'):
        p.setJointMotorControl2(r.id, r.joints[name], p.POSITION_CONTROL, math.radians(hip),
                                force=robot_pb.JOINT_TORQUE, maxVelocity=robot_pb.JOINT_SPEED)
    p.setJointMotorControl2(r.id, r.joints['front_pitch'], p.POSITION_CONTROL, math.radians(90), force=.18)
    knees(r, 0, 0)
    r.step(2.0)
    return r


class HeadingPI:
    def __init__(self, kp=.06, ki=.02, limit=1.0):
        self.kp, self.ki, self.limit, self.integral = kp, ki, limit, 0.0

    def __call__(self, error, w0):
        cap = self.limit * abs(w0)
        self.integral = max(-cap / max(self.ki, 1e-9), min(cap / max(self.ki, 1e-9), self.integral + error * CTRL_DT))
        return max(-cap, min(cap, self.kp * error + self.ki * self.integral))


def run(hip, w0, offset_deg, seconds=20.0, control=True, seed=0, target=lambda t: 0.0, kp=.06, ki=.02):
    r = setup(hip, offset_deg)
    gyro = Gyro(seed)
    gyro.calibrate_still(r)
    (x0, y0, _), rpy0 = r.pose()
    yaw_true0 = rpy0[2]
    pi = HeadingPI(kp, ki)
    log, t, errs = [], 0.0, []
    while t < seconds:
        heading = gyro.update(r)
        error = target(t) - heading
        u = pi(error, w0) if control else 0.0
        knees(r, w0 - u, w0 + u)
        r.step(CTRL_DT); t += CTRL_DT
        (x, y, _), rpy = r.pose()
        true_heading = rpy[2] - yaw_true0
        errs.append(target(t) - true_heading)
        log.append((round(t, 2), round(100 * (x - x0), 1), round(100 * (y - y0), 1), round(true_heading, 1),
                    round(heading, 1), round(rpy[0], 1)))
    p.disconnect()
    dx, dy = log[-1][1], log[-1][2]
    a = math.radians(yaw_true0)
    along = dx * math.cos(a) + dy * math.sin(a)
    lateral = max(abs(-row[1] * math.sin(a) + row[2] * math.cos(a)) for row in log)
    return {'cadera': hip, 'w0': w0, 'desfase': offset_deg, 'control': control,
            'recorrido_cm': round(along, 1), 'vel_cm_s': round(along / seconds, 2),
            'desvio_lateral_max_cm': round(lateral, 1),
            'error_rumbo_rms_deg': round(math.sqrt(sum(e * e for e in errs) / len(errs)), 1),
            'error_rumbo_final_deg': round(errs[-1], 1), 'deriva_imu_deg': round(log[-1][4] - log[-1][3], 1),
            'alabeo_max': max(abs(row[5]) for row in log), 'log': log}


if __name__ == '__main__':
    rows = []
    for hip, w0, off in ((120, -2.0, 180), (240, 2.0, 0), (120, -4.2, 180)):
        for control in (False, True):
            for seed in (0, 1):
                res = run(hip, w0, off, control=control, seed=seed)
                rows.append(res)
                print({k: v for k, v in res.items() if k != 'log'})
    json.dump(rows, open('rumbo.json', 'w'))
