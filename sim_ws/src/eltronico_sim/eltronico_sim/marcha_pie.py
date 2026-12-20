"""Marcha WALK de ControlCore.cpp adaptada a canales PCA y grados para Gazebo."""
import math


class StandingWalk:
    def __init__(self, angles, now):
        self.start = dict(angles)
        self.previous = dict(angles)
        self.offset = {c: 360 * round(angles[c] / 360) for c in range(4)}
        self.t0 = self.last = now
        self.heading = None
        self.detail = 'WALK de pie'

    def update(self, now, yaw, yaw_rate, pitch, roll):
        if abs(self.start[4]) > 5:
            raise ValueError('WALK: iniciar de pie con la retráctil extendida')
        if max(abs(pitch), abs(roll)) > 12:
            raise ValueError('WALK: inclinación superior a 12°')
        if self.heading is None:
            self.heading = yaw
        error = math.atan2(math.sin(yaw-self.heading), math.cos(yaw-self.heading))
        steering = max(-.35, min(.35, -5 * error - .5 * yaw_rate))
        elapsed = max(0, now-self.t0)
        t = min(1, elapsed / 2)
        blend = t*t*t*(10-15*t+6*t*t)
        desired = {4: self.start[4]}
        for side, hip, knee in ((0, 1, 3), (1, 0, 2)):
            phase = (elapsed / 3 + .5 * side + .92) % 1
            if phase < .62:
                h, k = 7.2 * math.cos(math.pi * phase / .62), 0
            else:
                u = (phase-.62)/.38
                h, k = -7.2*math.cos(math.pi*u), 9.6*math.sin(math.pi*u)
            scale = 1 + steering if side == 0 else 1-steering
            for c, value in ((hip, h*scale-10), (knee, k)):
                target = self.offset[c] + value
                desired[c] = self.start[c] + blend * (target-self.start[c])
        limit = 30 * max(0, min(.1, now-self.last))
        self.last = now
        for c in desired:
            self.previous[c] += max(-limit, min(limit, desired[c]-self.previous[c]))
        return dict(self.previous)
