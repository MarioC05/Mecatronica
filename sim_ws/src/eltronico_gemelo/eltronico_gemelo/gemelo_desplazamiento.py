"""Estimación de desplazamientos cortos a partir de aceleración y giro."""
import math

from .calibrar_imu import config_path as orientation_config_path

from .calibrar_imu import unit


def orientation_quaternion(roll, pitch, yaw):
    sr, cr = math.sin(roll / 2), math.cos(roll / 2)
    sp, cp = math.sin(pitch / 2), math.cos(pitch / 2)
    sy, cy = math.sin(yaw / 2), math.cos(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y * w - z * v, z * u - x * w, x * v - y * u


def rotate(vector, quaternion):
    *axis, w = quaternion
    twice_cross = tuple(2 * value for value in cross(axis, vector))
    second_cross = cross(axis, twice_cross)
    return tuple(value + w * first + second
                 for value, first, second in zip(vector, twice_cross, second_cross))


def translation_config_path():
    return orientation_config_path().with_name('desplazamiento_imu.json')


def displacement_gain(positive, negative, axis, distance):
    forward, reverse = positive[axis], negative[axis]
    if forward * reverse >= 0 or min(abs(forward), abs(reverse)) < 0.035:
        raise ValueError('Los dos movimientos deben verse en sentidos opuestos y superar 3,5 cm medidos.')
    if any(abs(values[axis]) < max(abs(v) for i, v in enumerate(values) if i != axis)
           for values in (positive, negative)):
        raise ValueError('Predomina otro eje. Repite moviendo el chasis en línea recta.')
    gain = 2 * distance / (forward - reverse)
    if not 0.15 <= abs(gain) <= 6:
        raise ValueError('La distancia estimada se aleja demasiado de la marcada. Repite el eje.')
    return gain


class ImuDisplacement:
    def __init__(self):
        self.gains = (1.0, 1.0, 1.0)
        self.axis_yaw = 0.0
        self.reset()

    def reset(self):
        self.position = (0.0, 0.0, 0.0)
        self.velocity = (0.0, 0.0, 0.0)
        self.gravity = None
        self.rest_time = 0.0

    def stop_velocity(self):
        self.velocity = (0.0, 0.0, 0.0)
        self.rest_time = 0.0

    def update(self, accel, gyro, heading, elapsed):
        if self.gravity is None:
            self.gravity = accel
        if elapsed is None or not 0 < elapsed < 0.25:
            self.stop_velocity()
            return

        omega = tuple(map(math.radians, gyro))
        # Sigue la gravedad con el giroscopio durante los empujes para no
        # confundir aceleración lineal con una inclinación del chasis.
        delta = cross(self.gravity, omega)
        gravity_size = math.hypot(*self.gravity)
        direction = unit(tuple(g + elapsed * d for g, d in zip(self.gravity, delta)))
        self.gravity = tuple(value * gravity_size for value in direction)
        linear = tuple(value - g for value, g in zip(accel, self.gravity))
        quiet = math.hypot(*linear) < 0.35 and math.hypot(*gyro) < 5
        self.rest_time = self.rest_time + elapsed if quiet else 0.0
        if self.rest_time >= 0.35:
            self.velocity = (0.0, 0.0, 0.0)
            blend = min(1.0, elapsed * 1.5)
            self.gravity = tuple(g + blend * (a - g) for a, g in zip(accel, self.gravity))
            return

        roll, pitch = self.tilt()
        corrected = tuple(value * gain for value, gain in zip(linear, self.gains))
        world = rotate(corrected, orientation_quaternion(roll, pitch, heading + self.axis_yaw))
        if quiet:
            world = (0.0, 0.0, 0.0)
        # La integración inercial abarcará gestos cortos. Amortiguar limita
        # la velocidad acumulada por el sesgo y las vibraciones del montaje.
        damping = math.exp(-elapsed / 2)
        velocity = tuple(damping * old + elapsed * acceleration
                         for old, acceleration in zip(self.velocity, world))
        self.position = tuple(p + elapsed * (old + new) / 2
                              for p, old, new in zip(self.position, self.velocity, velocity))
        self.velocity = velocity

    def tilt(self):
        gx, gy, gz = self.gravity
        return math.atan2(gy, gz), math.atan2(-gx, math.hypot(gy, gz))
