"""Lazo de posición articular sobre servos continuos con feedback. Sin dependencias de ROS.
Motor en grados 0..360 (como lo publica el servidor); articulación en radianes.
gear_ratio = grados de motor por grado de articulación (36/12 -> -3); salida: velocidad -1..1."""
import math


def unwrap_deg(previous, new):
    """Diferencia mínima en grados entre dos lecturas 0..360."""
    return (new - previous + 180.0) % 360.0 - 180.0


class Joint:
    def __init__(self, name, gear_ratio=-3.0, motor_sign=1, lower=-math.inf,
                 upper=math.inf, initial=0.0):
        if gear_ratio == 0 or not math.isfinite(gear_ratio):
            raise ValueError(f'{name}: relación no válida')
        if motor_sign not in (1, -1):
            raise ValueError(f'{name}: motor_sign debe ser 1 o -1')
        if not lower < upper:
            raise ValueError(f'{name}: límites invertidos')
        self.name = name
        self.gear_ratio = gear_ratio
        # +1 si un mando positivo hace crecer el ángulo de feedback del motor.
        self.motor_sign = motor_sign
        self.lower = lower
        self.upper = upper
        self.initial = initial
        self.motor_previous = None   # última lectura 0..360
        self.motor_total = 0.0       # grados de motor desenrollados
        self.motor_zero = None       # motor_total que corresponde a `initial`
        self.position = None         # rad
        self.velocity = 0.0          # rad/s filtrada
        self.stamp = None

    @property
    def referenced(self):
        return self.motor_zero is not None

    def measure(self, motor_deg, stamp):
        """Actualiza con una lectura del motor. Devuelve False si no es válida."""
        if motor_deg is None or not math.isfinite(motor_deg):
            return False
        if self.motor_previous is not None:
            self.motor_total += unwrap_deg(self.motor_previous, motor_deg)
        self.motor_previous = motor_deg
        if not self.referenced:
            self.position = None
            self.stamp = stamp
            return True
        new = self.initial + math.radians((self.motor_total - self.motor_zero) / self.gear_ratio)
        if self.position is not None and self.stamp is not None and stamp > self.stamp:
            raw = (new - self.position) / (stamp - self.stamp)
            self.velocity += 0.3 * (raw - self.velocity)
        self.position, self.stamp = new, stamp
        return True

    def set_zero(self, position=None):
        """La posición actual pasa a valer `position` (por defecto `initial`)."""
        if self.motor_previous is None:
            return False
        if position is not None:
            self.initial = position
        self.motor_zero = self.motor_total
        self.position = self.initial
        self.velocity = 0.0
        return True

    def set_reference(self, motor_reference_deg):
        """Calibración guardada: `motor_reference_deg` es la lectura con la articulación en
        `initial`. El feedback es absoluto por vuelta de motor: vale si arranca a ±180° de
        motor (±60° de articulación con 3:1) de esa postura."""
        if self.motor_previous is None or not math.isfinite(motor_reference_deg):
            return False
        self.motor_zero = self.motor_total - unwrap_deg(motor_reference_deg, self.motor_previous)
        self.position = self.initial + math.radians(
            (self.motor_total - self.motor_zero) / self.gear_ratio)
        self.velocity = 0.0
        return True

    def clamp(self, target):
        return min(self.upper, max(self.lower, target))

    def to_servo_command(self, joint_speed):
        """Pasa la velocidad normalizada de la articulación al signo del servo."""
        return joint_speed * math.copysign(1.0, self.gear_ratio) * self.motor_sign


class PositionLoop:
    """Rampa de consigna + proporcional con tolerancia y saturación, y vigilancias.
    El servo nunca va más lento que su margen de arranque (~27°/s de articulación) y el
    lazo por topics tarda 50-100 ms: queda un sobrepaso de 2-3°, por eso tolerancia >= 1°."""

    def __init__(self, joint, kp=0.5, max_speed=0.1, tolerance=math.radians(1.0),
                 ramp=math.radians(10.0), max_error=math.radians(15.0),
                 reverse_time=0.5, limit_margin=math.radians(3.0)):
        self.joint = joint
        self.kp, self.max_speed, self.tolerance = kp, max_speed, tolerance
        self.ramp, self.max_error = ramp, max_error
        self.reverse_time, self.limit_margin = reverse_time, limit_margin
        self.target = None      # consigna recibida (limitada)
        self.reference = None   # consigna con rampa
        self.reverse_elapsed = 0.0
        self.command = 0.0

    def reset(self):
        """Parte de la posición medida: al habilitar no hay saltos."""
        self.reference = self.joint.position
        self.reverse_elapsed = 0.0
        self.command = 0.0

    def set_target(self, target):
        """Guarda la consigna limitada. Devuelve True si se ha recortado."""
        if not math.isfinite(target):
            raise ValueError(f'{self.joint.name}: consigna no finita')
        self.target = self.joint.clamp(target)
        return self.target != target

    def step(self, dt):
        """Devuelve (mando_servo, fallo). Sin posición manda 0."""
        j = self.joint
        if j.position is None:
            self.command = 0.0
            return 0.0, None
        if self.reference is None:
            self.reset()
        target = self.target if self.target is not None else self.reference
        max_step = self.ramp * dt
        self.reference += max(-max_step, min(max_step, target - self.reference))
        error = self.reference - j.position
        if not (j.lower - self.limit_margin <= j.position <= j.upper + self.limit_margin):
            return 0.0, (f'{j.name}: medida {math.degrees(j.position):.1f}° fuera de '
                         f'[{math.degrees(j.lower):.1f}, {math.degrees(j.upper):.1f}]° + margen')
        if abs(error) > self.max_error:
            return 0.0, (f'{j.name}: error de seguimiento {math.degrees(error):.1f}° '
                         f'> {math.degrees(self.max_error):.1f}°')
        u = 0.0 if abs(error) <= self.tolerance else self.kp * error
        u = max(-self.max_speed, min(self.max_speed, u))
        # Si se mueve claramente al revés que el mando, el signo está mal: parar.
        if u != 0 and u * j.velocity < 0 and abs(j.velocity) > math.radians(5):
            self.reverse_elapsed += dt
            if self.reverse_elapsed >= self.reverse_time:
                return 0.0, (f'{j.name}: se mueve al revés que el mando; '
                             'revisar motor_sign o gear_ratio')
        else:
            self.reverse_elapsed = 0.0
        self.command = u
        return j.to_servo_command(u), None
