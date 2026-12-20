"""Mapeo de ejes PCA a articulaciones y seguimiento continuo del encoder."""
import math


JOINTS = ('hip_left', 'hip_right', 'knee_left', 'knee_right')


def wrapped_delta(angle, previous):
    return (angle - previous + 180) % 360 - 180


class Calibration:
    def __init__(self, model, config):
        legs = config['patas']
        self.legs = {int(channel): values for channel, values in legs.items()}
        if set(self.legs) != set(range(4)) or {v['articulacion'] for v in legs.values()} != set(JOINTS):
            raise ValueError('Configura PCA0–3 con cuatro articulaciones distintas.')
        self.ratios = {}
        for channel, values in self.legs.items():
            name = values['articulacion']
            if values['signo'] not in (-1, 1) or not math.isfinite(values['referencia_deg']):
                raise ValueError(f'Calibración inválida para PCA{channel}.')
            mimic = model.joints[f'motor_{name}_joint'].find('mimic')
            self.ratios[channel] = float(mimic.attrib['multiplier'])
        front = config['pca4']
        self.front_extended = front['servo_extendido_deg']
        self.front_retracted = front['servo_retraido_deg']
        if (not all(0 <= angle <= 180 for angle in (self.front_extended, self.front_retracted))
                or self.front_extended == self.front_retracted):
            raise ValueError('Calibra dos posiciones PCA4 distintas dentro de 0–180°.')
        limits = model.joints['front_pitch'].find('limit')
        self.front_low, self.front_high = (float(limits.attrib[k]) for k in ('lower', 'upper'))

    def pose(self, motor_degrees, front_servo_degrees=None):
        joints = {channel: values['referencia_deg'] + values['signo'] * motor_degrees[channel] / self.ratios[channel]
                  for channel, values in self.legs.items()}
        return self.joint_pose(joints, front_servo_degrees)

    def joint_pose(self, joint_degrees, front_servo_degrees=None):
        """Ángulos articulares por canal (grados, convenio del controlador) -> postura URDF."""
        pose = {self.legs[channel]['articulacion']: math.radians(angle)
                for channel, angle in joint_degrees.items()}
        if front_servo_degrees is None:
            pose['front_pitch'] = self.front_low
        else:
            fraction = (front_servo_degrees - self.front_extended) / (self.front_retracted - self.front_extended)
            pose['front_pitch'] = self.front_low + min(1.0, max(0.0, fraction)) * (self.front_high - self.front_low)
        return pose


class Tracker:
    MAX_RPM = 200
    # Mantiene la separación angular bajo 180° incluso a 200 RPM.
    MAX_GAP = .12

    def __init__(self, calibration):
        self.calibration = calibration
        self.previous = {}
        self.displacements = {channel: 0.0 for channel in calibration.legs}
        self.last = None
        self.lost = False
        self.front_angle = None
        self.status = 'Esperando feedback válido de PCA0–3 en la postura de referencia.'

    def lose_reference(self):
        self.lost = True
        self.status = 'Referencia perdida. Reinicia el gemelo desde una postura conocida.'

    def server_joints(self, message):
        """angle_relative_deg del servidor (cero de la pestaña CERO, filtrado de picos), si hay los cuatro."""
        joints = {}
        for servo in message.get('servos', []):
            channel, angle = servo.get('channel'), servo.get('angle_relative_deg')
            age = servo.get('feedback_age_s')
            if (channel in self.displacements and servo.get('orientation_calibrated')
                    and isinstance(angle, (int, float)) and math.isfinite(angle)
                    and age is not None and 0 <= age <= self.MAX_GAP):
                joints[channel] = float(angle)
        return joints if joints.keys() == self.displacements.keys() else None

    def front(self, message):
        micro = message.get('microservo', {})
        front = micro.get('commanded_angle')
        if front is None and micro.get('active'):
            front = micro.get('angle')
        if front is not None and math.isfinite(front):
            self.front_angle = front
        return self.front_angle

    def update(self, message, now):
        joints = self.server_joints(message)
        if joints is not None:
            # El servidor ya mantiene el cero y descarta picos: no hace falta seguir vueltas aquí.
            self.last, self.lost = now, False
            self.status = 'Ángulos articulares del servidor (cero de la pestaña CERO).'
            return self.calibration.joint_pose(joints, self.front(message))
        if self.lost:
            return None
        if self.last is not None and now - self.last > self.MAX_GAP:
            self.lose_reference()
            return None
        angles, speeds = {}, {}
        for servo in message.get('servos', []):
            channel = servo.get('channel')
            angle, age, rpm = (servo.get(key) for key in ('angle_deg', 'feedback_age_s', 'rpm'))
            if (channel in self.displacements and angle is not None and math.isfinite(angle)
                    and age is not None and 0 <= age <= self.MAX_GAP and rpm is not None
                    and math.isfinite(rpm) and abs(rpm) <= self.MAX_RPM):
                angles[channel] = angle
                speeds[channel] = rpm
        if angles.keys() != self.displacements.keys():
            missing = sorted(self.displacements.keys() - angles.keys())
            self.status = 'Feedback no fiable en ' + ', '.join(f'PCA{n}' for n in missing)
            return None
        if self.last is None:
            if message.get('armed') or any(abs(rpm) > 4 for rpm in speeds.values()):
                self.status = 'Esperando robot desarmado y ejes en reposo para tomar la referencia.'
                return None
        else:
            deltas = {channel: wrapped_delta(angles[channel], previous)
                      for channel, previous in self.previous.items()}
            maximum_delta = self.MAX_RPM * 6 * (now - self.last) + 4
            if any(abs(delta) > maximum_delta for delta in deltas.values()):
                self.lose_reference()
                return None
            for channel, delta in deltas.items():
                self.displacements[channel] += delta
        self.previous = angles
        self.last = now
        micro = message.get('microservo', {})
        front = micro.get('commanded_angle')
        if front is not None and math.isfinite(front):
            self.front_angle = front
            self.status = 'Patas referenciadas; apoyo delantero estimado a partir del PWM.'
        elif self.front_angle is not None:
            self.status = 'Patas referenciadas; apoyo delantero estimado con la última orden.'
        else:
            self.status = 'Patas referenciadas; apoyo delantero supuesto extendido.'
        return self.calibration.pose(self.displacements, self.front_angle)
