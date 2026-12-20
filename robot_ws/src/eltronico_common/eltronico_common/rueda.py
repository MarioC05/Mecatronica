"""Pestaña ANDAR: marcha «rueda» arrastrando con las rodillas girando sin parar (18/12/2026).

Origen: simulación PyBullet (Mecatronica_loca/pruebas_12-12/sim_arrastre). Caderas fijas y rodillas
girando sincronizadas por posición; el rumbo se corrige con el giróscopo de la IMU:
  - adelante: caderas 120°, rodillas desfasadas media vuelta, se dirige separando las caderas;
  - atrás: caderas 240°, rodillas en fase, se dirige desfasando un poco las rodillas;
  - caderas 180°: lo que probó el usuario en el robot (en simulación volcaba).

Fases: POSE (lleva a la pose inicial, despacio) -> CAL (1 s quieto: sesgo del giróscopo) -> RUN.
Ángulos en grados de articulación respecto al cero guardado, sin envolver; canal = PCA.
Mandos devueltos en el sentido articular (+ = ángulo +), normalizados -1..1.
"""
import math

HIPS = (0, 1)
KNEES = (2, 3)
# Canales que la corrección positiva mueve en +: en el simulador, cadera PCA0 +δ / PCA1 -δ (o rodilla
# PCA2 adelantada y PCA3 retrasada) giraba a +yaw.
STEER_PLUS = {'caderas': 0, 'fase': 2}

MODES = {
    'adelante': {'title': 'Rueda adelante', 'hip': 120.0, 'knee_offset': 180.0, 'speed': -2.0,
                 'steer': 'caderas', 'kp': 2.0, 'ki': .4, 'limit': 15.0},
    'atras': {'title': 'Rueda atrás', 'hip': 240.0, 'knee_offset': 0.0, 'speed': 2.0,
              'steer': 'fase', 'kp': 4.0, 'ki': 1.0, 'limit': 90.0},
    'cadera180': {'title': 'Rueda caderas 180°', 'hip': 180.0, 'knee_offset': 0.0, 'speed': 2.0,
                  'steer': 'fase', 'kp': 4.0, 'ki': 1.0, 'limit': 90.0},
    # 18/12/2026, idea del usuario: una vuelta completa de UNA rodilla cada vez al 50 %, nunca dos motores
    # a la vez. Primero una vuelta de cada rodilla para aprender cuánto gira el robot con cada una (IMU);
    # después solo se da la vuelta de la rodilla que deja el rumbo más cerca del inicial. Caderas en neutro:
    # el usuario deja el robot colocado.
    'pasos_adelante': {'title': 'Paso a paso con IMU (adelante)', 'kind': 'pasos', 'speed': -2.0,
                       'hip': 0.0, 'steer': 'rodilla'},
    'pasos_atras': {'title': 'Paso a paso con IMU (atrás)', 'kind': 'pasos', 'speed': 2.0,
                    'hip': 0.0, 'steer': 'rodilla'},
    # 18/12/2026: sale a 20 cm del escalón con un tubo de pie (Ø 11 cm) delante; el ultrasonido decide el lado.
    'esquivar': {'title': 'Esquivar obstáculo hasta el escalón', 'kind': 'pasos', 'avoid': True, 'speed': -2.0,
                 'hip': 0.0, 'steer': 'rodilla'},
    # 18/12/2026: tras calibrar, gira +90°, avanza un poco, gira -90° y sigue recto (prueba de maniobra).
    'giro90': {'title': 'Giro 90 + avance + giro -90 + recto', 'kind': 'pasos', 'routine': True, 'speed': -2.0,
               'hip': 0.0, 'steer': 'rodilla'},
    # 19/12/2026: anda recto (rumbo con IMU) hasta ver un obstáculo a menos de 30 cm y hace la maniobra del 7.
    'aprox_giro90': {'title': 'Recto hasta 30 cm + giro 90 (como el 7)', 'kind': 'pasos', 'routine': True,
                     'approach': True, 'speed': -2.0, 'hip': 0.0, 'steer': 'rodilla',
                     # 20/12: el usuario: en obstáculo el motor derecho (PCA2, rodilla dcha.) al 60 %.
                     'knee_cmd': {2: .6}},
}
MODE_ORDER = ('adelante', 'atras', 'cadera180', 'pasos_adelante', 'pasos_atras', 'esquivar', 'giro90',
              'aprox_giro90')
# Colores de los NeoPixel por fase (depuración, 18/12/2026).
PHASE_COLORS = {
    'POSE': (255, 255, 255), 'CAL': (255, 255, 255), 'RUN': (0, 200, 255), 'APRENDER': (255, 180, 0),
    'APROX': (255, 60, 120), 'GIRO1': (170, 0, 255), 'AVANCE1': (255, 90, 0), 'GIRO2': (0, 220, 255), 'AVANCE2': (0, 0, 255),
    'APROXIMAR': (0, 0, 255), 'MIRAR_IZQ': (255, 0, 170), 'MIRAR_DER': (255, 0, 170), 'GIRAR': (170, 0, 255),
    'RODEAR': (255, 90, 0), 'VOLVER': (0, 220, 255), 'FINAL': (0, 0, 255), 'STEP': (0, 200, 255),
}


def wrap(angle):
    angle = (angle + 180.0) % 360.0 - 180.0
    return 180.0 if angle == -180.0 else angle


class WheelGait:
    KP = .02                      # mando por grado de error (10° -> 0,2)
    POSE_SPEED = .35              # mando máx. al llevar a la pose
    POSE_TOL_DEG = 4.0
    POSE_DWELL_S = .3
    POSE_TIMEOUT_S = 20.0
    CAL_S = 1.0
    RAD_S_TO_CMD = 3 * 60 / (2 * math.pi) / 120   # articulación rad/s -> mando (120 rpm de motor = 1)
    MIN_SPEED, MAX_SPEED, SPEED_STEP = .5, 4.0, .5
    FOLLOW_LIMIT_DEG = 45.0       # una articulación que no sigue la consigna durante FOLLOW_S -> parada
    FOLLOW_S = 1.0
    HIP_CMD_LIMIT = .5
    # Paso a paso (modos 'pasos_*')
    STEP_CMD = .5                 # 50 %
    # 19/12/2026 (usuario): caminar y esquivar empiezan con las caderas a 140° (y se sujetan ahí) y las
    # dos rodillas a -5°; cada vuelta de rodilla termina otra vez en -5° (no en «inicio + 360»).
    # 19/12 (2.ª prueba): 160/-110. En PyBullet 140/-5 casi no avanzaba (0,2 cm/vuelta) y 160/-110 da
    # ~10 cm/vuelta (zigzag de ±40° por vuelta) y se sale menos del cubo al girar (~20 mm frente a 41).
    # SI NO VA BIEN EN EL ROBOT, VOLVER A LOS DE ANTES: STEP_HIP_POSE = 140.0, STEP_KNEE_POSE = -5.0
    # 19/12 (tarde): probado 160/-110 en el robot; el usuario prefiere volver a 140/-5.
    STEP_HIP_POSE = 140.0
    STEP_KNEE_POSE = -5.0
    STEP_TURN_DEG = 360.0         # una vuelta completa de la rodilla (3 de motor)
    STEP_SLOW_DEG = 25.0          # últimos grados: frena hasta STEP_MIN_CMD
    STEP_MIN_CMD = .15
    STEP_TOL_DEG = 4.0
    STEP_SETTLE_S = .8            # quieto tras cada vuelta: se mide el giro y se recalibra el giróscopo
    STEP_STALL_S = 3.0            # sin avanzar 2° en este tiempo -> parada
    STEP_LEARN_RATE = .5          # media móvil del efecto de cada rodilla en el rumbo
    STEP_DEADBAND_DEG = 2.0       # rumbo casi recto: alternar rodillas
    STILL_BLEND = .5              # en cada pausa quieto se recalibra el sesgo (media móvil)
    # Esquivar (modo 'esquivar'). Distancias del ultrasonido en cm, rumbos en grados (+ = izquierda).
    OBST_CM = 16.0                # sale a 20 cm del escalón: algo más cerca es el tubo
    STOP_CM = 8.0                 # llega: a esta distancia del escalón, encarado
    MIN_CM = 4.0                  # avanzando con algo tan cerca: parada
    SCAN_DEG = 30.0
    AVOID_DEG = 60.0              # 18/12: con 75° se pasaba; a 45° no le da para apartarse en 20 cm
    ANGLES = (45.0, 60.0, 75.0)
    LATERAL_CM = 20.0             # 18/12: al desplazarse de lado esto, enderezar (se pasaba); +/- de 5 en 5
    RODEAR_MAX_TURNS = 12
    CM_PER_TURN_DEFAULT = 3.0     # hasta medirlo con el ultrasonido (vueltas de frente)
    AIM_TOL_DEG = 8.0
    ROUTINE_ANGLE = 90.0          # modo 'giro90'; A cambia entre ROUTINE_ANGLES
    ROUTINE_ANGLES = (60.0, 75.0, 90.0)
    ROUTINE_ADVANCE_TURNS = 15    # vueltas avanzando girado; 19/12: fijo a 15 por el usuario (por vueltas, no distancia)
    APPROACH_CM = 30.0            # modo 8: anda recto hasta ver algo a menos de esto
    ROUTINE_MAX_TURNS = 120       # recto al final hasta el ultrasonido a STOP_CM; esto es solo el tope de seguridad
    HIP_HOLD_TOL_DEG = 2.0        # 18/12: caderas sujetas en la posición del arranque (el neutro deriva)
    HIP_HOLD_MAX = .3
    TRANSLATION_PENALTY = 6.0     # al girar, castiga avanzar o retroceder (combina vueltas adelante/atrás)
    AVOID_MAX_TURNS = 80
    REVERSE_KNEES = (3,)          # 18/12: a PCA2 (rodilla dcha.) le cuesta ir hacia atrás: solo PCA3 da vueltas atrás
    SIDES = ('izquierda', 'derecha', 'auto')   # por dónde rodea; 'auto': mira ±30° y elige el más libre

    def __init__(self):
        self.mode = 'adelante'
        self.speed = abs(MODES['adelante']['speed'])
        self.imu_steer = True
        self.invert = False
        self.avoid_lateral = self.LATERAL_CM
        self.avoid_angle = self.AVOID_DEG
        self.avoid_side = 'izquierda'      # pedido por el usuario el 18/12
        self.routine_angle = self.ROUTINE_ANGLE
        self.routine_advance = self.ROUTINE_ADVANCE_TURNS
        self.reset()

    def reset(self):
        self.phase = None
        self.walk_after_pose = False
        self.targets = {}
        self.pose = {}
        self.knee_start = {}
        self.started = self.phase_since = None
        self.dwell = None
        self.heading = 0.0
        self.bias = 0.0               # sesgo si la IMU da solo el giro vertical (pruebas, simulación)
        self.bias_vec = None          # sesgo del giróscopo (x, y, z) °/s
        self.up = None                # eje vertical en el marco de la IMU (acelerómetro en reposo)
        self.cal = []
        self.settle_samples = []
        self.integral = 0.0
        self.correction = 0.0
        self.last = None
        self.behind = {}
        self.detail = ''
        self.imu_ok = False
        self.done = False
        self.effects = {c: None for c in KNEES}   # giro del robot (°) por vuelta de cada rodilla
        self.reverse_effects = {c: None for c in KNEES}   # ídem dando la vuelta hacia atrás
        self.target = 0.0
        self.net = 0                               # vueltas adelante - atrás desde que empezó a girar
        self.distance = None                       # ultrasonido (cm) que pone el servidor
        self.dist = None                           # mediana medida quieto
        self.dist_samples = []
        self.avoid = None
        self.hip_hold = None                       # caderas sujetas (paso a paso)
        self.lateral = self.forward = 0.0          # desplazamiento estimado (cm; lateral + = izquierda)
        self.cm_samples = []
        self.cm_per_turn = None
        self.turn = None                           # vuelta en curso: canal, inicio, objetivo, rumbo antes...
        self.turns = 0
        self.last_knee = None
        self.queue = []

    def config(self):
        return MODES[self.mode]

    def set_mode(self, mode):
        if mode not in MODES:
            raise ValueError(f'Andar: modo desconocido {mode}.')
        if self.phase is not None:
            raise ValueError('Andar: para (Espacio) antes de cambiar de modo.')
        self.mode = mode

    def change_speed(self, delta):
        self.speed = round(max(self.MIN_SPEED, min(self.MAX_SPEED, self.speed + delta)), 2)
        return self.speed

    def start(self, angles, now, walk=True):
        """angles: {canal: grados}. walk=False: solo llevar a la pose."""
        cfg = self.config()
        self.reset()
        self.walk_after_pose = walk
        if cfg.get('kind') == 'pasos':
            # Pose de salida: caderas a 140° y rodillas a -5° (por el camino corto); luego se calibra el
            # giróscopo y se empieza. Las caderas se sujetan en 140° todo el movimiento.
            self.started = self.phase_since = now
            self.queue = [(c, 1) for c in KNEES]     # aprender: una vuelta de cada rodilla
            pose = {c: angles[c] + wrap(self.STEP_HIP_POSE - angles[c]) for c in HIPS}
            pose.update({c: angles[c] + wrap(self.STEP_KNEE_POSE - angles[c]) for c in KNEES})
            self.pose, self.targets = pose, dict(pose)
            self.walk_after_pose = walk           # 19/12: walk=False = solo llevar a la pose inicial (botón 3)
            self.phase, self.cal = 'POSE', []
            self.hip_hold = {c: pose[c] for c in HIPS}
            if cfg.get('routine'):
                # Modo 7: aprende con las dos vueltas que giran hacia el mismo lado y se compensan en avance
                # (forman parte del primer giro). Modo 8: va a andar recto, aprende las dos hacia delante.
                approach = bool(cfg.get('approach'))
                self.queue = [(KNEES[0], 1), (KNEES[1], 1)] if approach else [(KNEES[0], 1), (KNEES[1], -1)]
                self.avoid = {'state': 'APROX' if approach else 'GIRO1', 'count': 0, 'angle': self.routine_angle,
                              'advance': self.routine_advance, 'routine': True}
            if cfg.get('avoid'):
                # Con el tubo a ~9 cm: las vueltas atrás compensan las de delante (sin avanzar casi nada).
                self.queue = [(c, d) for c in KNEES for d in ((1, -1) if c in self.REVERSE_KNEES else (1,))]
                self.avoid = {'state': 'APROXIMAR', 'side': 0, 'left': None, 'right': None, 'count': 0,
                              'initial': None, 'prefer': self.avoid_side,
                              'lateral_cm': self.avoid_lateral, 'angle': self.avoid_angle}
            self.detail = (f'POSE: caderas a {self.STEP_HIP_POSE:g}° y rodillas a {self.STEP_KNEE_POSE:g}° '
                           f'antes de calibrar')
            return
        pose = {c: angles[c] + wrap(cfg['hip'] - angles[c]) for c in HIPS}
        pose[KNEES[0]] = angles[KNEES[0]] + wrap(0.0 - angles[KNEES[0]])
        pose[KNEES[1]] = angles[KNEES[1]] + wrap(cfg['knee_offset'] - angles[KNEES[1]])
        self.pose = pose
        self.targets = dict(pose)
        self.started = self.phase_since = now
        self.phase = 'POSE'
        self.detail = 'POSE: llevando a la pose inicial'

    def _rate(self, imu):
        """Giro alrededor del eje vertical real (°/s), sin sesgo; None sin IMU.
        imu: número (giro vertical ya calculado) o {'gyro': (x,y,z), 'accel': (x,y,z)}."""
        if imu is None:
            return None
        if isinstance(imu, (int, float)):
            return imu - self.bias
        bias = self.bias_vec or (0.0, 0.0, 0.0)
        up = self.up or (0.0, 0.0, 1.0)
        return sum((g - b) * u for g, b, u in zip(imu['gyro'], bias, up))

    def _calibrate(self, samples, blend):
        """Robot quieto: el giróscopo debería marcar 0 (sesgo) y el acelerómetro apunta hacia arriba."""
        if not samples:
            return
        if isinstance(samples[0], (int, float)):
            mean = sum(samples) / len(samples)
            self.bias = mean if blend >= 1 else (1 - blend) * self.bias + blend * mean
            return
        gyro = [sum(s['gyro'][i] for s in samples) / len(samples) for i in range(3)]
        accel = [sum(s['accel'][i] for s in samples) / len(samples) for i in range(3)]
        norm = sum(a * a for a in accel) ** .5
        up = tuple(a / norm for a in accel) if 6.0 < norm < 14.0 else (self.up or (0.0, 0.0, 1.0))
        if blend >= 1 or self.bias_vec is None:
            self.bias_vec, self.up = tuple(gyro), up
        else:
            self.bias_vec = tuple((1 - blend) * b + blend * g for b, g in zip(self.bias_vec, gyro))
            mixed = [(1 - blend) * a + blend * b for a, b in zip(self.up, up)]
            length = sum(m * m for m in mixed) ** .5
            self.up = tuple(m / length for m in mixed)

    def _enter(self, phase, now, detail):
        self.phase, self.phase_since, self.detail = phase, now, detail

    def update(self, angles, gyro_z, now):
        """Devuelve {canal: mando articular} o {} para dejar los motores en neutro.
        gyro_z: giro vertical en °/s (o None sin IMU válida)."""
        cfg = self.config()
        dt = 0.0 if self.last is None else min(.1, now - self.last)
        self.last = now
        self.imu_ok = gyro_z is not None
        if self.phase == 'POSE':
            errors = {c: self.targets[c] - angles[c] for c in self.targets}
            if all(abs(e) <= self.POSE_TOL_DEG for e in errors.values()):
                self.dwell = now if self.dwell is None else self.dwell
                if now - self.dwell >= self.POSE_DWELL_S:
                    if not self.walk_after_pose:
                        self.done = True
                        self._enter(None, now, f'{cfg["title"]}: en la pose inicial.')
                        return {}
                    self._enter('CAL', now, 'CAL: quieto, calibrando el giróscopo')
                    self.cal = []
                return {}
            self.dwell = None
            sequential = cfg.get('kind') == 'pasos'
            if now - self.phase_since > self.POSE_TIMEOUT_S * (2 if sequential else 1):
                worst = max(errors, key=lambda c: abs(errors[c]))
                raise ValueError(f'Andar: PCA{worst} no llega a la pose ({errors[worst]:+.0f}°).')
            if sequential:
                # Paso a paso: un motor cada vez (caderas y luego cada rodilla; nunca dos rodillas a la vez).
                # Las caderas que ya llegaron se sujetan.
                moving = next(c for c in HIPS + KNEES if abs(errors[c]) > self.POSE_TOL_DEG)
                commands = {c: 0.0 for c in errors}
                for c in HIPS:
                    if c != moving and abs(errors[c]) > self.HIP_HOLD_TOL_DEG:
                        commands[c] = max(-self.HIP_HOLD_MAX, min(self.HIP_HOLD_MAX, self.KP * 2 * errors[c]))
                commands[moving] = max(-self.POSE_SPEED, min(self.POSE_SPEED, self.KP * 2 * errors[moving]))
                self.detail = f'POSE: PCA{moving} hacia {wrap(self.targets[moving]):+.0f}°'
                return commands
            return {c: max(-self.POSE_SPEED, min(self.POSE_SPEED, self.KP * 2 * e)) if abs(e) > 1 else 0.0
                    for c, e in errors.items()}
        if self.phase in ('CAL', 'STEP') and self.hip_hold is not None:
            hips = self.hold_hips(angles)
            commands = self._step_phase(angles, gyro_z, now, dt, cfg)
            return {**hips, **commands}
        return self._phase_update(angles, gyro_z, now, dt, cfg)

    def hold_hips(self, angles):
        """Caderas fijas en la posición de arranque: con el neutro algo desviado se iban moviendo."""
        commands = {}
        for c, hold in self.hip_hold.items():
            error = hold - angles[c]
            commands[c] = (max(-self.HIP_HOLD_MAX, min(self.HIP_HOLD_MAX, self.KP * 2 * error))
                           if abs(error) > self.HIP_HOLD_TOL_DEG else 0.0)
        return commands

    def _step_phase(self, angles, gyro_z, now, dt, cfg):
        return self._phase_update(angles, gyro_z, now, dt, cfg)

    def _phase_update(self, angles, gyro_z, now, dt, cfg):
        if self.phase == 'CAL':
            if gyro_z is not None:
                self.cal.append(gyro_z)
            if self.distance is not None:
                self.dist_samples.append(self.distance)
            if now - self.phase_since >= self.CAL_S:
                self._calibrate(self.cal, 1.0)
                if self.dist_samples:
                    self.dist = sorted(self.dist_samples)[len(self.dist_samples) // 2]
                self.dist_samples = []
                if self.avoid is not None:
                    self.avoid['initial'] = self.dist   # antes de moverse: tubo o escalón
                self.heading = self.integral = self.correction = 0.0
                self.knee_start = {c: angles[c] for c in KNEES}
                self._enter('STEP' if cfg.get('kind') == 'pasos' else 'RUN', now, 'RUN: andando')
            return {}
        if self.phase == 'STEP':
            rate = self._rate(gyro_z)
            if rate is not None:
                self.heading += rate * dt
            if self.turn is not None and self.turn['settle'] is not None:
                if gyro_z is not None:
                    self.settle_samples.append(gyro_z)
                if self.distance is not None:
                    self.dist_samples.append(self.distance)
            return self.step_update(angles, now)
        if self.phase != 'RUN':
            return {}
        t = now - self.phase_since
        rate = self._rate(gyro_z)
        if rate is not None:
            self.heading += rate * dt
        if self.imu_steer and gyro_z is not None:
            error = -self.heading * (-1 if self.invert else 1)
            cap = cfg['limit']
            self.integral = max(-cap / cfg['ki'], min(cap / cfg['ki'], self.integral + error * dt))
            self.correction = max(-cap, min(cap, cfg['kp'] * error + cfg['ki'] * self.integral))
        else:
            self.correction = 0.0
        speed_deg = math.degrees(math.copysign(self.speed, cfg['speed']))
        plus = STEER_PLUS[cfg['steer']]
        targets = {}
        for c in HIPS:
            delta = self.correction if cfg['steer'] == 'caderas' else 0.0
            targets[c] = self.pose[c] + (delta if c == plus else -delta)
        for c in KNEES:
            half = self.correction / 2 if cfg['steer'] == 'fase' else 0.0
            targets[c] = self.knee_start[c] + speed_deg * t + (half if c == plus else -half)
        self.targets = targets
        commands = {}
        ff = math.copysign(self.speed, cfg['speed']) * self.RAD_S_TO_CMD
        for c, target in targets.items():
            error = target - angles[c]
            if abs(error) > self.FOLLOW_LIMIT_DEG:
                self.behind.setdefault(c, now)
                if now - self.behind[c] > self.FOLLOW_S:
                    raise ValueError(f'Andar: PCA{c} no sigue la marcha ({error:+.0f}°).')
            else:
                self.behind.pop(c, None)
            if c in HIPS:
                commands[c] = max(-self.HIP_CMD_LIMIT, min(self.HIP_CMD_LIMIT, self.KP * 2 * error))
            else:
                commands[c] = max(-1.0, min(1.0, ff + self.KP * error))
        self.detail = (f'RUN: {self.speed:.1f} rad/s | rumbo {self.heading:+.1f}° | corrección {self.correction:+.1f}'
                       + ('' if gyro_z is not None else ' | SIN IMU: no corrige el rumbo'))
        return commands

    def primitive_effect(self, channel, direction):
        """Giro del robot (°) por una vuelta de `channel` hacia delante (+1) o hacia atrás (-1)."""
        if direction > 0:
            if self.effects[channel] is None and self.reverse_effects[channel] is not None:
                return -self.reverse_effects[channel]          # hasta medirla: la contraria de atrás
            return self.effects[channel]
        if self.reverse_effects[channel] is not None:
            return self.reverse_effects[channel]
        forward = self.effects[channel]
        return None if forward is None else -forward   # hasta medirla: la contraria

    def pause(self, now):
        """El servidor espera al feedback: el tiempo parado no cuenta como «no avanza»."""
        if self.turn is not None and self.turn.get('settle') is None:
            self.turn['best_t'] = now
        self.last = now

    def choose_knee(self, allow_reverse=False):
        """(canal, sentido) de la vuelta que deja el rumbo más cerca del objetivo (en contra de la
        desviación). Con el rumbo casi en el objetivo se alternan para avanzar sin sesgo. Al girar
        (allow_reverse) puede dar vueltas hacia atrás y evita avanzar o retroceder en neto."""
        error = self.heading - self.target
        if any(self.primitive_effect(c, 1) is None for c in KNEES) or not self.imu_ok:
            return (KNEES[0] if self.last_knee != KNEES[0] else KNEES[1]), 1
        options = [(c, 1) for c in KNEES] + (
            [(c, -1) for c in KNEES if c in self.REVERSE_KNEES] if allow_reverse else [])
        known = {o: self.primitive_effect(*o) for o in options}
        if not allow_reverse and abs(error) <= self.STEP_DEADBAND_DEG and self.last_knee is not None:
            other = KNEES[0] if self.last_knee == KNEES[1] else KNEES[1]
            if abs(error + known[(other, 1)]) <= abs(error) + self.STEP_DEADBAND_DEG:
                return other, 1

        def cost(option):
            value = abs(error + known[option])
            if allow_reverse:
                value += self.TRANSLATION_PENALTY * abs(self.net + option[1])
            return value
        # Primero las vueltas que de verdad acercan el rumbo al objetivo; entre ellas, la que menos
        # avanza o retrocede en neto. (Sin PCA2 hacia atrás, girar a un lado obliga a avanzar algo.)
        improving = [o for o in known if abs(error + known[o]) < abs(error) - 1.0]
        return min(improving or list(known), key=cost)

    def routine_decide(self):
        """Modo giro90: GIRO1 (+ángulo) -> AVANCE1 (n vueltas) -> GIRO2 (0°) -> AVANCE2 (recto)."""
        a, d = self.avoid, self.dist
        steps = [abs(e) for e in list(self.effects.values()) + list(self.reverse_effects.values()) if e]

        def aimed():                                          # con el objetivo ACTUAL (antes se usaba el viejo)
            return abs(self.heading - self.target) <= max(self.AIM_TOL_DEG, .5 * min(steps) if steps else 0.0)
        if self.turns >= self.ROUTINE_MAX_TURNS:
            raise ValueError(f'Giro 90: {self.turns} vueltas sin ver obstáculo a {self.STOP_CM:g} cm; parado.')
        state = a['state']
        if state == 'APROX':
            self.target = 0.0
            if d is not None and d < self.APPROACH_CM:          # obstáculo a menos de 30 cm: maniobra del 7
                a['state'], a['count'], self.net = 'GIRO1', 0, 0
                return self.routine_decide()
            a['count'] += 1
            return False
        if state == 'GIRO1':
            self.target = a['angle']
            if aimed():
                a['state'], a['count'] = 'AVANCE1', 0
                return self.routine_decide()
            return True
        if state == 'AVANCE1':
            if a['count'] >= a['advance']:
                a['state'], self.target, self.net = 'GIRO2', 0.0, 0
                return True
            a['count'] += 1
            return False
        if state == 'GIRO2':
            if aimed():
                a['state'], a['count'] = 'AVANCE2', 0
                return self.routine_decide()
            return True
        if state == 'AVANCE2':
            if d is not None and d < self.STOP_CM:            # 18/12: recto hasta ver algo a menos de 8 cm
                return None
            a['count'] += 1
            return False
        return False

    def avoid_decide(self):
        """Máquina de estados de esquivar; se llama quieto, entre vueltas. Devuelve allow_reverse."""
        a, d = self.avoid, self.dist
        # Apuntado si falta menos que media vuelta de la rodilla que menos gira (si no, se pasaba).
        steps = [abs(e) for e in list(self.effects.values()) + list(self.reverse_effects.values()) if e]
        aimed = abs(self.heading - self.target) <= max(self.AIM_TOL_DEG, .5 * min(steps) if steps else 0.0)
        if self.turns >= self.AVOID_MAX_TURNS:
            raise ValueError(f'Esquivar: {self.turns} vueltas sin llegar; parado.')
        state = a['state']
        if state == 'APROXIMAR':
            # El obstáculo se decide con la lectura de antes de moverse: luego el escalón también se acerca.
            self.target = 0.0
            first = a['initial']
            if first is None and d is None:
                raise ValueError('Esquivar necesita el ultrasonido: arranca el servidor con '
                                 '--distance-backend gpio y comprueba la pestaña DISTANCIA.')
            if first is not None and first < self.OBST_CM and a['left'] is None:
                self.net = 0
                if a['prefer'] == 'auto':
                    a['state'], self.target = 'MIRAR_IZQ', self.SCAN_DEG
                else:
                    a['side'] = 1 if a['prefer'] == 'izquierda' else -1
                    a['left'] = a['right'] = 0.0
                    a['state'], self.target = 'GIRAR', a['side'] * a['angle']
                return True
            a['state'] = 'FINAL'
            return self.avoid_decide()
        if state == 'MIRAR_IZQ':
            if aimed:
                a['left'] = d
                a['state'], self.target = 'MIRAR_DER', -self.SCAN_DEG
            return True
        if state == 'MIRAR_DER':
            if aimed:
                a['right'] = d
                left, right = a['left'] or 0.0, a['right'] or 0.0
                a['side'] = 1 if left >= right else -1
                a['state'], self.target = 'GIRAR', a['side'] * a['angle']
            return True
        if state == 'GIRAR':
            if aimed:
                a['state'], a['count'] = 'RODEAR', 0
                return self.avoid_decide()
            return True
        if state == 'RODEAR' and d is not None and d < self.STOP_CM + 4:
            a['state'], self.target, self.net = 'VOLVER', 0.0, 0         # ya delante del escalón: endereza
            return True
        if state in ('RODEAR', 'FINAL') and d is not None and d < self.MIN_CM and not (
                state == 'FINAL' and d < self.STOP_CM):
            raise ValueError(f'Esquivar: algo a {d:.0f} cm avanzando ({state}); parado.')
        if state == 'RODEAR':
            if abs(self.lateral) + self.straighten_drift() >= a['lateral_cm'] or a['count'] >= self.RODEAR_MAX_TURNS:
                a['state'], self.target, self.net = 'VOLVER', 0.0, 0     # se ha desplazado lo bastante: endereza
                return True
            a['count'] += 1
            return False
        if state == 'VOLVER':
            if aimed:
                a['state'] = 'FINAL'
                return self.avoid_decide()
            return True
        if state == 'FINAL':
            if d is not None and d < self.STOP_CM:
                return None
            return False
        return False

    def step_update(self, angles, now):
        """Una vuelta de una sola rodilla cada vez; entre vueltas, quieto y se mide el giro del robot."""
        cfg = self.config()
        sign = math.copysign(1, cfg['speed'])
        turn = self.turn
        if turn is None:
            direction = 1
            if (self.avoid is None and self.mode == 'pasos_adelante' and self.dist is not None
                    and self.dist < self.STOP_CM):
                # 19/12 (noche): andar recto frena solo con algo delante a menos de 8 cm (medido quieto).
                self.done = True
                self._enter(None, now, f'Andar: parado, obstáculo a {self.dist:.0f} cm (< {self.STOP_CM:g} cm).')
                return {}
            if self.queue:
                channel, direction = self.queue.pop(0)
            else:
                allow_reverse = False
                if self.avoid is not None:
                    routine = self.avoid.get('routine')
                    allow_reverse = self.routine_decide() if routine else self.avoid_decide()
                    if allow_reverse is None:
                        self.done = True
                        if routine:
                            where = '' if self.dist is None else f' ({self.dist:.0f} cm del ultrasonido)'
                            self._enter(None, now, f'Giro 90: terminado{where}, rumbo {self.heading:+.0f}°.')
                        else:
                            self._enter(None, now, f'Esquivar: listo delante del escalón ({self.dist:.0f} cm), '
                                                   f'por la {"izquierda" if self.avoid["side"] > 0 else "derecha" if self.avoid["side"] else "recta"}.')
                        return {}
                channel, direction = self.choose_knee(allow_reverse)
            # Una vuelta, pero terminando justo en STEP_KNEE_POSE (-5°): si empezó desviada, la vuelta lo
            # corrige en vez de arrastrar el error.
            nominal = angles[channel] + sign * direction * self.STEP_TURN_DEG
            self.turn = turn = {'channel': channel, 'direction': direction, 'start': angles[channel],
                                'dist': self.dist,
                                'target': nominal + wrap(self.STEP_KNEE_POSE - nominal),
                                'heading': self.heading, 'best': angles[channel], 'best_t': now,
                                'settle': None}
            self.targets = {channel: turn['target']}
        channel = turn['channel']
        sign = sign * turn['direction']
        remaining = (turn['target'] - angles[channel]) * sign
        learning = 'aprendiendo' if any(e is None for e in self.effects.values()) else 'corrigiendo'
        effects = ' '.join(f'PCA{c} {"?" if e is None else f"{e:+.1f}°"}' for c, e in self.effects.items())
        if turn['settle'] is None:
            if remaining <= self.STEP_TOL_DEG:
                turn['settle'] = now
            else:
                progress = (angles[channel] - turn['best']) * sign
                if progress >= 2.0:
                    turn['best'], turn['best_t'] = angles[channel], now
                elif now - turn['best_t'] > self.STEP_STALL_S:
                    raise ValueError(f'Andar: PCA{channel} no avanza en su vuelta '
                                     f'(faltan {remaining:.0f}°).')
                full = cfg.get('knee_cmd', {}).get(channel, self.STEP_CMD)
                command = full if remaining > self.STEP_SLOW_DEG else max(
                    self.STEP_MIN_CMD, full * remaining / self.STEP_SLOW_DEG)
                self.detail = (f'VUELTA {self.turns + 1}: PCA{channel} faltan {remaining:.0f}° | rumbo '
                               f'{self.heading:+.1f}° | {learning} [{effects}]')
                return {channel: sign * command}
        if now - turn['settle'] < self.STEP_SETTLE_S:
            self.detail = f'VUELTA {self.turns + 1}: PCA{channel} hecha, midiendo el giro | rumbo {self.heading:+.1f}°'
            return {}
        change = self.heading - turn['heading']
        # Quieto: recalibrar el sesgo y el eje vertical con lo medido en la pausa (quita la deriva).
        self._calibrate(self.settle_samples[len(self.settle_samples) // 3:], self.STILL_BLEND)
        self.settle_samples = []
        if self.dist_samples:
            ordered = sorted(self.dist_samples)
            self.dist = ordered[len(ordered) // 2]
        self.dist_samples = []
        if self.imu_ok:
            table = self.effects if turn['direction'] > 0 else self.reverse_effects
            old = table[channel]
            table[channel] = change if old is None else (
                (1 - self.STEP_LEARN_RATE) * old + self.STEP_LEARN_RATE * change)
        self.net += turn['direction']
        self.track_motion(turn)
        self.turns += 1
        self.last_knee = channel
        self.turn = None
        self.detail = f'VUELTA {self.turns}: PCA{channel} giró el robot {change:+.1f}° | rumbo {self.heading:+.1f}°'
        return {}

    def led_key(self):
        """Fase para los colores de los NeoPixel."""
        if self.phase in (None, 'POSE', 'CAL', 'RUN'):
            return self.phase
        if self.queue or (self.turn is not None and any(e is None for e in self.effects.values())
                          and self.avoid is not None and not self.avoid.get('routine')):
            return 'APRENDER'
        if self.avoid is not None:
            return self.avoid['state']
        return 'STEP'

    def led_style(self):
        """Cómo pintar el color de la fase: 'turn' (vuelta adelante, brillo alto), 'back' (vuelta atrás,
        parpadeo) o 'pause' (quieto midiendo el giro, brillo bajo)."""
        turn = self.turn
        if turn is None or turn['settle'] is not None:
            return 'pause' if self.phase == 'STEP' else 'turn'
        return 'back' if turn['direction'] < 0 else 'turn'

    def straighten_drift(self):
        """Desplazamiento lateral (cm) que añadirá enderezar desde el rumbo actual: las vueltas que giran
        hacia 0° avanzando (PCA2 no va hacia atrás) se mueven a la vez de lado."""
        heading = self.heading
        toward = [e for (c, d), e in ((o, self.primitive_effect(*o)) for o in
                                      [(c, 1) for c in KNEES] + [(c, -1) for c in KNEES if c in self.REVERSE_KNEES])
                  if e is not None and d > 0 and e * heading < 0]
        if not toward or not heading:
            return 0.0
        turns = abs(heading) / max(abs(e) for e in toward)
        return turns * (self.cm_per_turn or self.CM_PER_TURN_DEFAULT) * abs(math.sin(math.radians(heading / 2)))

    def track_motion(self, turn):
        """Estima el desplazamiento de la vuelta. Los cm por vuelta se miden con el ultrasonido en las
        vueltas de frente (rumbo < 12°): lo que se acerca o se aleja el obstáculo."""
        before, after, direction = turn['dist'], self.dist, turn['direction']
        if before is not None and after is not None and abs(turn['heading']) < 12 and abs(self.heading) < 12:
            sample = (before - after) * direction
            if .3 < sample < 12:
                self.cm_samples.append(sample)
                ordered = sorted(self.cm_samples)
                self.cm_per_turn = ordered[len(ordered) // 2]
        step = (self.cm_per_turn or self.CM_PER_TURN_DEFAULT) * direction
        mean = math.radians((turn['heading'] + self.heading) / 2)
        self.lateral += step * math.sin(mean)
        self.forward += step * math.cos(mean)

    def state(self):
        cfg = self.config()
        return {'mode': self.mode, 'title': cfg['title'], 'phase': self.phase, 'detail': self.detail,
                'speed': self.speed, 'direction': 'adelante' if cfg['speed'] < 0 else 'atrás',
                'imu_steer': self.imu_steer, 'invert': self.invert, 'imu_ok': self.imu_ok,
                'heading': round(self.heading, 1), 'correction': round(self.correction, 1),
                'steer': cfg['steer'], 'hip': cfg['hip'], 'done': self.done, 'turns': self.turns,
                'effects': {str(c): None if e is None else round(e, 1) for c, e in self.effects.items()},
                'avoid': None if self.avoid is None else {**self.avoid, 'target': round(self.target, 1),
                                                          'dist': None if self.dist is None else round(self.dist, 1)},
                'routine_angle': self.routine_angle, 'routine_advance': self.routine_advance,
                'led': self.led_key(), 'led_style': self.led_style(),
                'avoid_lateral': self.avoid_lateral, 'avoid_angle': self.avoid_angle, 'avoid_side': self.avoid_side,
                'lateral': round(self.lateral, 1), 'cm_per_turn': None if self.cm_per_turn is None else round(self.cm_per_turn, 1),
                'targets': {str(c): round(wrap(v), 1) for c, v in self.targets.items()},   # ±180°
                'modes': [[key, MODES[key]['title']] for key in MODE_ORDER]}
