"""Copia literal de perro_in (commit 54c431b, 18/12/2026) para el simulador: no editar aquí, recopiar.

Pestaña ANDAR: marcha «rueda» arrastrando con las rodillas girando sin parar (18/12/2026).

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
}
MODE_ORDER = ('adelante', 'atras', 'cadera180', 'pasos_adelante', 'pasos_atras', 'esquivar')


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
    AVOID_DEG = 75.0
    PASS_TURNS = 4                # vueltas avanzando de lado para rodear el tubo (ajustable con +/-)
    AIM_TOL_DEG = 8.0
    TRANSLATION_PENALTY = 6.0     # al girar, castiga avanzar o retroceder (combina vueltas adelante/atrás)
    AVOID_MAX_TURNS = 80
    REVERSE_KNEES = (3,)          # 18/12: a PCA2 (rodilla dcha.) le cuesta ir hacia atrás: solo PCA3 da vueltas atrás
    SIDES = ('izquierda', 'derecha', 'auto')   # por dónde rodea; 'auto': mira ±30° y elige el más libre

    def __init__(self):
        self.mode = 'adelante'
        self.speed = abs(MODES['adelante']['speed'])
        self.imu_steer = True
        self.invert = False
        self.avoid_pass = self.PASS_TURNS
        self.avoid_angle = self.AVOID_DEG
        self.avoid_side = 'izquierda'      # pedido por el usuario el 18/12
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
        if cfg.get('kind') == 'pasos' and not walk:
            raise ValueError('Paso a paso no tiene pose: colócalo tú y pulsa W.')
        self.reset()
        self.walk_after_pose = walk
        if cfg.get('kind') == 'pasos':
            # El usuario deja el robot colocado: sin pose, se calibra el giróscopo y se empieza.
            self.started = self.phase_since = now
            self.queue = [(c, 1) for c in KNEES]     # aprender: una vuelta de cada rodilla
            self.phase, self.cal = 'CAL', []
            if cfg.get('avoid'):
                # Con el tubo a ~9 cm: las vueltas atrás compensan las de delante (sin avanzar casi nada).
                self.queue = [(c, d) for c in KNEES for d in ((1, -1) if c in self.REVERSE_KNEES else (1,))]
                self.avoid = {'state': 'APROXIMAR', 'side': 0, 'left': None, 'right': None, 'count': 0,
                              'initial': None, 'prefer': self.avoid_side,
                              'pass_turns': self.avoid_pass, 'angle': self.avoid_angle}
            self.detail = 'CAL: quieto, calibrando el giróscopo'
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
            if now - self.phase_since > self.POSE_TIMEOUT_S:
                worst = max(errors, key=lambda c: abs(errors[c]))
                raise ValueError(f'Andar: PCA{worst} no llega a la pose ({errors[worst]:+.0f}°).')
            return {c: max(-self.POSE_SPEED, min(self.POSE_SPEED, self.KP * 2 * e)) if abs(e) > 1 else 0.0
                    for c, e in errors.items()}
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
            return self.effects[channel]
        if self.reverse_effects[channel] is not None:
            return self.reverse_effects[channel]
        forward = self.effects[channel]
        return None if forward is None else -forward   # hasta medirla: la contraria

    def choose_knee(self, allow_reverse=False):
        """(canal, sentido) de la vuelta que deja el rumbo más cerca del objetivo (en contra de la
        desviación). Con el rumbo casi en el objetivo se alternan para avanzar sin sesgo. Al girar
        (allow_reverse) puede dar vueltas hacia atrás y evita avanzar o retroceder en neto."""
        error = self.heading - self.target
        if any(e is None for e in self.effects.values()) or not self.imu_ok:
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

    def avoid_decide(self):
        """Máquina de estados de esquivar; se llama quieto, entre vueltas. Devuelve allow_reverse."""
        a, d = self.avoid, self.dist
        aimed = abs(self.heading - self.target) <= self.AIM_TOL_DEG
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
        if state in ('RODEAR', 'FINAL') and d is not None and d < self.MIN_CM and not (
                state == 'FINAL' and d < self.STOP_CM):
            raise ValueError(f'Esquivar: algo a {d:.0f} cm avanzando ({state}); parado.')
        if state == 'RODEAR':
            if a['count'] >= a['pass_turns']:
                a['state'], self.target, self.net = 'VOLVER', 0.0, 0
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
            if self.queue:
                channel, direction = self.queue.pop(0)
            else:
                allow_reverse = False
                if self.avoid is not None:
                    allow_reverse = self.avoid_decide()
                    if allow_reverse is None:
                        self.done = True
                        self._enter(None, now, f'Esquivar: listo delante del escalón ({self.dist:.0f} cm), '
                                               f'por la {"izquierda" if self.avoid["side"] > 0 else "derecha" if self.avoid["side"] else "recta"}.')
                        return {}
                channel, direction = self.choose_knee(allow_reverse)
            self.turn = turn = {'channel': channel, 'direction': direction, 'start': angles[channel],
                                'target': angles[channel] + sign * direction * self.STEP_TURN_DEG,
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
                command = self.STEP_CMD if remaining > self.STEP_SLOW_DEG else max(
                    self.STEP_MIN_CMD, self.STEP_CMD * remaining / self.STEP_SLOW_DEG)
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
        self.turns += 1
        self.last_knee = channel
        self.turn = None
        self.detail = f'VUELTA {self.turns}: PCA{channel} giró el robot {change:+.1f}° | rumbo {self.heading:+.1f}°'
        return {}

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
                'avoid_pass': self.avoid_pass, 'avoid_angle': self.avoid_angle, 'avoid_side': self.avoid_side,
                'targets': {str(c): round(v, 1) for c, v in self.targets.items()},
                'modes': [[key, MODES[key]['title']] for key in MODE_ORDER]}
