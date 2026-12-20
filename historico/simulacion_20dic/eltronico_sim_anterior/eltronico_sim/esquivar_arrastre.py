"""Esquivar obstáculos con el ultrasonido, sin ROS (girar si < near, seguir si > clear).
Marchas: 'stride' (de pie sobre la retráctil, arcos cortos: la recomendada), y las de arrastre
'wheel' (caderas fijas, rodillas dando vueltas) y 'steps' (oscilante, de pruebas PyBullet)."""
import json
import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path

DATA_DIR = Path(__file__).resolve().parent / 'data'

JOINTS = ('hip_left', 'knee_left', 'hip_right', 'knee_right', 'front_pitch')


@dataclass
class DragParams:
    gait: str = 'wheel'              # 'stride' (de pie), 'wheel' (vuelta entera) o 'steps' (oscilante)
    stride_hip_deg: float = 12.0     # stride: amplitud de cadera (± alrededor del centro)
    stride_center_deg: float = -10.0  # stride: centro de la cadera
    stride_knee_deg: float = 15.0    # stride: flexión de rodilla al levantar el pie
    stride_stance: float = 0.62      # stride: fracción del ciclo empujando
    stride_knee_in_stance: bool = False  # stride: dobla la rodilla al empujar (carga ese pie)
    stride_period_s: float = 3.0
    stride_steer: float = 0.35       # stride: diferencia máxima de zancada entre lados al corregir
    stride_paired: bool = False      # stride: las dos patas a la vez (remo) en vez de alternas
    stride_knee_center_deg: float = 0.0  # stride: centro de la rodilla (tibia hacia el suelo con cadera ~120°)
    stride_knee_amp_deg: float = 0.0     # stride: barrido de la tibia, a la vez que la cadera (± alrededor del centro)
    max_joint_speed_deg: float = 30.0  # stride: velocidad máxima de cada articulación
    hip_deg: float = 120.0           # wheel: caderas fijas
    knee_speed: float = -2.0         # wheel: rad/s de rodilla al avanzar (convenio URDF)
    knee_offset_deg: float = 180.0   # wheel: desfase entre rodillas
    turn_knee_speed: float = 2.0     # wheel: rad/s, rodillas opuestas para girar sobre sí mismo
    steer: str = 'hips'              # wheel: corrige el rumbo con 'hips' (120±δ) o 'phase' (fase de rodillas)
    wheel_one_motor: bool = False    # wheel: sólo gira una rodilla cada vez (menos corriente); caderas fijas
    wheel_step_deg: float = 90.0     # wheel_one_motor: paso nominal de cada rodilla en su turno
    step_cal_cycles: int = 2         # wheel_one_motor: ciclos (izq.+der.) para medir el giro que da cada pierna
    step_kp: float = 0.6             # PID de rumbo por ciclo: grados de giro pedidos por grado de error
    step_ki: float = 0.05
    step_kd: float = 0.2
    step_max_diff_deg: float = 45.0  # diferencia máxima de paso entre rodillas (± sobre el nominal)
    step_min_gain: float = 0.01      # por debajo, las piernas giran casi igual: sin corrección por pasos
    step_max_phase_deg: float = 0.0  # desfase máx. entre rodillas por pasos desiguales (0 = sin límite: corregir
                                     # una deriva constante exige que una rodilla gire más que la otra)
    wheel_slow_factor: float = 1.0   # wheel: velocidad relativa en el tramo de bajada (1 = sin frenar)
    wheel_slow_from_deg: float = 0.0  # wheel: tramo lento, ángulo de la tibia (cadera+rodilla, 0 = abajo)
    wheel_slow_to_deg: float = -75.0  # wheel: ...hasta aquí (la tibia gira de from a to al avanzar)
    step_center_deg: float = -60.0   # steps: centro de la cadera
    step_amp_deg: float = 40.0       # steps: amplitud de la cadera
    step_knee_deg: float = 0.0       # steps: flexión de rodilla en el vuelo
    step_period_s: float = 3.0
    step_reverse: bool = False
    step_paired: bool = False        # steps: patas a la vez (True) o alternas
    turn_sign: float = 1.0           # +1: el giro "positivo" de las rodillas aumenta el yaw
    steer_sign: float = 1.0          # +1: δ positivo aumenta el yaw
    front_deg: float = 90.0          # retráctil recogida
    pose_speed_deg: float = 20.0     # rampa para llevar a la pose inicial
    settle_s: float = 3.0            # espera quieto antes de calibrar (que deje de asentarse)
    calibrate_s: float = 5.0         # giróscopo quieto para quitar el sesgo
    near_m: float = 0.20
    clear_m: float = 0.40
    self_echo_m: float = 0.15        # más cerca que esto es la propia pierna delante del sensor: se ignora
    echo_window_s: float = 1.6       # mediana del ultrasonido: ignora ecos sueltos de suelo/patas al balancearse
    clear_margin_deg: float = 20.0   # giro extra tras dejar de ver el obstáculo
    shift_deg: float = 70.0          # giro mínimo para desplazarse hacia el lado
    shift_s: float = 10.0            # avance de cada desplazamiento (en Gazebo ~0,011 m/s: ~11 cm)
    extra_shifts: int = 1            # desplazamientos de más tras dejar de verlo (ancho del cuerpo)
    wide_turn_deg: float = 90.0      # si a este giro sigue viendo, el obstáculo es ancho
    heading_tol_deg: float = 3.0
    stuck_s: float = 6.0             # girando sin que el giróscopo note giro: varado
    stuck_deg: float = 3.0
    unstick_s: float = 4.0           # avance recto para salir de la postura varada
    unstick_tries: int = 3           # intentos seguidos antes de parar
    stall_deg: float = 15.0          # articulación por detrás de la orden: motor frenado
    stall_s: float = 1.0             # ...durante este tiempo sin avanzar -> BLOCKED (deja de empujar)
    stall_wait: bool = True          # con retraso: congela la orden hasta que el motor la alcance
    stall_progress_deg: float = 1.0  # avance mínimo de la medida para no contar como bloqueado
    kp: float = 2.0
    ki: float = 0.4
    steer_limit_deg: float = 15.0
    phase_rate: float = 0.5          # rad/s máximos para recuperar el desfase tras un giro
    avoid: bool = True               # False: sólo avanza con rumbo fijo (para medir la marcha)
    cycle_file: str = 'walk_advance.json'  # cycle: ciclo de LIFECYCLE (data/), p. ej. el ADVANCE del modo 7
    cycle_period_s: float = 10.0     # cycle: 5 s del JSON × TIME_SCALE 2 de la Pi
    cycle_steer: float = 0.35        # cycle: diferencia máxima de recorrido de cadera entre lados
    cycle_one_motor: bool = True     # cycle: como la Pi, sólo se mueve el motor con más error
    cycle_tolerance_deg: float = 1.0  # cycle: error por debajo del cual un motor no se mueve
    cycle_joint_speed_deg: float = 60.0  # cycle: velocidad de la articulación que se mueve


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def stride_gait(phase, center, amp, knee, stance, knee_in_stance=False):
    """Paso de pie (forma de WALK): apoyo de center+amp a center-amp, vuelta de center-amp a center+amp.
    Coseno en los dos tramos: sin saltos de velocidad. La rodilla se dobla en la vuelta o, con
    knee_in_stance, mientras empuja: inclina el cuerpo hacia ese pie y lo carga, y el otro resbala."""
    phase %= 1.0
    if phase < stance:
        u = phase / stance
        return center + amp * math.cos(math.pi * u), (knee * math.sin(math.pi * u) if knee_in_stance else 0.0)
    u = (phase - stance) / (1 - stance)
    return center - amp * math.cos(math.pi * u), (0.0 if knee_in_stance else knee * math.sin(math.pi * u))


def load_cycle(name):
    """Fotogramas (grados: cadera izq., rodilla izq., cadera der., rodilla der.) de data/<name>."""
    frames = json.loads((DATA_DIR / name).read_text(encoding='utf-8'))['frames_deg']
    return [[float(v) for v in f] for f in frames]


def cycle_pose(frames, phase):
    """Interpolación lineal entre fotogramas, como WalkCycle.cycle_targets."""
    x = (phase % 1.0) * len(frames)
    i = int(x) % len(frames)
    a, b, f = frames[i], frames[(i + 1) % len(frames)], x - int(x)
    return [va + f * (vb - va) for va, vb in zip(a, b)]


def step_gait(phase, center, amp, knee, stance=0.7, reverse=False):
    """Marcha por pasos de sim_arrastre/barrido.py: apoyo de center+amp a center-amp, vuelo con rodilla."""
    if reverse:
        amp = -amp
    phase %= 1.0
    if phase < stance:
        return center + amp * math.cos(math.pi * phase / stance), 0.0
    s = (phase - stance) / (1 - stance)
    return center - amp * math.cos(math.pi * s), knee * math.sin(math.pi * s)


class DragAvoider:
    """step(t, range_m, gyro_deg) -> 5 consignas (rad) en el orden JOINTS.
    gyro_deg: ángulo de giro vertical integrado del giróscopo, sin corregir el sesgo."""

    def __init__(self, params=None, start=None):
        self.p = params or DragParams()
        start = start or [0.0] * 5
        self.q = [float(v) for v in start]
        self.state = 'POSE'
        self.heading = 0.0           # rumbo estimado (grados), 0 = rumbo de partida
        self.course = 0.0
        self.target = 0.0
        self.side = 1.0              # +1 gira a +yaw (izquierda), -1 a la derecha
        self.tried_other_side = False
        self.integral = 0.0
        self.timer = 0.0
        self.turn_start = 0.0
        self.clear_heading = None
        self.extra_left = 0          # desplazamientos de margen pendientes
        self.last_t = None
        self.cal = None              # (t0, gyro0) al empezar a calibrar
        self.bias = 0.0
        self.gyro_ref = (0.0, 0.0)   # (t, gyro) de referencia del rumbo 0
        self.step_phase = 0.0
        self.half = 0.0              # desfase de dirección aplicado a cada rodilla (rad)
        self.mover = 1               # wheel_one_motor: rodilla que gira ahora (1 izq., 3 der.)
        self.step_l = self.step_r = self.seg_len = self.p.wheel_step_deg
        self.seg_left = math.radians(self.p.wheel_step_deg)
        self.seg_heading = 0.0
        self.seg_log = []            # (rodilla, grados de rodilla, giro del cuerpo) por tramo
        self.leg_gain = None         # giro del cuerpo por grado de rodilla (izq., der.)
        self.cycles = 0
        self.cal_done = False
        self.drive_goal = 0.0
        self.pid_i = self.pid_prev = 0.0
        self.events = []
        self.watch = None            # (t, rumbo) al empezar a vigilar un giro
        self.resume = None           # estado al que volver tras desvararse
        self.unstick_count = 0
        self.stall_since = None      # desde cuándo una articulación no sigue la orden
        self.stall_ref = None        # medida al empezar a esperar (para ver si avanza)
        self.echoes = deque()        # (t, distancia; inf sin eco)
        self.frames = load_cycle(self.p.cycle_file) if self.p.gait == 'cycle' else None
        if self.frames:
            # Centro de cada cadera: la corrección de rumbo escala el recorrido alrededor de él.
            self.hip_mid = [sum(f[i] for f in self.frames) / len(self.frames) for i in (0, 2)]

    # ---- utilidades ----
    def _set(self, state):
        if state != self.state:
            self.events.append((state, round(self.heading, 1)))
        self.state, self.timer = state, 0.0
        self.watch = None

    def _ramp(self, i, goal, max_step):
        err = goal - self.q[i]
        self.q[i] += max(-max_step, min(max_step, err))
        return abs(err) <= max_step

    def _knee_phase_error(self):
        want = math.radians(self.p.knee_offset_deg) - 2 * self.half
        return math.remainder(self.q[3] - self.q[1] - want, 2 * math.pi)

    def _steer(self, dt, heading_goal):
        p = self.p
        err = wrap_deg(heading_goal - self.heading)
        if p.ki > 0:
            lim = p.steer_limit_deg / p.ki
            self.integral = max(-lim, min(lim, self.integral + err * dt))
        u = p.kp * err + p.ki * self.integral
        return p.steer_sign * max(-p.steer_limit_deg, min(p.steer_limit_deg, u))

    def _drive(self, dt, heading_goal):
        """Avanza con la marcha elegida corrigiendo el rumbo (PI)."""
        p = self.p
        delta = self._steer(dt, heading_goal) if p.avoid or p.kp or p.ki else 0.0
        if p.gait == 'stride':
            # δ > 0 pide girar a +yaw (izquierda): zancada derecha más larga que la izquierda.
            k = p.stride_steer * delta / p.steer_limit_deg if p.steer_limit_deg else 0.0
            self._stride(dt, 1 - k, 1 + k)
            return
        if p.gait == 'cycle':
            # δ > 0 pide girar a +yaw: recorrido de cadera derecho más largo que el izquierdo.
            k = p.cycle_steer * delta / p.steer_limit_deg if p.steer_limit_deg else 0.0
            self._cycle(dt, 1 - k, 1 + k, 1.0, 1.0)
            return
        if p.gait == 'steps':
            self.step_phase += dt / p.step_period_s
            right = self.step_phase + (0.0 if p.step_paired else 0.5)
            # δ cambia la amplitud de cada lado: zancada más larga de un lado que del otro.
            hl, kl = step_gait(self.step_phase, p.step_center_deg, p.step_amp_deg + delta, p.step_knee_deg,
                               reverse=p.step_reverse)
            hr, kr = step_gait(right, p.step_center_deg, p.step_amp_deg - delta, p.step_knee_deg,
                               reverse=p.step_reverse)
            self.q[0:4] = [math.radians(hl), math.radians(kl), math.radians(hr), math.radians(kr)]
            return
        if p.wheel_one_motor:
            self.drive_goal = heading_goal
            self._wheel_one(dt)
            return
        half = 0.0
        if p.steer == 'hips':
            self.q[0] = math.radians(p.hip_deg + delta)
            self.q[2] = math.radians(p.hip_deg - delta)
        else:
            # Dirección por fase: rodilla izq. adelantada δ/2 y der. retrasada δ/2.
            self.q[0] = self.q[2] = math.radians(p.hip_deg)
            half = math.radians(delta) / 2
        speed = p.knee_speed * self._wheel_speed_factor()
        self.q[1] += speed * dt + (half - self.half)
        self.q[3] += speed * dt - (half - self.half)
        self.half = half
        fix = max(-p.phase_rate * dt, min(p.phase_rate * dt, -self._knee_phase_error()))
        self.q[3] += fix

    def _wheel_one(self, dt):
        """Una rodilla cada vez: la izquierda da step_l y después la derecha step_r; caderas fijas.
        Al acabar cada tramo se apunta cuánto ha girado el cuerpo (calibración y PID por ciclo)."""
        p = self.p
        self.q[0] = self.q[2] = math.radians(p.hip_deg)
        i = self.mover
        speed = p.knee_speed * self._wheel_speed_factor(i)
        self.q[i] += speed * dt
        self.seg_left -= abs(speed * dt)
        if self.seg_left > 0.0:
            return
        turned = wrap_deg(self.heading - self.seg_heading)
        self.seg_heading = self.heading
        self.seg_log.append((i, self.seg_len, turned))
        if i == 1:
            self.mover, self.seg_len = 3, self.step_r
        else:
            self.mover = 1
            self._plan_cycle()
            self.seg_len = self.step_l
        self.seg_left = math.radians(self.seg_len)

    def _plan_cycle(self):
        """Pasos del ciclo siguiente: en calibración iguales; andando, el PID reparte el paso."""
        p = self.p
        nominal = p.wheel_step_deg
        self.cycles += 1
        if self.state == 'STEP_CAL':
            self.step_l = self.step_r = nominal
            if self.cycles >= p.step_cal_cycles:
                # Giro del cuerpo por grado de rodilla, medio de cada pierna.
                left = [d / max(n, 1e-6) for k, n, d in self.seg_log if k == 1]
                right = [d / max(n, 1e-6) for k, n, d in self.seg_log if k == 3]
                self.leg_gain = (sum(left) / len(left), sum(right) / len(right))
                self.pid_i = self.pid_prev = 0.0
                self.cal_done = True
            return
        err = wrap_deg(self.drive_goal - self.heading)
        self.pid_i = max(-90.0, min(90.0, self.pid_i + err))
        want = p.step_kp * err + p.step_ki * self.pid_i + p.step_kd * (err - self.pid_prev)
        self.pid_prev = err
        d = 0.0
        if self.leg_gain is not None:
            g_left, g_right = self.leg_gain
            diff = g_left - g_right
            if abs(diff) >= p.step_min_gain:
                # (S+d)·gL + (S−d)·gR = giro pedido: compensa también la deriva propia de la marcha.
                d = (want - nominal * (g_left + g_right)) / diff
        d = max(-p.step_max_diff_deg, min(p.step_max_diff_deg, d))
        # Cada ciclo el desfase (der. − izq.) cambia 2·d·signo: no dejarlo pasar de step_max_phase_deg.
        if p.step_max_phase_deg > 0:
            phase = math.degrees(self._knee_phase_error())
            sign = 1.0 if p.knee_speed < 0 else -1.0
            lo, hi = (-p.step_max_phase_deg - phase) / 2, (p.step_max_phase_deg - phase) / 2
            d = sign * max(lo, min(hi, sign * d))
        self.step_l, self.step_r = nominal + d, nominal - d

    def _wheel_speed_factor(self, knee=1):
        """Frena la rodilla mientras su tibia está en el tramo de bajada del cuerpo."""
        p = self.p
        if p.wheel_slow_factor >= 1.0:
            return 1.0
        shin = math.degrees(math.remainder(self.q[knee - 1] + self.q[knee], 2 * math.pi))
        lo, hi = sorted((p.wheel_slow_from_deg, p.wheel_slow_to_deg))
        return p.wheel_slow_factor if lo <= shin <= hi else 1.0

    def _turn(self, dt, direction):
        """Giro sobre sí mismo."""
        p = self.p
        s = p.turn_sign * direction
        if p.gait == 'stride':
            # Sobre sí mismo: una pierna da el paso hacia delante y la otra hacia atrás.
            self._stride(dt, -s, s)
            return
        if p.gait == 'cycle':
            # Sobre sí mismo: una pierna recorre el ciclo al revés (empuja hacia delante).
            self._cycle(dt, 1.0, 1.0, -s, s)
            return
        if p.gait == 'steps':
            # Giro de giros.py ('atras_parejas' con amplitudes opuestas).
            self.step_phase += dt / p.step_period_s
            hl, kl = step_gait(self.step_phase, -20.0, 40.0 * s, 40.0, reverse=True)
            hr, kr = step_gait(self.step_phase, -20.0, -40.0 * s, 40.0, reverse=True)
            self.q[0:4] = [math.radians(hl), math.radians(kl), math.radians(hr), math.radians(kr)]
            return
        w = p.turn_knee_speed * s
        self.q[0] = self.q[2] = math.radians(p.hip_deg)
        if p.wheel_one_motor:
            # Una rodilla cada vez, en sentidos opuestos, tramos de wheel_step_deg.
            i = self.mover
            self.q[i] += (-w if i == 1 else w) * dt
            self.seg_left -= abs(w * dt)
            if self.seg_left <= 0.0:
                self.mover, self.seg_left = (3 if i == 1 else 1), math.radians(p.wheel_step_deg)
            return
        self.q[1] -= w * dt
        self.q[3] += w * dt

    def _stride(self, dt, scale_left, scale_right):
        """Patas alternas con arcos cortos; las consignas se acercan a velocidad limitada.
        scale escala el arco de cadera y el barrido de rodilla de cada lado (<0 lo invierte, para girar)."""
        p = self.p
        amp_left, amp_right = p.stride_hip_deg * scale_left, p.stride_hip_deg * scale_right
        self.step_phase += dt / p.stride_period_s
        right_phase = self.step_phase + (0.0 if p.stride_paired else 0.5)
        hl, kl = stride_gait(self.step_phase, p.stride_center_deg, amp_left, p.stride_knee_deg, p.stride_stance,
                                 p.stride_knee_in_stance)
        hr, kr = stride_gait(right_phase, p.stride_center_deg, amp_right,
                             p.stride_knee_deg,
                             p.stride_stance, p.stride_knee_in_stance)
        kl += self._knee_sweep(self.step_phase, scale_left)
        kr += self._knee_sweep(right_phase, scale_right)
        self._track([hl, kl, hr, kr], dt)

    def _knee_sweep(self, phase, scale):
        """Barrido de la tibia con la misma forma que la cadera; scale<0 lo invierte (giros)."""
        p = self.p
        k, _ = stride_gait(phase, p.stride_knee_center_deg, p.stride_knee_amp_deg * scale, 0.0, p.stride_stance)
        return k

    def _cycle(self, dt, scale_left, scale_right, dir_left, dir_right):
        """Recorre el ciclo; cada pierna en su sentido (dir ±1) y con su escala de cadera."""
        p = self.p
        self.step_phase += dt / p.cycle_period_s
        hl, kl, _, _ = cycle_pose(self.frames, dir_left * self.step_phase)
        _, _, hr, kr = cycle_pose(self.frames, dir_right * self.step_phase)
        goal = [self.hip_mid[0] + scale_left * (hl - self.hip_mid[0]), kl,
                self.hip_mid[1] + scale_right * (hr - self.hip_mid[1]), kr]
        if not p.cycle_one_motor:
            self._track(goal, dt)
            return
        # Como la Pi (WalkCycle.next_move): sólo el motor con más error, los demás quietos.
        errors = [math.radians(g) - self.q[i] for i, g in enumerate(goal)]
        i = max(range(4), key=lambda j: abs(errors[j]))
        if abs(errors[i]) > math.radians(p.cycle_tolerance_deg):
            self._ramp(i, math.radians(goal[i]), math.radians(p.cycle_joint_speed_deg) * dt)

    def _track(self, goal_deg, dt):
        step = math.radians(self.p.max_joint_speed_deg) * dt
        for i, g in enumerate(goal_deg):
            self._ramp(i, math.radians(g), step)

    def _stalled(self, t, measured):
        """'ok', 'wait' (pata más de stall_deg por detrás de la orden) o 'blocked' (además, sin
        avanzar stall_progress_deg durante stall_s; con stall_wait=False basta el retraso)."""
        if measured is None or self.state in ('POSE', 'SETTLE', 'CALIBRATE', 'STOPPED', 'BLOCKED'):
            self.stall_since = None
            return 'ok'
        lag = max(abs(math.remainder(self.q[i] - measured[i], 2 * math.pi)) for i in range(4))
        if lag < math.radians(self.p.stall_deg):
            self.stall_since = None
            return 'ok'
        moved = self.stall_since is not None and self.p.stall_wait and max(
            abs(measured[i] - self.stall_ref[i]) for i in range(4)) >= math.radians(self.p.stall_progress_deg)
        if self.stall_since is None or moved:
            self.stall_since, self.stall_ref = t, [float(v) for v in measured[:4]]
        if t - self.stall_since >= self.p.stall_s:
            return 'blocked'
        return 'wait' if self.p.stall_wait else 'ok'

    def _stuck(self, t):
        """True si lleva stuck_s girando sin que el rumbo cambie stuck_deg."""
        if self.state not in ('TURN_AWAY', 'TURN_OTHER_SIDE', 'FACE', 'TURN_SIDE', 'WIDE_OBSTACLE'):
            return False
        if self.watch is None or abs(wrap_deg(self.heading - self.watch[1])) >= self.p.stuck_deg:
            if self.watch is not None:
                self.unstick_count = 0
            self.watch = (t, self.heading)
            return False
        return t - self.watch[0] >= self.p.stuck_s

    def _filter_range(self, t, range_m):
        """Mediana de la ventana: un obstáculo real se mantiene, el eco de un balanceo no."""
        valid = range_m is not None and math.isfinite(range_m) and range_m >= self.p.self_echo_m
        value = range_m if valid else math.inf
        self.echoes.append((t, value))
        while self.echoes and self.echoes[0][0] < t - self.p.echo_window_s:
            self.echoes.popleft()
        values = sorted(v for _, v in self.echoes)
        return values[len(values) // 2]

    def _again(self):
        """Vuelve a girar para esquivar, siempre por el mismo lado."""
        self.turn_start, self.clear_heading = self.heading, None
        self.tried_other_side = True
        self.integral = 0.0
        self._set('TURN_AWAY')

    def _turn_to(self, dt, goal):
        err = wrap_deg(goal - self.heading)
        if abs(err) <= self.p.heading_tol_deg:
            return True
        self._turn(dt, 1.0 if err > 0 else -1.0)
        return False

    def _pose_goal(self):
        p = self.p
        if p.gait == 'stride':
            hl, kl = stride_gait(0.0, p.stride_center_deg, p.stride_hip_deg, p.stride_knee_deg, p.stride_stance,
                                 p.stride_knee_in_stance)
            kl += self._knee_sweep(0.0, 1.0)
            hr, kr = stride_gait(0.0 if p.stride_paired else 0.5, p.stride_center_deg, p.stride_hip_deg,
                                 p.stride_knee_deg, p.stride_stance,
                                 p.stride_knee_in_stance)
            kr += self._knee_sweep(0.0 if p.stride_paired else 0.5, 1.0)
            return [math.radians(hl), math.radians(kl), math.radians(hr), math.radians(kr)]
        if p.gait == 'cycle':
            return [math.radians(v) for v in cycle_pose(self.frames, 0.0)]
        if p.gait == 'steps':
            h, k = step_gait(0.0, p.step_center_deg, p.step_amp_deg, p.step_knee_deg, reverse=p.step_reverse)
            hr, kr = step_gait(0.0 if p.step_paired else 0.5, p.step_center_deg, p.step_amp_deg,
                               p.step_knee_deg, reverse=p.step_reverse)
            return [math.radians(h), math.radians(k), math.radians(hr), math.radians(kr)]
        # La rodilla izquierda se queda donde está; la derecha, con el desfase pedido.
        return [math.radians(p.hip_deg), self.q[1], math.radians(p.hip_deg),
                self.q[1] + math.radians(p.knee_offset_deg)]

    # ---- ciclo ----
    def step(self, t, range_m, gyro_deg, measured=None):
        """measured: 4 ángulos medidos de las patas (rad) para detectar un motor frenado."""
        p = self.p
        dt = 0.0 if self.last_t is None else min(max(t - self.last_t, 0.0), 0.25)
        self.last_t = t
        self.timer += dt
        if self.state not in ('POSE', 'SETTLE', 'CALIBRATE'):
            t_ref, g_ref = self.gyro_ref
            self.heading = gyro_deg - g_ref - self.bias * (t - t_ref)
        range_m = self._filter_range(t, range_m)
        near = range_m < p.near_m
        clear = range_m > p.clear_m

        stall = self._stalled(t, measured)
        if stall == 'blocked':
            # Motor frenado: la orden pasa a ser la posición medida, para que deje de empujar.
            self.q[0:4] = [float(v) for v in measured[:4]]
            self._set('BLOCKED')
            return list(self.q)
        if stall == 'wait':
            # Motor cargado: la orden no avanza hasta que la articulación la alcance.
            self.timer -= dt
            return list(self.q)
        if p.gait != 'stride' and self._stuck(t):
            self.resume = self.state
            self.unstick_count += 1
            self._set('UNSTICK' if self.unstick_count <= p.unstick_tries else 'STOPPED')
            return list(self.q)

        if self.state == 'POSE':
            step = math.radians(p.pose_speed_deg) * dt
            goal = self._pose_goal()
            done = self._ramp(4, math.radians(p.front_deg), step)
            for i in range(4):
                # Rodillas continuas: el equivalente más cercano de la consigna.
                g = goal[i] if i in (0, 2) else self.q[i] + math.remainder(goal[i] - self.q[i], 2 * math.pi)
                done &= self._ramp(i, g, step)
            if done and dt > 0:
                self._set('SETTLE')
        elif self.state == 'SETTLE':
            if self.timer >= p.settle_s:
                self.cal = (t, gyro_deg)
                self._set('CALIBRATE')
        elif self.state == 'CALIBRATE':
            if self.timer >= p.calibrate_s:
                t0, g0 = self.cal
                self.bias = (gyro_deg - g0) / max(t - t0, 1e-6)
                self.gyro_ref = (t, gyro_deg)
                self.heading = 0.0
                if p.gait == 'wheel' and p.wheel_one_motor and p.step_cal_cycles > 0:
                    # Rumbo 0 = orientación al empezar; mide el giro de cada pierna antes del PID.
                    self.seg_heading, self.cycles, self.seg_log = 0.0, 0, []
                    self._set('STEP_CAL')
                else:
                    self._set('FORWARD')
        elif self.state == 'STEP_CAL':
            self.drive_goal = self.course
            self._wheel_one(dt)
            if self.cal_done:
                self._set('FORWARD')
        elif self.state == 'FORWARD':
            if near and p.avoid:
                self.side, self.tried_other_side = 1.0, False
                self.extra_left = p.extra_shifts
                self.turn_start, self.clear_heading = self.heading, None
                self.integral = 0.0
                self._set('TURN_AWAY')
            else:
                self._drive(dt, self.course)
        elif self.state == 'TURN_AWAY':
            turned = abs(wrap_deg(self.heading - self.turn_start))
            if clear and self.clear_heading is None:
                self.clear_heading = self.heading
            elif not clear:
                self.clear_heading = None
            if (self.clear_heading is not None
                    and abs(wrap_deg(self.heading - self.clear_heading)) >= p.clear_margin_deg
                    and abs(wrap_deg(self.heading - self.course)) >= min(p.shift_deg, p.wide_turn_deg)):
                self.target = self.heading
                self.integral = 0.0
                self._set('SHIFT')
            elif turned >= p.wide_turn_deg and self.clear_heading is None:
                if not self.tried_other_side:
                    self.side, self.tried_other_side = -self.side, True
                    self._set('TURN_OTHER_SIDE')
                else:
                    self.target = self.turn_start
                    self._set('WIDE_OBSTACLE')
            else:
                self._turn(dt, self.side)
        elif self.state == 'TURN_OTHER_SIDE':
            if self._turn_to(dt, self.turn_start):
                self.clear_heading = None
                self._set('TURN_AWAY')
        elif self.state == 'SHIFT':
            # Avanza en diagonal un rato y vuelve a mirar al frente.
            if near:
                self._again()
            elif self.timer >= p.shift_s:
                self._set('FACE')
            else:
                self._drive(dt, self.target)
        elif self.state == 'FACE':
            if self._turn_to(dt, self.course):
                self.integral = 0.0
                self._set('LOOK')
        elif self.state == 'LOOK':
            # Recto otra vez: si aún lo ve, otro desplazamiento; si no, margen y seguir recto.
            if self.timer < 0.5:
                pass
            elif not clear:
                self.extra_left = p.extra_shifts
                self._again()
            elif self.extra_left > 0:
                self.extra_left -= 1
                self.target = self.course + self.side * max(p.shift_deg, abs(wrap_deg(self.target - self.course)))
                self._set('TURN_SIDE')
            else:
                self._set('FORWARD')
        elif self.state == 'TURN_SIDE':
            if self._turn_to(dt, self.target):
                self.integral = 0.0
                self._set('SHIFT')
        elif self.state == 'UNSTICK':
            # Apoyado en el chasis con las rodillas al aire: avanza recto un poco y reintenta el giro.
            if self.timer >= p.unstick_s:
                self._set(self.resume)
            else:
                self._drive(dt, self.heading)
        elif self.state == 'WIDE_OBSTACLE':
            # Pared o escalón: se encara y se para; la subida no está en este modo.
            if self._turn_to(dt, self.target):
                self._set('STOPPED')
        return list(self.q)
