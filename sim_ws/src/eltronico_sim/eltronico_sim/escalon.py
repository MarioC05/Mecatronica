"""ESCALON (botón 7): de pie y a menos de ~10 cm, se acerca con pasos cortos hasta tener el escalón
justo delante, se coloca (morro sobre el borde, retráctil recogida) y lanza la subida. Sin ROS.

Canales en grados como el resto de modos: 0 cadera der., 1 cadera izq., 2 rodilla der.,
3 rodilla izq., 4 retráctil (front_pitch; 0 extendida, 90 recogida)."""
import math
from collections import deque


FRONT = 4


def cp(hip, knee, front):
    return {0: hip, 1: hip, 2: knee, 3: knee, FRONT: front}


class Placer:
    """COLOCAR con el cabeceo de la IMU (+ = morro abajo): retráctil a recoger y pies adelante poco a
    poco hasta que deja de cargarla y el morro baja ~1 cm al borde del escalón. Con 0,18 N·m no se
    recoge con peso; con los pies demasiado adelante se sienta hacia atrás (Gazebo 19/12: 5° no basta,
    10° se sienta, 7-8° según cómo quedaron los pies). Si empieza a sentarse, retrocede y busca más abajo."""

    HIP_RATE = 2.0       # °/s buscando
    BACK_RATE = 10.0     # °/s si se sienta
    HIP_MAX = 14.0
    HIP_MIN = -3.0       # al retroceder: más atrás los pies empujan, el morro sube y se sienta más
    DOWN_DEG = 4.0       # morro abajo respecto al inicio: apoyado
    SIT_DEG = -5.0       # morro arriba: se está sentando
    HOLD_S = 0.5
    MAX_S = 40.0

    def __init__(self, angles, pitch, now):
        self.offset = {c: 360 * round(angles[c] / 360) for c in range(4)}
        self.hip = sum(angles[c] - self.offset[c] for c in (0, 1)) / 2
        self.front = angles[FRONT]
        self.floor = min(self.HIP_MIN, self.hip - 2)
        self.ceiling = self.HIP_MAX
        self.base = pitch or 0.0
        self.t0 = self.last = now
        self.down_since = None
        self.done = False

    def update(self, pitch, now):
        dt = min(0.1, now - self.last)
        self.last = now
        rel = (pitch or 0.0) - self.base
        if rel >= self.DOWN_DEG:
            self.down_since = self.down_since or now
            self.done = now - self.down_since >= self.HOLD_S
        else:
            self.down_since = None
            if rel <= self.SIT_DEG:
                self.ceiling = max(self.floor, min(self.ceiling, self.hip - 1.0))
                self.hip = max(self.floor, self.hip - self.BACK_RATE * dt)
            else:
                self.hip = min(self.ceiling, self.hip + self.HIP_RATE * dt)
        if not self.done and now - self.t0 > self.MAX_S:
            raise ValueError(f'ESCALON: {self.MAX_S:.0f} s sin apoyar el morro (cabeceo {rel:+.1f}°)')
        self.detail = f'COLOCAR: pies {self.hip:+.1f}° (tope {self.ceiling:.1f}), cabeceo {rel:+.1f}°'
        self.front = min(90, self.front + 30 * dt)
        self.done = self.done and self.front >= 90
        return cp(self.hip, 0, self.front)



def move(hip, knee, front, peak=30):
    # El perfil coseno de ClimbReplay alcanza π/2 veces la velocidad media.
    return dict(cp(hip, knee, front), v=peak * 2 / math.pi)


def stride(side, sweep):
    # Cada pata flexiona la rodilla durante el avance de su pie.
    other = 1 - side

    def point(a, b, knee_a=0, knee_b=0):
        return {side: a, other: b, side + 2: knee_a, other + 2: knee_b,
                FRONT: 0, 'v': 18}

    return [point(14, -2, -18), point(3, -4),
            point(-2, 14, 0, -18), point(-4, 3), move(-sweep, 0, 0, 10)]


RISE = [move(*pose) for pose in [
    (180,0,90),(240,-165,90),(186,-159,79),(160,-141,74),(120,-115,66),(85,-86,50),(57,-56,34),(40,-40,26),(28,-28,19.5),(15,-15,15.5),(0,0,0)]]


class StepApproach:
    """Se levanta, da pasos alternos y recoge la retráctil antes de avanzar sobre el borde.
    Sin secuencia de subida, mantiene el apoyo al terminar la aproximación.
    """

    WINDOW_S = 0.3
    MAX_CYCLES = 20
    # Tocando el escalón la lectura deja de bajar (Gazebo: mínimo ~27,4 cm con la retráctil en el
    # frente; después el morro trepa y sube a 29): sin mejorar STALL_CM en STALL_CYCLES pasos y por
    # debajo de ready_cm + NEAR_CM, se da por colocado.
    STALL_CYCLES = 3
    STALL_CM = 0.3
    NEAR_CM = 1.0

    def __init__(self, angles, now, ready_cm, climb, make_replay):
        self.margin = None
        self.placer = None
        self.ready_cm = ready_cm
        self.climb = climb
        self.make_replay = make_replay
        self.state = 'ANDAR'
        self.cycles = 0
        self.echoes = deque()
        self.median = None
        self.best = []               # lectura al final de cada paso
        self.settle_start = self.stable_since = None
        self.tilt_since = None
        self.last_goal, self.last_time = dict(angles), now
        if angles[FRONT] > 45:
            self.state = 'LEVANTAR'
        self.pushing = False
        self.replay = make_replay(RISE if self.state == 'LEVANTAR' else [move(0, 0, 0)], angles, now)
        self.detail = 'ANDAR: acercándose al escalón'

    def _median(self, now, range_cm):
        if range_cm is not None and math.isfinite(range_cm):
            self.echoes.append((now, range_cm))
        while self.echoes and self.echoes[0][0] < now - self.WINDOW_S:
            self.echoes.popleft()
        values = sorted(v for _, v in self.echoes)
        self.median = values[len(values) // 2] if values else None
        return self.median

    def update(self, angles, range_cm, pitch, now):
        if self.state == 'SUBIR':
            return self._advance(angles, range_cm, pitch, now)
        if pitch is None or not math.isfinite(pitch):
            raise ValueError('ESCALON: falta cabeceo válido')
        if self.state == 'LEVANTAR' and self.last_goal[FRONT] < 81 and angles[FRONT] > 88:
            raise ValueError('ESCALON: retráctil bloqueada al levantarse')
        if abs(pitch) > 15:
            if self.tilt_since is None:
                self.tilt_since = now
            if now - self.tilt_since >= 0.2:
                raise ValueError('ESCALON: inclinación excesiva')
        else:
            self.tilt_since = None
        goal = self._advance(angles, range_cm, pitch, now)
        limit = 30 * max(0, now - self.last_time)
        self.last_time = now
        for c, value in goal.items():
            previous = self.last_goal[c]
            self.last_goal[c] = max(previous - limit, min(previous + limit, value))
        return dict(self.last_goal)

    def _advance(self, angles, range_cm, pitch, now):
        if self.state in ('LEVANTAR', 'ANDAR'):
            if not self.replay.done:
                self.detail = (f'LEVANTAR · fase {self.replay.index + 1}/{len(self.replay.goals)}'
                               if self.state == 'LEVANTAR' else f'ANDAR · pareja {self.cycles}')
                return self.replay.update(angles, now)

            if self.settle_start is None:
                self.settle_start = now
                self.echoes.clear()
            if now - self.settle_start > 3:
                raise ValueError('ESCALON: sin postura estable o sin eco válido')
            self.detail = 'Comprobando postura y distancia'
            errors = [abs(angles[c] - self.replay.goals[-1][c]) for c in range(4)]
            if abs(pitch) > 10 or max(errors) > 3 or abs(angles[FRONT]) > (25 if self.pushing else 3):
                self.stable_since = None
                self.echoes.clear()
                return dict(self.replay.goals[-1])
            if self.stable_since is None:
                self.stable_since = now
            median = self._median(now, range_cm)
            if now - self.stable_since < 0.5 or median is None or median < self.ready_cm - 2:
                return dict(self.replay.goals[-1])
            self.settle_start = self.stable_since = None
            self.state = 'ANDAR'
            if self.pushing and median > self.ready_cm + 0.2:
                self.pushing = False
                self.replay = self.make_replay([move(0, 0, 0)], angles, now)
                return self.replay.update(angles, now)
            self.best.append(median)
            recent = self.best[-self.STALL_CYCLES - 1:]
            touching = (len(recent) > self.STALL_CYCLES and median is not None
                        and median <= self.ready_cm + self.NEAR_CM
                        and min(recent[1:]) > recent[0] - self.STALL_CM)
            if median is not None and (median <= self.ready_cm + (0.2 if self.pushing else 0) or touching):
                self.state = 'COLOCAR'
                self.placer = Placer(angles, pitch, now)
            elif self.cycles >= self.MAX_CYCLES:
                raise ValueError(f'ESCALON: {self.cycles} pasos sin llegar a {self.ready_cm:.1f} cm')
            else:
                self.pushing = True
                self.cycles += 1
                sweep = min(22, 3 + 2.75 * (median - self.ready_cm))
                if self.cycles < 3:
                    sweep = min(6, sweep)
                self.replay = self.make_replay(stride(self.cycles % 2, sweep), angles, now)
        if self.state == 'COLOCAR':
            goal = self.placer.update(pitch, now)
            self.detail = self.placer.detail
            if not self.placer.done:
                return {c: v + self.placer.offset.get(c, 0) for c, v in goal.items()}
            self.state = 'AVANZAR'
            self.replay = self.make_replay([move(-22, 0, 90, 6)], angles, now)
        if self.state == 'AVANZAR':
            self.detail = 'AVANZAR'
            if not self.replay.done:
                return self.replay.update(angles, now)
            if self.replay.error(angles) > 3 or abs(pitch) > 8:
                raise ValueError('ESCALON: postura final fuera de tolerancia')
            if self.margin is not None and self.margin < .015:
                raise ValueError('ESCALON: las bolas no superan el borde en 15 mm')
            goal = cp(-22, 0, 90)
            if self.climb is None:
                self.state = 'LISTO'
                self.detail = 'LISTO: fin de aproximación, subida desactivada'
                if self.margin is not None:
                    self.detail += f' · bolas a {1000 * self.margin:.0f} mm del borde'
                return {c: v + self.placer.offset.get(c, 0) for c, v in goal.items()}
            self.state = 'SUBIR'
            self.replay = self.make_replay([goal] + self.climb, angles, now)
        goal = self.replay.update(angles, now)
        if self.state == 'ANDAR':
            self.detail = f'ANDAR pareja {self.cycles}: {self.median:.1f} cm (para a {self.ready_cm:.1f} cm)'
            return goal
        step, total = self.replay.index + 1, len(self.replay.goals)
        if self.replay.done:
            self.state = 'HECHO'
            self.detail = 'ESCALON: subida terminada'
        else:
            self.detail = f'ESCALON subida: checkpoint {step}/{total}, falta {self.replay.error(angles):.0f}°'
        return goal


class OriginalStepApproach(StepApproach):
    """Se levanta, da pasos alternos y recoge la retráctil antes de avanzar sobre el borde.
    Sin secuencia de subida, mantiene el apoyo al terminar la aproximación.
    """

    WINDOW_S = 0.3
    MAX_CYCLES = 20
    # Tocando el escalón la lectura deja de bajar (Gazebo: mínimo ~27,4 cm con la retráctil en el
    # frente; después el morro trepa y sube a 29): sin mejorar STALL_CM en STALL_CYCLES pasos y por
    # debajo de ready_cm + NEAR_CM, se da por colocado.
    STALL_CYCLES = 3
    STALL_CM = 0.3
    NEAR_CM = 1.0

    def __init__(self, angles, now, ready_cm, climb, make_replay):
        self.margin = None
        self.placer = None
        self.ready_cm = ready_cm
        self.climb = climb
        self.make_replay = make_replay
        self.state = 'ANDAR'
        self.cycles = 0
        self.echoes = deque()
        self.median = None
        self.best = []               # lectura al final de cada paso
        self.settle_start = self.stable_since = None
        self.tilt_since = None
        self.last_goal, self.last_time = dict(angles), now
        self.pushing = False
        self.replay = make_replay(self.shuffle(), angles, now)
        self.detail = 'ANDAR: acercándose al escalón'

    def _median(self, now, range_cm):
        if range_cm is not None and math.isfinite(range_cm):
            self.echoes.append((now, range_cm))
        while self.echoes and self.echoes[0][0] < now - self.WINDOW_S:
            self.echoes.popleft()
        values = sorted(v for _, v in self.echoes)
        self.median = values[len(values) // 2] if values else None
        return self.median

    def update(self, angles, range_cm, pitch, now):
        return self._advance(angles, range_cm, pitch, now)

    @staticmethod
    def shuffle():
        return [dict(cp(-12, 0, 0), v=15), dict(cp(0, -20, 0), v=100),
                dict(cp(0, 0, 0), v=100)]

    def _advance(self, angles, range_cm, pitch, now):
        median = self._median(now, range_cm)
        if self.state == 'ANDAR' and self.replay.done:
            if median is not None:
                self.best.append(median)
            recent = self.best[-self.STALL_CYCLES - 1:]
            touching = (len(recent) > self.STALL_CYCLES and median is not None
                        and median <= self.ready_cm + self.NEAR_CM
                        and min(recent[1:]) > recent[0] - self.STALL_CM)
            if median is not None and (median <= self.ready_cm or touching):
                self.state = 'COLOCAR'
                self.placer = Placer(angles, pitch, now)
            elif self.cycles >= self.MAX_CYCLES:
                raise ValueError('ESCALON: máximo de pasos alcanzado')
            else:
                self.cycles += 1
                self.replay = self.make_replay(self.shuffle(), angles, now)
        if self.state == 'COLOCAR':
            goal = self.placer.update(pitch, now)
            self.detail = self.placer.detail
            if not self.placer.done:
                return {c: v + self.placer.offset.get(c, 0) for c, v in goal.items()}
            self.state = 'SUBIR'
            self.replay = self.make_replay([goal] + self.climb, angles, now)
        goal = self.replay.update(angles, now)
        self.detail = f'ESCALON {self.state} · paso {self.cycles}'
        if self.state == 'SUBIR' and self.replay.done:
            self.state = 'HECHO'
        return goal
