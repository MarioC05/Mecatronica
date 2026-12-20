"""Movimientos del controlador lifecycle (ControlCore) para probar en el soporte.

Los ciclos de marcha se exportan del C++ con tools/export_walk. El plegado repite
los waypoints de ControlCore::create_lift_waypoints. En el banco no hay contactos
ni odometría: las comprobaciones de apoyo de CLIMB se sustituyen por la secuencia
de fases. Por decisión del usuario (12/12/2026) estas pruebas NO aplican los límites
angulares del YAML: solo se usa su mapa de servos. Los errores se envuelven a ±180°
para girar siempre por el camino corto. La velocidad se regula desde la TUI.
"""
import json
import math
from pathlib import Path

import yaml


JOINTS = ('hip_left', 'knee_left', 'hip_right', 'knee_right')

# Modo -> (título, fases). Cada fase: (nombre lifecycle, tipo, argumento, ciclos).
MODES = {
    'walk': ('WALK', [('WALK', 'cycle', 'walk_cycle.json', None)]),
    'paired': ('WALK emparejada', [('ADVANCE', 'cycle', 'walk_paired.json', None)]),
    'retract': ('Retraer apoyo', [('RETRACT_FRONT', 'front', 'retracted', None)]),
    'extend': ('Extender apoyo', [('EXTEND_FRONT', 'front', 'extended', None)]),
    'lift': ('Plegar patas', [('LIFT_LEGS', 'lift', None, None)]),
    # Plegado limpio (13/12/2026), hecho con los registros del robot: misma postura final que
    # 'lift' pero en pasos de 5°, tolerancia 2,5° para no oscilar, mando máx. 0,40 y parada
    # inmediata si un motor gira al revés de la orden (cable de señal o servo sin control).
    # Como ControlCore (FRONT_PITCH = π/2 en todos los waypoints): la retráctil se recoge antes
    # de plegar. Con ella extendida, las tibias plegadas suben 32 mm sobre el chasis y el robot
    # medía 278 mm de alto en el gemelo (fuera del cubo de 250 mm).
    'lift_clean': ('Plegar patas limpio', [('RETRACT_FRONT', 'front', 180.0, None),
                                           ('LIFT_CLEAN', 'lift', 'clean', None)]),
    # Modo 8 (14/12/2026, pedido tras probar el 7): rodillas (servos 3 y 4) plegando hacia el otro
    # lado y caderas (servos 1 y 2) a -90° como en el 7. Ver knee_rev_lift_waypoints.
    'lift_clean_knee_rev': ('Plegar patas limpio, rodillas al otro lado',
                            [('RETRACT_FRONT', 'front', 180.0, None),
                             ('LIFT_CLEAN', 'lift', 'clean_knee_rev', None)]),
    # Modo 9 (16/12/2026): imita la demostración grabada en rosbag (data/imitacion.json, generado
    # por eltronico_twin imitar_bag). Un motor cada vez, en el orden y hasta los ángulos de la
    # demostración, sin las pulsaciones equivocadas ni las excursiones corregidas. Ver imitation_waypoints.
    'imitation': ('Imitar demostración', [('RETRACT_FRONT', 'front', 180.0, None),
                                         ('IMITATE', 'lift', 'imitation', None)]),
    # Modo 10 (16/12/2026): segunda demostración (data/imitacion2.json). Relativa: cada paso
    # se aplica como desplazamiento desde la postura en que arranca el modo, porque al acabar
    # de grabarla se guardó el cero con las patas plegadas.
    'imitation2': ('Imitar demostración 2', [('RETRACT_FRONT', 'front', 180.0, None),
                                            ('IMITATE', 'lift', 'imitation2', None)]),
    # Pestaña REPETIR (16/12/2026): recorre los checkpoints grabados en la pestaña GRABAR
    # (WalkCycle.replay, puesto por el servidor). No está en MODE_ORDER: no sale en LIFECYCLE.
    'replay': ('Repetir movimiento', [('REPLAY', 'lift', 'replay', None)]),
    # Movimiento de subida grabado en GRABAR (mov_20261216_174356, "la subida buena", 16/12/2026):
    # data/subida_escalon.json, checkpoints absolutos respecto al cero guardado.
    'stair': ('Subida de escalón (mov 174356)', [('STAIR', 'lift', 'stair', None)]),
    # Subir escalón (16/12/2026, a petición del usuario): aproximación andando y después el
    # movimiento grabado 'stair'. Sustituye a retraer + avanzar hasta N + plegar (13/12/2026).
    'climb': ('Subir escalón', [
        ('APPROACH_STEP', 'cycle', 'walk_cycle.json', 2),
        ('STAIR', 'lift', 'stair', None),
    ]),
    # Tecla 7 (16/12/2026): 2 ciclos de aproximación, retráctil a 180° y el movimiento grabado de subida.
    # 19/12/2026 (noche): el avance con el torso en la huella ya no es andar hasta N (en PyBullet, al recoger
    # las dos patas a la vez rueda sobre las bolas y cae) sino UN empujón lento: caderas a 0° y rodillas a
    # -15° y luego caderas a -30° sin levantar los pies (sim: 0 caídas en 15 casos; ejes de cadera a 1-5,5 cm
    # del canto). Después, directamente la subida (sin N).
    # 20/12/2026 (usuario): el empujón no va bien en el robot; se quita la aproximación y el avance con las
    # bolas ya apoyadas en la huella es la marcha de la aproximación (walk_cycle.json), 2
    # ciclos. El empujón ('push') se conserva por si se vuelve a él.
    # 20/12 (tarde): el usuario vuelve a poner la aproximación (2 ciclos) antes de recoger la retráctil.
    # 20/12 (noche, usuario): el avance es el de la pestaña PULSO que funcionó en el robot: pulsos alternos
    # empuje / compensación (WalkCycle.PULSE_ADVANCE, los ejecuta LegZero) hasta que el ultrasonido marca
    # <= 20 cm (PULSE_STOP_CM). Antes: ('ADVANCE', 'lift', 'pushes', None), el remo a empujones.
    'climb_n': ('Subir escalón: aproximación, retráctil, avance a pulsos y subida', [
        ('APPROACH_STEP', 'cycle', 'walk_cycle.json', 2),
        ('RETRACT_FRONT', 'front', 180.0, None),
        ('ADVANCE', 'pulses', None, None),
        ('STAIR', 'lift', 'stair', None),
    ]),
    # 20/12/2026: prueba suelta del avance «remo rápido» (botón andar de la tablet).
    'remo': ('Remo rápido hasta < 19,3 cm', [
        ('ADVANCE', 'lift', 'pushes', None),
    ]),
}
# 16/12/2026: el usuario quitó de LIFECYCLE los modos 5, 7, 8, 9 y 0 (lift, lift_clean,
# lift_clean_knee_rev, imitation, imitation2); siguen en MODES para el gemelo y las pruebas.
MODE_ORDER = ('walk', 'paired', 'retract', 'extend', 'climb', 'stair', 'climb_n')
STAIR_FILE = 'subida_escalon.json'
# Empujón lento del avance de climb_n (grados de articulación respecto al cero guardado). Ver MODES['climb_n'].
PUSH_HIP_START, PUSH_HIP_END, PUSH_KNEE = 0.0, -30.0, -15.0
# 20/12/2026 (usuario): avance a empujones. Cada ronda: recolocar las patas con micromovimientos (una pata:
# rodilla arriba PUSH_KNEE_LIFT, cadera a PUSH_HIP_START, rodilla abajo PUSH_KNEE; luego la otra) y empujón
# fuerte: caderas hasta PUSH_HIP_END a PUSH_SPEED, alternando derecha/izquierda en tramos de PUSH_STEP_DEG
# (el control mueve un motor cada vez). Rodilla más positiva = pie más levantado (como el vuelo de la marcha).
PUSH_KNEE_LIFT = 0.0
PUSH_STEP_DEG = 10.0
PUSH_SPEED = .6
PUSH_MOVE_SPEED = .4            # recolocar
PUSH_TOL_DEG = 4.0              # empujón: llegar «más o menos»; a 0,6 una tolerancia de 1° haría oscilar


def push_round(start, joints):
    """(waypoints, {índice: mando}) de una ronda de «remo rápido» (20/12/2026) desde `start` (canal -> grados).

    Recolocar: 6 movimientos directos de un motor (rodilla arriba, cadera adelante, rodilla abajo; pata
    derecha y luego izquierda) a PUSH_MOVE_SPEED, sin miniwaypoints ni espera. Empujón: caderas hasta
    PUSH_HIP_END a PUSH_SPEED alternando derecha/izquierda en tramos de PUSH_STEP_DEG. Todo con tolerancia
    PUSH_TOL_DEG y pasarse vale (la versión de micromovimientos tardaba 30-50 s por ronda)."""
    channel = {name: c for name, c, *_ in joints}
    points, speeds = [], {}
    pose = dict(start)
    for side in ('right', 'left'):
        hip, knee = channel[f'hip_{side}'], channel[f'knee_{side}']
        for joint, value in ((knee, PUSH_KNEE_LIFT), (hip, PUSH_HIP_START), (knee, PUSH_KNEE)):
            pose = dict(pose)
            pose[joint] = value
            speeds[len(points)] = PUSH_MOVE_SPEED
            points.append(pose)
    hips = (channel['hip_right'], channel['hip_left'])
    steps = max(1, math.ceil(abs(PUSH_HIP_END - PUSH_HIP_START) / PUSH_STEP_DEG - 1e-9))
    for i in range(1, steps + 1):
        for hip in hips:
            pose = dict(pose)
            pose[hip] = PUSH_HIP_START + (PUSH_HIP_END - PUSH_HIP_START) * i / steps
            speeds[len(points)] = PUSH_SPEED
            points.append(pose)
    return points, speeds


def nearest_start(start, checkpoints, search=.35):
    """20/12/2026 (usuario): la subida grabada empieza en el miniwaypoint (tramos de 5°) más cercano a la
    postura actual, dentro del primer `search` del recorrido, en vez de ir siempre al checkpoint 1 (si la
    pata estaba más atrás, iba hacia delante y volvía, y chocaba con el escalón)."""
    path = replay_waypoints(checkpoints[0], checkpoints)
    window = path[:max(1, int(len(path) * search))]
    best = min(range(len(window)),
               key=lambda i: (max(abs(wrap(window[i][c] - start[c])) for c in start), i))
    return replay_waypoints(start, [window[best]]) + path[best + 1:], best
# Demostraciones: modo -> (archivo en data/, ángulos relativos a la postura de arranque)
IMITATIONS = {'imitation': ('imitacion.json', False), 'imitation2': ('imitacion2.json', True)}


def wrap(angle):
    """Ángulo equivalente en (-180, 180]."""
    angle = (angle + 180.0) % 360.0 - 180.0
    return 180.0 if angle == -180.0 else angle


def lift_waypoints():
    """Desplazamientos de ControlCore::create_lift_waypoints, en grados."""
    points = [(hip, min(135.0, 1.5 * hip)) for hip in range(10, 91, 10)]
    points += [(90, knee) for knee in (150.0, 165.0, 180.0)]
    return [(-hip, knee, -hip, knee) for hip, knee in points]


def clean_lift_waypoints(step=5.0):
    """Mismo recorrido que lift_waypoints (cadera hasta 90°, rodilla 1,5×cadera hasta 135° y
    luego hasta 180°) en pasos de `step` grados, para que las dos patas avancen casi a la par."""
    points = []
    hip = step
    while hip <= 90 + 1e-9:
        points.append((hip, min(135.0, 1.5 * hip)))
        hip += step
    knee = 135.0 + step
    while knee <= 180 + 1e-9:
        points.append((90.0, knee))
        knee += step
    return [(-h, k, -h, k) for h, k in points]


def knee_rev_lift_waypoints(step=5.0, hip_forward=25.0):
    """Rodillas hacia el otro lado (hasta -180°) y caderas a -90°, sin salir del cubo de 250 mm.

    En el gemelo, plegar la rodilla en negativo con la cadera en 0° o atrás saca la tibia por
    detrás (263-342 mm entre -55° y -110° de rodilla). Con la cadera +20° o más, la rodilla
    pliega entera dentro de 249 mm, y con la rodilla en -180° la cadera llega a -90° sin salirse.
    Por eso: 1) caderas a +25°, 2) rodillas 0 -> -180°, 3) caderas +25° -> -90°.
    """
    points = []
    hip = step
    while hip <= hip_forward + 1e-9:
        points.append((hip, 0.0))
        hip += step
    knee = step
    while knee <= 180 + 1e-9:
        points.append((hip_forward, -knee))
        knee += step
    hip = hip_forward - step
    while hip >= -90 - 1e-9:
        points.append((hip, -180.0))
        hip -= step
    return [(h, k, h, k) for h, k in points]


def imitation_waypoints(initial, steps, step=5.0, relative_to=None):
    """Posturas absolutas (respecto al cero) que recorren los pasos de la demostración.

    Cada paso mueve un solo canal hasta `hasta`, por el camino corto y en tramos de `step`
    grados; los demás canales se quedan donde estén. Si el robot no empieza en la postura
    inicial de la demostración, el primer movimiento de cada motor parte de donde esté.
    Con relative_to (postura inicial de la demostración) los pasos son desplazamientos desde
    `initial`: no dependen del cero guardado.
    """
    pose = {channel: wrap(angle) for channel, angle in initial.items()}
    if relative_to is not None:
        steps = [{**item, 'hasta': initial[int(item['canal'])] + float(item['hasta'])
                  - float(relative_to[str(int(item['canal']))])} for item in steps]
    points = []
    for item in steps:
        channel = int(item['canal'])
        start = pose[channel]
        delta = wrap(float(item['hasta']) - start)
        count = max(1, math.ceil(abs(delta) / step - 1e-9))
        for i in range(1, count + 1):
            pose[channel] = wrap(start + delta * i / count)
            points.append(dict(pose))
    return points


def replay_waypoints(start, checkpoints, step=5.0):
    """Posturas que recorren los checkpoints en orden, con las cuatro articulaciones a la vez
    en tramos de como mucho `step` grados.

    De la postura actual al primer checkpoint se va por el camino corto (el cero pudo
    recuperarse con otra vuelta). Entre checkpoints se respeta el sentido grabado: los ángulos
    no están envueltos, así que un giro de 200° se repite como 200° y no como -160°.
    """
    points = []
    pose = dict(start)
    for index, checkpoint in enumerate(checkpoints):
        if index == 0:
            delta = {c: wrap(checkpoint[c] - pose[c]) for c in pose}
        else:
            delta = {c: checkpoint[c] - checkpoints[index - 1][c] for c in pose}
        largest = max(abs(d) for d in delta.values())
        count = max(1, math.ceil(largest / step - 1e-9))
        base = dict(pose)
        for i in range(1, count + 1):
            points.append({c: wrap(base[c] + delta[c] * i / count) for c in pose})
        pose = {c: base[c] + delta[c] for c in pose}
    return points


class WalkCycle:
    TIME_SCALE = 2.0
    BLEND_SECONDS = 2.0
    TOLERANCE_DEG = 1.0
    CLEAN_TOLERANCE_DEG = 2.5     # a 0,6 la rodilla oscilaba ±30° buscando 1°
    CLEAN_MAX_SPEED = .40
    CLEAN_MIN_SPEED = .12         # por debajo el motor no vence la carga
    REVERSE_LIMIT_DEG = 6.0       # articulación; con 10° PCA0 desbocado salía del cubo (255 mm) en el gemelo
    REVERSE_SECONDS = .1          # 5 ticks: un pico dura 1-2; PCA0 desbocado, mucho más
    WAYPOINT_DWELL = .2
    # 20/12/2026 (noche, usuario: «sube la velocidad de los waypoints»): en la subida grabada (STAIR) mando
    # máx. 0,50 (antes 0,30), cerca de la consigna 0,40 (antes 0,25; con mini-waypoints de 5° siempre se
    # está «cerca») y espera en cada waypoint 0,05 s (antes 0,2 s × 69 = 14 s).
    STAIR_SPEED = .50
    STAIR_NEAR_SPEED = .40
    STAIR_DWELL = .05
    # 16/12/2026, a petición del usuario: un fallo en los 2 últimos waypoints de la última fase (68 y 69
    # de 69 en la subida) cuenta como movimiento completado: sin registro de fallo, sin reintento, LED verde.
    SUCCESS_TAIL_WAYPOINTS = 2
    # 20/12/2026 (usuario): con el 90 % o más de los waypoints de la subida hechos, si una pata se queda
    # TAIL_STUCK_S en el mismo waypoint es que ya ha subido y empuja contra el escalón: se da por completada.
    SUCCESS_TAIL_FRACTION = .9
    TAIL_STUCK_S = 3.0
    # Anti-oscilación (16/12/2026, PCA2 en REPETIR iba y venía ±7° a 0,40 sin entrar en ±2,5°):
    HUNT_LIMIT = 6                # cambios de sentido de un motor en el mismo waypoint -> parada
    NEAR_DEG = 15.0               # cerca de la consigna: mando acotado a NEAR_SPEED
    NEAR_SPEED = .25
    COAST_RPM = 4.0               # girando al revés más rápido que esto: esperar a que pare
    NUDGE_SPEED = .15             # a menos de 2×tolerancia: toques suaves en lazo abierto (el regulador
                                  # subía cada toque a 0,25 y movía 5°, tanto como la banda de ±2,5°)
    NUDGE_STEP = .05              # si el toque no mueve la articulación (PCA0 con el neutro desplazado no
    NUDGE_STEP_S = .25            # arrancaba a 0,15 y saltaba "sin avance"), se sube 0,05 cada 0,25 s
    NUDGE_MAX = .30
    NUDGE_PROGRESS_DEG = .5
    LEAD_S = .15                  # frenar antes: posición prevista dentro de LEAD_S con las rpm medidas
    COAST_MAX_S = .4              # espera máx. por inercia; luego vuelve a mandar (y a vigilar el giro al revés)
    # 20/12/2026 (usuario): en la subida, al andar, mantener el rumbo con la IMU y más fuerza en el avance
    # sin apoyo delantero. Rumbo: 1 s quieto calibrando el giróscopo al empezar la primera fase que anda;
    # luego la zancada de cada cadera se escala (1 ± STEER_GAIN·rumbo, máx. STEER_MAX). El signo del efecto
    # no se ha medido en esta marcha: si con la corrección puesta el rumbo sigue empeorando un ciclo
    # entero, se invierte (una vez).
    STEER_MODES = ('climb_n', 'climb', 'remo')          # solo en la subida (la WALK emparejada también tiene 'ADVANCE')
    STEER_PHASES = ('APPROACH_STEP', 'ADVANCE')
    STEER_GAIN = .02              # por grado de rumbo
    STEER_MAX = .35
    STEER_CAL_S = 1.0
    STEER_FLIP_DEG = 8.0          # rumbo mínimo para juzgar el signo
    PHASE_SPEED = {'ADVANCE': .6}
    # 20/12/2026 (usuario): el avance (ADVANCE) anda hasta tener la siguiente contrahuella a menos de
    # ADVANCE_STOP_CM (ultrasonido, ADVANCE_STOP_SAMPLES lecturas seguidas) y para en ese momento, aunque
    # sea a mitad de ciclo. Sin lecturas válidas en todo el avance hace los ciclos de la tabla (2), como antes;
    # si las hay pero no baja de ADVANCE_STOP_CM en ADVANCE_MAX_CYCLES ciclos, se para con fallo.
    DISTANCE_PHASES = ('ADVANCE',)
    ADVANCE_STOP_CM = 19.3
    PUSH_MAX_ROUNDS = 8
    # 20/12 (noche, usuario): avance a pulsos de climb_n. Empuje: caderas −8° y luego rodillas +20° (60 %);
    # 0,5 s; compensación: rodillas a −5° y luego caderas a 0° (ángulos respecto al cero); 0,5 s; otra vez.
    # 20/12 (noche, 2.ª prueba: «la cadera se mueve de más y van a descompás»): el empuje también va a
    # ÁNGULOS FIJOS (caderas a −8°, rodillas a +10°) en vez de relativo, sin acumular ni pasarse.
    PULSE_ADVANCE = {'hip': [.6, 8, -1], 'knee': [.6, 20, 1], 'to': {'knee': -5, 'hip': 0}, 'alternate': True,
                     'push_to': {'hip': -8, 'knee': 10}}
    PULSE_STOP_CM = 19.4           # 20/12 noche (usuario): para con <= 19,4 cm (antes 20), ADVANCE_STOP_SAMPLES seguidas
    PULSE_MAX_CYCLES = 30          # con lecturas válidas y sin llegar: fallo
    PULSE_CYCLES_NO_SENSOR = 2     # sin ninguna lectura válida: 2 ciclos y sigue (como el avance anterior)
    PUSH_ROUNDS_NO_SENSOR = 2
    ADVANCE_STOP_SAMPLES = 3
    ADVANCE_MAX_CYCLES = 8   # mando máx. en el avance con las bolas apoyadas (antes el general, 0,3)
    SPEED_STEP = .05
    DEFAULT_SPEED = .3
    MIN_SPEED = .05
    MAX_SPEED = 1.0

    def __init__(self, path, channels):
        self.cycles = {name: self.read_cycle(name) for name in ('walk_cycle.json', 'walk_paired.json', 'walk_advance.json')}
        self.replay = None          # checkpoints de la pestaña REPETIR
        self.stair = self.read_movement(STAIR_FILE)
        self.raw_start = {}
        self.imitations = {mode: self.read_imitation(name, relative)
                           for mode, (name, relative) in IMITATIONS.items()}
        self.frames, self.period = self.cycles['walk_cycle.json']
        try:
            data = yaml.safe_load(path.read_text())
            params = data['eltronico_posicion']['ros__parameters']
            servos = params['servos']
            ratios = params['gear_ratio']
            low = params['lower_limit_deg']
            high = params['upper_limit_deg']
            # Velocidad inicial de las pruebas: la del YAML (0,1) se quedaba en la zona muerta.
            self.speed = max(self.DEFAULT_SPEED, float(params['max_speed']))
            self.margin = float(params.get('limit_margin_deg', 0))
            if (not all(len(values) == 4 for values in (servos, ratios, low, high))
                    or sorted(servos) != [1, 2, 3, 4]
                    or any(abs(ratio) != 3.0 for ratio in ratios)
                    or not 0 < self.speed <= 1):
                raise ValueError('Mapa o transmisión inválidos.')
            # lower/upper_limit_deg se leen pero no se aplican en estas pruebas.
            self.joints = [(name, channels[servo - 1], ratio, lower, upper)
                           for name, servo, ratio, lower, upper in zip(JOINTS, servos, ratios, low, high)]
            front = (data.get('eltronico_lifecycle') or {}).get('ros__parameters') or {}
            self.front_angles = {}
            for key in ('extended', 'retracted'):
                value = front.get(f'front_{key}_deg')
                if value is not None:
                    value = float(value)
                    if not 0 <= value <= 180:
                        raise ValueError(f'front_{key}_deg debe estar en 0..180.')
                    self.front_angles[key] = value
        except (AttributeError, IndexError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
            raise ValueError(f'Configuración de posición inválida en {path}: {exc}') from exc
        self.front = None  # El servidor asigna front(ángulo) -> True cuando el microservo llega.
        self.mode = 'walk'
        self.bounds = {}
        self.gains = {}
        self.initial = {}
        self.targets = {}
        self.started = None
        self.stall = None
        self.done = False
        self.segment = 0
        self.segment_start = None
        self.detail = ''
        self.skipped = []
        self.clipped = set()
        self.waypoints = []
        self.waypoint = 0
        self.dwell = None
        self.clean = False
        self.reverse_since = None
        self.hunt = {}                # canal -> (último sentido, cambios) en el waypoint actual
        self.coast_since = None
        self.nudge = None             # (canal, sentido, desde, ángulo al empezar) del toque en curso

    @staticmethod
    def read_cycle(name='walk_cycle.json'):
        path = Path(__file__).with_name('data') / name
        data = json.loads(path.read_text())
        return data['frames_deg'], data['period_s'] * WalkCycle.TIME_SCALE

    @staticmethod
    def read_imitation(name, relative=False):
        """(pasos, postura inicial si es relativa) de la demostración, o None si no hay."""
        path = Path(__file__).with_name('data') / name
        if not path.is_file():
            return None
        data = json.loads(path.read_text())
        steps = data['pasos']
        if not steps or any(int(item['canal']) not in range(4) for item in steps):
            raise ValueError(f'{path}: pasos de imitación inválidos.')
        return steps, (data['inicio_deg'] if relative else None)

    @staticmethod
    def read_movement(name):
        """Checkpoints {canal: grados} de un movimiento de GRABAR copiado a data/, o None."""
        path = Path(__file__).with_name('data') / name
        if not path.is_file():
            return None
        points = [{int(c): float(a) for c, a in cp.items()} for cp in json.loads(path.read_text())['checkpoints']]
        if not points or any(sorted(cp) != [0, 1, 2, 3] for cp in points):
            raise ValueError(f'{path}: checkpoints inválidos.')
        return points

    @property
    def imitation(self):
        """Pasos del modo 9 (compatibilidad)."""
        return (self.imitations.get('imitation') or (None,))[0]

    def set_speed(self, value):
        self.speed = round(max(self.MIN_SPEED, min(self.MAX_SPEED, float(value))), 3)
        return self.speed

    def error(self, channel, angle):
        """Error envuelto: camino corto hacia la consigna."""
        return wrap(self.targets[channel] - angle)

    def prepare(self, angles, orientations, now, mode='walk'):
        if mode not in MODES:
            raise ValueError(f'Movimiento desconocido: {mode}')
        self.mode = mode
        self.targets = {channel: wrap(angles[channel]) for _, channel, *_ in self.joints}
        self.raw_start = {channel: float(angles[channel]) for _, channel, *_ in self.joints}
        self.done = False
        self.skipped = []
        self.clipped = set()
        self.gains = {}
        self.started = now
        self.heading = 0.0
        self.steer_sign = 1.0
        self.steer_flipped = False
        self.steer = 0.0
        self.imu_ref = None           # (sesgo del giróscopo, vertical) tras calibrar
        self.imu_cal = []
        self.imu_last = None
        self.steer_check = None       # (ciclo, rumbo) para juzgar el signo
        self.distance = None          # ultrasonido (cm) o None; lo pone LegZero en cada tick
        self.near_count = 0
        self.distance_seen = False
        self.begin_segment(0, now)

    def phases(self):
        return MODES[self.mode][1]

    def begin_segment(self, index, now):
        self.segment = index
        self.segment_start = now
        self.initial = dict(self.targets)
        self.stall = None
        if index >= len(self.phases()):
            self.done = True
            self.detail = f'{MODES[self.mode][0]} completado.'
            return
        name, kind, arg, _ = self.phases()[index]
        self.detail = name
        self.clean = arg in ('clean', 'clean_knee_rev', 'replay', 'stair', 'push', 'pushes') or arg in IMITATIONS
        self.fast = False
        self.fast_points = {}
        self.waypoint_since = now
        self.hunt = {}
        if kind == 'cycle':
            for _, channel, *_ in self.joints:
                self.gains[channel] = (1.0, 1.0)
        elif kind == 'pulses':
            self.near_count = 0
            self.pulse_cycles = 0
        elif kind == 'front':
            if self.front_angle(arg) is None or self.front is None:
                self.skipped.append(f'{name}: apoyo sin calibrar (front_{arg}_deg)')
                self.begin_segment(index + 1, now)
        elif kind == 'lift':
            self.waypoints = []
            self.waypoint = 0
            if arg == 'stair':
                if not self.stair:
                    raise ValueError(f'Subida de escalón: falta data/{STAIR_FILE}.')
                # Desde donde esté (tras andar, la postura de la aproximación) al checkpoint 1 por
                # el camino corto; luego en el sentido grabado.
                self.waypoints, first = nearest_start(self.initial, self.stair)
                self.stair_first = first
                self.dwell = None
                return
            if arg == 'pushes':
                self.push_rounds = 0
                self.near_count = 0
                self.waypoints, self.fast_points = push_round(self.initial, self.joints)
                self.dwell = None
                return
            if arg == 'push':
                # Empujón lento (19/12/2026): postura de partida y caderas hacia atrás con las rodillas fijas.
                start = {channel: (PUSH_HIP_START if name.startswith('hip') else PUSH_KNEE)
                         for name, channel, *_ in self.joints}
                end = {channel: (PUSH_HIP_END if name.startswith('hip') else PUSH_KNEE)
                       for name, channel, *_ in self.joints}
                self.waypoints = replay_waypoints(self.initial, [start, end])
                self.dwell = None
                return
            if arg == 'replay':
                if not self.replay:
                    raise ValueError('Repetir: no hay checkpoints.')
                self.waypoints = replay_waypoints(self.raw_start, self.replay)
                self.dwell = None
                return
            if arg in IMITATIONS:
                demo = self.imitations.get(arg)
                if not demo:
                    raise ValueError(f'Modo imitar: falta data/{IMITATIONS[arg][0]} '
                                     f'(ros2 run eltronico_twin imitar_bag).')
                self.waypoints = imitation_waypoints(self.initial, demo[0], relative_to=demo[1])
                self.dwell = None
                return
            if arg == 'clean_knee_rev':
                path = knee_rev_lift_waypoints()
            else:
                path = clean_lift_waypoints() if self.clean else lift_waypoints()
            for offsets in path:
                point = {}
                for (_, channel, *_), offset in zip(self.joints, offsets):
                    point[channel] = wrap(self.initial[channel] + offset)
                if not self.waypoints or point != self.waypoints[-1]:
                    self.waypoints.append(point)
            self.waypoint = 0
            self.dwell = None

    def near_end(self):
        """True si va por los SUCCESS_TAIL_WAYPOINTS últimos waypoints de la última fase."""
        if self.started is None or self.done or self.segment != len(self.phases()) - 1:
            return False
        total = len(self.waypoints)
        return (self.phases()[self.segment][1] == 'lift' and bool(self.waypoints)
                and (self.waypoint >= total - self.SUCCESS_TAIL_WAYPOINTS
                     or self.waypoint >= self.SUCCESS_TAIL_FRACTION * total))

    def snapshot(self):
        """Dónde va el movimiento, para retomarlo tras un fallo (resume)."""
        return {'mode': self.mode, 'segment': self.segment, 'phase': self.phase(),
                'waypoint': self.waypoint, 'waypoints': [dict(w) for w in self.waypoints],
                'targets': dict(self.targets), 'detail': self.detail}

    def resume(self, snapshot, angles, now):
        """Retoma un movimiento en la fase del fallo; en las fases por waypoints, en el mismo waypoint
        (el que no se alcanzó). Las fases de marcha vuelven a empezar su ciclo desde la postura actual."""
        self.prepare(angles, None, now, snapshot['mode'])
        segment = int(snapshot['segment'])
        if segment:
            self.begin_segment(segment, now)
        if self.phases()[segment][1] == 'lift' and snapshot['waypoints'] and self.phases()[segment][2] != 'pushes':
            self.waypoints = [{int(c): v for c, v in w.items()} for w in snapshot['waypoints']]
            self.waypoint = min(int(snapshot['waypoint']), len(self.waypoints) - 1)
            self.dwell = None

    def pulsing(self):
        """True si la fase en curso es el avance a pulsos (lo mueve LegZero, dos motores a la vez)."""
        return (self.started is not None and not self.done
                and self.phases()[self.segment][1] == 'pulses')

    def pulse_cycle_done(self, now):
        """LegZero acabó un ciclo empuje + compensación."""
        self.pulse_cycles += 1
        limit = self.PULSE_MAX_CYCLES if self.distance_seen else self.PULSE_CYCLES_NO_SENSOR
        if self.pulse_cycles >= limit:
            if self.distance_seen:
                raise ValueError(f'{self.phase()}: {limit} pulsos sin ver la contrahuella a <= '
                                 f'{self.PULSE_STOP_CM:g} cm; parado.')
            self.begin_segment(self.segment + 1, now)

    def front_angle(self, arg):
        """Ángulo fijo de la fase o, si es 'extended'/'retracted', el calibrado en el YAML."""
        if isinstance(arg, (int, float)):
            return float(arg)
        return self.front_angles.get(arg)

    def phase(self):
        """Nombre lifecycle de la fase en curso, o None si no hay movimiento."""
        if self.started is None or self.done:
            return None
        return self.phases()[self.segment][0]

    def waiting_next(self):
        """True si la fase en curso es una marcha sin fin que termina con N en la TUI."""
        if self.phase() is None:
            return False
        _, kind, _, cycles = self.phases()[self.segment]
        return kind == 'cycle' and cycles is None and self.segment + 1 < len(self.phases())

    def next_phase(self, now):
        """Orden del usuario: terminar la marcha sin fin y pasar a la fase siguiente."""
        if not self.waiting_next():
            raise ValueError('N solo sirve mientras el movimiento está andando sin fin.')
        self.begin_segment(self.segment + 1, now)

    def cycle_targets(self, frames, period, now):
        elapsed = now - self.segment_start
        phase = (elapsed / period) % 1 * len(frames)
        index = int(phase)
        fraction = phase - index
        here, there = frames[index], frames[(index + 1) % len(frames)]
        blend = min(1.0, elapsed / self.BLEND_SECONDS)
        for (_, channel, *_), a, b in zip(self.joints, here, there):
            target = a + fraction * (b - a)
            scaled = target * self.gains[channel][target >= 0]
            self.targets[channel] = wrap(self.initial[channel] + blend * wrap(scaled - self.initial[channel]))
        return elapsed / period

    def feed_imu(self, sample, now):
        """Muestra de la IMU ({'gyro': °/s, 'accel': m/s²} o None) en cada tick: integra el rumbo."""
        dt = 0.0 if self.imu_last is None else min(.1, now - self.imu_last)
        self.imu_last = now
        self.imu_sample = sample
        if sample is None or self.imu_ref is None:
            return
        bias, up = self.imu_ref
        self.heading += sum((g - b) * u for g, b, u in zip(sample['gyro'], bias, up)) * dt

    def steering(self, name, now):
        """True mientras calibra (motores quietos). Pone las ganancias de las caderas según el rumbo."""
        sample = getattr(self, 'imu_sample', None)
        if (self.mode not in self.STEER_MODES or name not in self.STEER_PHASES
                or (sample is None and self.imu_ref is None)):
            return False
        if self.imu_ref is None:
            if sample is not None:
                self.imu_cal.append(sample)
            if now - self.segment_start < self.STEER_CAL_S:
                self.detail = f'{name}: quieto, calibrando la IMU'
                return True
            cal = self.imu_cal or [sample]
            gyro = [sum(s['gyro'][i] for s in cal) / len(cal) for i in range(3)]
            accel = [sum(s['accel'][i] for s in cal) / len(cal) for i in range(3)]
            norm = sum(a * a for a in accel) ** .5
            up = tuple(a / norm for a in accel) if 6.0 < norm < 14.0 else (0.0, 0.0, 1.0)
            self.imu_ref, self.heading = (tuple(gyro), up), 0.0
            self.segment_start = now                  # el ciclo empieza tras calibrar
        self.steer = max(-self.STEER_MAX, min(self.STEER_MAX, self.STEER_GAIN * self.heading)) * self.steer_sign
        for joint, channel, *_ in self.joints:
            if joint.startswith('hip'):
                g = 1.0 + (self.steer if joint == 'hip_left' else -self.steer)
                self.gains[channel] = (g, g)
        return False

    def judge_steer_sign(self, cycle):
        """Al acabar cada ciclo: si corrigiendo de verdad el rumbo crece en valor absoluto, invertir el signo."""
        if self.imu_ref is None or self.steer_flipped:
            return
        previous = self.steer_check
        self.steer_check = (cycle, self.heading)
        if previous is None or previous[0] == cycle:
            return
        before, after = abs(previous[1]), abs(self.heading)
        if before >= self.STEER_FLIP_DEG and after > before + 3.0 and abs(self.steer) >= self.STEER_MAX / 2:
            self.steer_sign, self.steer_flipped = -self.steer_sign, True

    def update(self, angles, now):
        if self.done:
            return None
        name, kind, arg, cycles = self.phases()[self.segment]
        if kind == 'cycle':
            if self.steering(name, now):
                return None
            frames, period = self.cycles[arg]
            progress = self.cycle_targets(frames, period, now)
            if self.mode in self.STEER_MODES and name in self.STEER_PHASES and self.imu_ref is not None:
                self.judge_steer_sign(int(progress))
            if cycles is None:
                self.detail = f'{name}: ciclo {int(progress) + 1}'
                if self.waiting_next():
                    self.detail += ' | N: dejar de andar y seguir'
            else:
                rumbo = ''
                if self.mode in self.STEER_MODES and name in self.STEER_PHASES and self.imu_ref is not None:
                    rumbo = (f' | rumbo {self.heading:+.0f}°, corrige {self.steer:+.2f}'
                             + (' (signo invertido)' if self.steer_flipped else ''))
                self.detail = f'{name}: ciclo {min(int(progress) + 1, cycles)}/{cycles}' + rumbo
                if self.mode in self.STEER_MODES and name in self.DISTANCE_PHASES:
                    d = getattr(self, 'distance', None)
                    if d is not None:
                        self.distance_seen = True
                        self.near_count = self.near_count + 1 if d < self.ADVANCE_STOP_CM else 0
                    sensor = '—' if d is None else f'{d:.0f} cm'
                    self.detail = (f'{name}: ciclo {int(progress) + 1} hasta < {self.ADVANCE_STOP_CM:g} cm '
                                   f'(ultrasonido {sensor})' + rumbo)
                    if self.near_count >= self.ADVANCE_STOP_SAMPLES:
                        self.near_count = 0
                        self.begin_segment(self.segment + 1, now)
                        return self.update(angles, now)
                    if self.distance_seen:
                        if progress >= self.ADVANCE_MAX_CYCLES:
                            raise ValueError(f'{name}: {self.ADVANCE_MAX_CYCLES} ciclos sin ver la contrahuella a menos de '
                                             f'{self.ADVANCE_STOP_CM:g} cm; parado.')
                        return self.next_move({c: self.error(c, a) for c, a in angles.items()}, angles, now)
                if progress >= cycles:
                    self.begin_segment(self.segment + 1, now)
                    return self.update(angles, now)
        elif kind == 'pulses':
            self.targets.update({c: wrap(a) for c, a in angles.items()})   # la subida sale de aquí
            d = getattr(self, 'distance', None)
            if d is not None:
                self.distance_seen = True
                self.near_count = self.near_count + 1 if d <= self.PULSE_STOP_CM else 0
            if self.near_count >= self.ADVANCE_STOP_SAMPLES:
                self.near_count = 0
                self.begin_segment(self.segment + 1, now)
                return self.update(angles, now)
            sensor = '—' if d is None else f'{d:.0f} cm'
            self.detail = (f'{name}: pulso {self.pulse_cycles + 1} (empuje / compensación) hasta '
                           f'<= {self.PULSE_STOP_CM:g} cm (ultrasonido {sensor})')
            return None
        elif kind == 'front':
            angle = self.front_angle(arg)
            self.detail = f'{name}: microservo a {angle:g}°'
            if self.front(angle):
                self.begin_segment(self.segment + 1, now)
                return self.update(angles, now)
            return None
        elif kind == 'lift':
            pushes = arg == 'pushes'
            if pushes:
                d = getattr(self, 'distance', None)
                if d is not None:
                    self.distance_seen = True
                    self.near_count = self.near_count + 1 if d < self.ADVANCE_STOP_CM else 0
                if self.near_count >= self.ADVANCE_STOP_SAMPLES:
                    self.near_count = 0
                    self.begin_segment(self.segment + 1, now)
                    return self.update(angles, now)
                self.fast = self.fast_points.get(self.waypoint)
                self.clean = not self.fast
            self.targets.update(self.waypoints[self.waypoint])
            self.detail = f'{name}: waypoint {self.waypoint + 1}/{len(self.waypoints)}'
            if pushes:
                sensor = '—' if d is None else f'{d:.0f} cm'
                self.detail = (f'{name}: ronda {self.push_rounds + 1}, '
                               f'{"empujón" if self.fast == PUSH_SPEED else "recolocando"} {self.waypoint + 1}/{len(self.waypoints)}'
                               f' hasta < {self.ADVANCE_STOP_CM:g} cm (ultrasonido {sensor})')
            if self.clean:
                self.detail += f' (mando máx. {self.speed_cap():.2f})'
            if self.near_end() and now - self.waypoint_since > self.TAIL_STUCK_S:
                raise ValueError(f'{name}: {self.TAIL_STUCK_S:g} s sin pasar del waypoint {self.waypoint + 1}/'
                                 f'{len(self.waypoints)} (ya arriba, empuja contra el escalón)')
            errors = {c: self.error(c, a) for c, a in angles.items()}
            if self.fast:
                # Empujón: sentido de cada motor al empezar el tramo; si se pasa de la consigna, vale (no vuelve).
                key = (self.segment, self.push_rounds, self.waypoint)
                if getattr(self, 'fast_key', None) != key:
                    self.fast_key = key
                    self.fast_dir = {c: math.copysign(1, e) for c, e in errors.items() if abs(e) > self.tolerance()}
                errors = {c: (0.0 if c in self.fast_dir and math.copysign(1, e) != self.fast_dir[c] else e)
                          for c, e in errors.items()}
            if all(abs(e) <= self.tolerance() for e in errors.values()):
                self.dwell = now if self.dwell is None else self.dwell
                dwell = self.STAIR_DWELL if self.phase() == 'STAIR' else self.WAYPOINT_DWELL
                if now - self.dwell >= (0.0 if self.fast else dwell):
                    self.dwell = None
                    self.waypoint_since = now
                    if self.waypoint + 1 >= len(self.waypoints):
                        if pushes:
                            self.push_rounds += 1
                            limit = self.PUSH_MAX_ROUNDS if self.distance_seen else self.PUSH_ROUNDS_NO_SENSOR
                            if self.push_rounds >= limit:
                                if self.distance_seen:
                                    raise ValueError(f'{name}: {limit} empujones sin ver la contrahuella a menos de '
                                                     f'{self.ADVANCE_STOP_CM:g} cm; parado.')
                                self.begin_segment(self.segment + 1, now)
                            else:
                                self.waypoints, self.fast_points = push_round(dict(self.targets), self.joints)
                                self.waypoint = 0
                                self.hunt = {}
                        else:
                            self.begin_segment(self.segment + 1, now)
                    else:
                        self.waypoint += 1
                        self.hunt = {}
                self.stall = None
                return None
            self.dwell = None
            return self.next_move(errors, angles, now)
        errors = {channel: self.error(channel, angle) for channel, angle in angles.items()}
        return self.next_move(errors, angles, now)

    def next_move(self, errors, angles, now):
        channel = max(errors, key=lambda key: abs(errors[key]))
        if abs(errors[channel]) <= self.tolerance():
            self.stall = None
            return None
        direction = math.copysign(1, errors[channel])
        if self.clean:
            last, changes = self.hunt.get(channel, (direction, 0))
            changes += last != direction
            self.hunt[channel] = direction, changes
            if changes > self.HUNT_LIMIT:
                raise ValueError(f'PCA{channel} oscila alrededor del waypoint {self.waypoint + 1} '
                                 f'({changes} cambios de sentido); parado para no forzar el engranaje.')
        if not (self.stall is not None and self.stall[:2] == (channel, direction)
                and direction * wrap(angles[channel] - self.stall[2]) < -self.REVERSE_LIMIT_DEG):
            self.reverse_since = None
        if (self.stall is None or self.stall[:2] != (channel, direction)
                or direction * wrap(angles[channel] - self.stall[2]) >= .5):
            self.stall = channel, direction, angles[channel], now
        elif direction * wrap(angles[channel] - self.stall[2]) < -self.REVERSE_LIMIT_DEG:
            # Debe mantenerse REVERSE_SECONDS: un pico aislado del encoder no es un giro al revés.
            self.reverse_since = now if self.reverse_since is None else self.reverse_since
            if now - self.reverse_since >= self.REVERSE_SECONDS:
                raise ValueError(f'PCA{channel}: gira al revés de la orden; revisa su cable de señal '
                                 f'y el servo antes de seguir.')
            return channel, direction
        elif now - self.stall[3] > 1.5:
            raise ValueError(f'PCA{channel}: sin avance hacia la consigna de {MODES[self.mode][0]}.')
        return channel, direction

    def tolerance(self):
        if getattr(self, 'fast', False):
            return PUSH_TOL_DEG
        return self.CLEAN_TOLERANCE_DEG if self.clean else self.TOLERANCE_DEG

    def clean_drive(self, error, joint_speed, now, channel=None, angle=None):
        """Movimientos limpios: (mando máx., None, regular rpm) o (None, motivo para dejar el motor en neutro, _).

        error: consigna - ángulo (°, envuelto); joint_speed: velocidad articular medida (°/s).
        Con el motor aún girando hacia el otro lado no se invierte (el regulador de rpm lo veía
        lento y metía todo el mando: así oscilaba PCA2). Si con la velocidad actual llegará a la
        tolerancia en LEAD_S, se suelta antes para no pasarse.
        """
        toward = joint_speed * math.copysign(1, error)
        if toward < -2 * self.COAST_RPM:          # 1 rpm de motor = 2 °/s de articulación
            self.coast_since = now if self.coast_since is None else self.coast_since
            if now - self.coast_since <= self.COAST_MAX_S:
                # Mientras frena por inercia no es "girar al revés de la orden": se rearma el control.
                self.stall = self.reverse_since = None
                return None, 'esperando a que pare', False
        else:
            self.coast_since = None
        if toward > 0 and abs(error) - toward * self.LEAD_S <= self.tolerance():
            return None, 'frenando antes de la consigna', False
        cap = self.speed_cap()
        if abs(error) <= 2 * self.tolerance():
            return min(max(cap, self.NUDGE_SPEED), self.nudge_level(channel, error, angle, now)), None, False
        self.nudge = None
        near = self.STAIR_NEAR_SPEED if self.phase() == 'STAIR' else self.NEAR_SPEED
        return (min(cap, near) if abs(error) <= self.NEAR_DEG else cap), None, True

    def nudge_level(self, channel, error, angle, now):
        """Mando del toque suave: NUDGE_SPEED y, mientras no avance, NUDGE_STEP más cada NUDGE_STEP_S."""
        direction = math.copysign(1, error)
        if angle is None:
            return self.NUDGE_SPEED
        state = self.nudge
        if state is None or state[:2] != (channel, direction):
            self.nudge = state = channel, direction, now, angle, self.NUDGE_SPEED
        elif direction * wrap(angle - state[3]) >= self.NUDGE_PROGRESS_DEG:
            # Avanza: se conserva el mando que ha bastado para mover este motor en este sentido.
            self.nudge = state = channel, direction, now, angle, self.current_nudge(state, now)
        return self.current_nudge(state, now)

    def current_nudge(self, state, now):
        steps = int((now - state[2]) / self.NUDGE_STEP_S)
        return min(self.NUDGE_MAX, state[4] + steps * self.NUDGE_STEP)

    def speed_cap(self):
        if self.clean:
            if self.phase() == 'STAIR':
                return self.STAIR_SPEED
            return min(self.speed, self.CLEAN_MAX_SPEED)
        boost = self.PHASE_SPEED.get(self.phase(), 0.0) if self.mode in self.STEER_MODES else 0.0
        return max(self.speed, boost)

    def move_speed(self, error):
        """Módulo del mando para un error (grados de articulación): frena al acercarse."""
        cap = self.speed_cap()
        if getattr(self, 'fast', False):
            return min(cap, self.fast)             # remo rápido: mando fijo del tramo, sin frenar al acercarse
        floor = max(self.CLEAN_MIN_SPEED, .35 * cap) if self.clean else max(.04, .4 * cap)
        return min(cap, floor + .01 * abs(error))

    def state(self):
        return {'active': self.started is not None, 'period_s': self.period,
                'mode': self.mode, 'speed': self.speed, 'title': MODES[self.mode][0], 'detail': self.detail,
                'done': self.done, 'skipped': list(self.skipped),
                'phase': self.phase(), 'waiting_next': self.waiting_next(),
                'modes': [[key, MODES[key][0]] for key in MODE_ORDER],
                'front': dict(self.front_angles),
                'targets': {str(c): v for c, v in self.targets.items()},
                'limited': [name for name, channel, *_ in self.joints if channel in self.clipped]}
