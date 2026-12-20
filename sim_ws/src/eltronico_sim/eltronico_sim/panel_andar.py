"""Panel de terminal de la simulación. q sale, h ayuda.
Con modos_sim (simulacion.launch.py) además hace de mando IR: las teclas publican /ir/evento.
Sólo lo que percibe el robot (ultrasonido, IMU, rodillas): sin posiciones de Gazebo ni del obstáculo."""
import curses
import json
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

PHASES = ['CAL', 'APROXIMAR', 'RETROCEDER', 'COMPROBAR', 'GIRAR', 'RODEAR', 'VOLVER', 'FINAL']
SHORT = {'CAL': 'CAL', 'APROXIMAR': 'APROX', 'RETROCEDER': 'ATRÁS', 'COMPROBAR': 'MIRAR', 'GIRAR': 'GIRAR', 'RODEAR': 'RODEAR',
         'VOLVER': 'VOLVER', 'FINAL': 'FINAL'}
ARROWS = '→↗↑↖←↙↓↘'          # 0°, 45°… en pantalla (x a la derecha, y hacia arriba)
SPARK = ' ▁▂▃▄▅▆▇█'
KNEES = (('3', 'IZQ', 'PCA3'), ('2', 'DER', 'PCA2'))
RANGE_CM = 60.0
# Barra de modos: (botón, etiqueta, modo de modos_sim)
MODE_BAR = (('1', 'TELEOP', 'TELEOP'), ('2', 'WALK PIE', 'WALK'), ('3', 'ANDAR', 'ANDAR'), ('7', 'ESCALÓN', 'ESCALON'),
            ('5', 'APROXIMACIÓN', 'APROXIMACION'), ('9', 'ESQUIVAR', 'ESQUIVAR'),
            ('0+▶', 'SUBIDA', 'SUBIDA'), ('▶', 'QUIETO', 'QUIETO'))
KEY_BUTTON = {ord(str(n)): f'BTN_{n}' for n in range(10)}
KEY_BUTTON.update({ord(' '): 'BTN_PLAY', ord('p'): 'BTN_PLAY', ord('P'): 'BTN_PLAY',
                   curses.KEY_UP: 'BTN_2', curses.KEY_DOWN: 'BTN_8',
                   curses.KEY_LEFT: 'BTN_4', curses.KEY_RIGHT: 'BTN_6'})

COLORS = {}


def color(name, bold=False):
    attr = COLORS.get(name, 0)
    return attr | (curses.A_BOLD if bold else 0)


def init_colors():
    if not curses.has_colors():
        return
    curses.start_color()
    curses.use_default_colors()
    for i, (name, fg, bg) in enumerate([
            ('red', curses.COLOR_RED, -1), ('yellow', curses.COLOR_YELLOW, -1),
            ('green', curses.COLOR_GREEN, -1), ('cyan', curses.COLOR_CYAN, -1),
            ('blue', curses.COLOR_BLUE, -1), ('magenta', curses.COLOR_MAGENTA, -1),
            ('dim', 8 if curses.COLORS > 8 else curses.COLOR_WHITE, -1),
            ('on_red', curses.COLOR_BLACK, curses.COLOR_RED), ('on_yellow', curses.COLOR_BLACK, curses.COLOR_YELLOW),
            ('on_green', curses.COLOR_BLACK, curses.COLOR_GREEN), ('on_cyan', curses.COLOR_BLACK, curses.COLOR_CYAN),
            ('on_dim', curses.COLOR_WHITE, 8 if curses.COLORS > 8 else curses.COLOR_BLACK)], start=1):
        curses.init_pair(i, fg, bg)
        COLORS[name] = curses.color_pair(i)


def dist_color(cm, lim, on=False):
    pre = 'on_' if on else ''
    if cm is None:
        return 'on_dim' if on else 'dim'
    if cm < (lim.get('backup') or lim.get('stop') or 8):
        return pre + 'red'
    if cm < (lim.get('obst') or 16):
        return pre + 'yellow'
    return pre + 'green'


class Screen:
    def __init__(self, win):
        self.win = win

    def text(self, y, x, s, attr=0):
        h, w = self.win.getmaxyx()
        if 0 <= y < h and 0 <= x < w - 1:
            try:
                self.win.addnstr(y, x, s, w - 1 - x, attr)
            except curses.error:
                pass

    def box(self, y, x, h, w, title, attr=0):
        self.text(y, x, '╭' + '─' * (w - 2) + '╮', color('dim'))
        for i in range(1, h - 1):
            self.text(y + i, x, '│', color('dim'))
            self.text(y + i, x + w - 1, '│', color('dim'))
        self.text(y + h - 1, x, '╰' + '─' * (w - 2) + '╯', color('dim'))
        self.text(y, x + 2, f' {title} ', attr or color('cyan', True))


def spark(values, width):
    """Mini gráfica; devuelve (texto, mínimo, máximo) de lo dibujado."""
    vals = list(values[-width:])
    real = [v for v in vals if v is not None]
    if not real:
        return '', None, None
    lo, hi = min(real), max(real)
    span = (hi - lo) or 1.0
    return ''.join(' ' if v is None else SPARK[1 + int(7 * (v - lo) / span)] for v in vals), lo, hi


def draw_spark(sc, y, x, w, values, label, unit, col):
    text, lo, hi = spark(values, w - 22)
    sc.text(y, x, label, color('dim'))
    sc.text(y, x + 10, text, color(col))
    if lo is not None:
        sc.text(y, x + 10 + len(text) + 1, f'{lo:.0f}…{hi:.0f}{unit}', color('dim'))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class Panel(Node):
    def __init__(self):
        super().__init__('eltronico_panel_andar')
        self.help = False
        self.scan = None
        self.state = None
        self.t0 = None
        self.dist_hist, self.head_hist = [], []
        self.received = time.monotonic()
        self.create_subscription(LaserScan, '/eltronico/ultrasonido', lambda m: setattr(self, 'scan', m), 10)
        self.create_subscription(String, '/eltronico_andar/state', self._state, 10)
        self.cube = None
        self.create_subscription(String, '/eltronico_cubo/state', lambda m: setattr(self, 'cube', json.loads(m.data)), 10)
        self.ir_pub = self.create_publisher(String, '/ir/evento', 10)
        self.sent = None

    def remote(self):
        """Sólo hace de mando con modos_sim vivo: así no manda nada a un robot real del mismo dominio."""
        return bool(self.state and self.state.get('sim_mode')) and time.monotonic() - self.received < 2

    def press(self, button):
        if not self.remote():
            self.sent = (button, 'sin modos_sim: no se envía')
            return
        event = {'boton': button, 'reconocido': True, 'repeticion': False, 'origen': 'panel_andar'}
        self.ir_pub.publish(String(data=json.dumps(event)))
        self.sent = (button, 'enviado')

    def _state(self, msg):
        s = json.loads(msg.data)
        self.state, self.received = s, time.monotonic()
        if self.t0 is None or s['t'] < self.t0:
            self.t0 = s['t']
        self.dist_hist = (self.dist_hist + [s.get('raw_cm')])[-200:]
        self.head_hist = (self.head_hist + [s.get('heading')])[-200:]


def draw_header(sc, s, node, w):
    status = s['status'] if s else 'SIN DATOS'
    badge = {'ANDANDO': 'on_cyan', 'TERMINADO': 'on_green', 'PARADO': 'on_red',
             'QUIETO': 'on_yellow'}.get(status, 'on_dim')
    sc.text(0, 0, ' ' * (w - 1), color('on_dim'))
    sc.text(0, 1, ' ELTRONICO · SIM · Gazebo   ', color('on_dim', True))
    sc.text(0, 30, f' {status} ', color(badge, True))
    if s:
        el = s['t'] - (node.t0 or s['t'])
        info = f'{s.get("mode", "")}   ⏱ {int(el // 60):02d}:{el % 60:04.1f}   vueltas {s["turns"]}'
        sc.text(0, 32 + len(status) + 2, info, color('on_dim', True))
    stale = time.monotonic() - node.received
    if s and stale > 2:
        sc.text(0, w - 22, f' sin datos {stale:3.0f} s ', color('on_red', True))
    else:
        sc.text(0, w - 19, ' h ayuda · q sale ', color('on_dim'))


def draw_modes(sc, y, s, node):
    """Barra de modos (modos_sim): el activo resaltado y lo último que llegó del mando."""
    cur = (s or {}).get('sim_mode')
    x = 1
    sc.text(y, x, 'MODO', color('dim'))
    x += 5
    for key, label, mode in MODE_BAR:
        active = mode == cur
        attr = color('on_cyan' if active and mode != 'QUIETO' else 'on_yellow' if active else 'dim', active)
        text = f' {key} {label} '
        sc.text(y, x, text, attr)
        x += len(text) + 1
    if (s or {}).get('climb_ready'):
        sc.text(y, x, ' 0 ✓ pulsa ▶ (espacio) para SUBIR ', color('on_green', True))
        x += 36
    trace = (s or {}).get('ir_trace') or []
    if trace:
        sc.text(y, x + 1, '⌁ ' + trace[-1], color('magenta', True))


def draw_mode_line(sc, y, s, w):
    """Segunda línea según el modo: pipeline de esquivar, orden de teleop o progreso de la subida."""
    mode = s.get('sim_mode')
    if mode == 'TELEOP':
        tele = s.get('teleop') or {}
        sc.text(y, 1, ' TELEOP ', color('on_cyan', True))
        sc.text(y, 10, f'orden {tele.get("order") or "—"}   cola {tele.get("queue", 0)}/3', color('cyan', True))
        sc.text(y, 40, '↑/2 adelante  ↓/8 atrás  ←/4 izq  →/6 der   (una vuelta de una rodilla por orden)',
                color('dim'))
    elif mode == 'SUBIDA':
        c = s.get('climb') or {}
        total, step = c.get('total', 0), c.get('step', 0)
        sc.text(y, 1, ' SUBIDA ', color('on_cyan', True))
        for i in range(total):
            done = c.get('done') or i < step - 1
            sc.text(y, 10 + 4 * i, f'[{i + 1}]', color('green' if done else 'on_cyan' if i == step - 1 else 'dim', True))
        sc.text(y, 12 + 4 * total, f'falta {c.get("error", 0):.0f}°  · subida_escalon.json (GRABAR del robot)',
                color('dim'))
    elif mode in ('ESCALON', 'APROXIMACION'):
        e = s.get('escalon') or {}
        sc.text(y, 1, ' ESCALÓN ', color('on_cyan', True))
        x = 11
        for name in ('ANDAR', 'COLOCAR', 'SUBIR', 'HECHO'):
            sc.text(y, x, f' {name} ', color('on_cyan' if e.get('state') == name else 'dim', True))
            x += len(name) + 3
        pitch = s.get('imu_pitch')
        sc.text(y, x + 1, f'{s.get("detail", "")[:60]}  · cabeceo IMU '
                + ('—' if pitch is None else f'{pitch:+.1f}°'), color('cyan', True))
    elif mode == 'ANDAR':
        sc.text(y, 1, ' ANDAR ', color('on_cyan', True))
        sc.text(y, 9, 'recto con la IMU, una rodilla cada vez (pasos_adelante)', color('dim'))
    elif mode == 'QUIETO':
        sc.text(y, 1, ' QUIETO ', color('on_yellow', True))
        sc.text(y, 10, 'teclas: 1 teleop · 3 andar · 2 caminar de pie · 7 escalón · 5 aproximación · 9 esquivar · 0 y espacio subida · espacio parar',
                color('dim'))
    else:
        draw_phases(sc, y, s)


def draw_phases(sc, y, s):
    avoid = (s or {}).get('avoid') or {}
    cur = 'CAL' if (s or {}).get('phase') == 'CAL' else avoid.get('state')
    done = (s or {}).get('status') == 'TERMINADO'
    idx = PHASES.index(cur) if cur in PHASES else -1
    x = 1
    for i, ph in enumerate(PHASES):
        label = f' {SHORT[ph]} '
        if done or i < idx:
            attr = color('green')
            label = f' ✓{SHORT[ph]} '
        elif i == idx:
            attr = color('on_red' if s.get('status') == 'PARADO' else 'on_cyan', True)
        else:
            attr = color('dim')
        sc.text(y, x, label, attr)
        x += len(label)
        if i < len(PHASES) - 1:
            sc.text(y, x, '›', color('dim'))
            x += 1
    check = avoid.get('check') or {}
    if check.get('result'):
        base, side_cm = check.get('base'), check.get('glance')
        fmt = lambda v: '—' if v is None else f'{v:.0f}'
        sc.text(y, x + 2, f'vistazo {fmt(base)}→{fmt(side_cm)} cm = {check["result"]}'
                + (f'  rodeo extra {avoid["reavoid"]}' if avoid.get('reavoid') else ''),
                color('yellow' if check['result'] == 'tubo' else 'green', True))
        x += 34
    if avoid.get('state') == 'RODEAR' or avoid.get('count'):
        sc.text(y, x + 2, f'rodeo {avoid.get("count", 0)}/{avoid.get("pass_turns", "?")}  '
                          f'lado {"izq" if avoid.get("side", 0) > 0 else "der" if avoid.get("side") else "-"}'
                          + (' (cambiado: al otro lado sólo gira avanzando)' if avoid.get('side_changed') else ''),
                color('magenta', True))


def draw_ultra(sc, y, x, w, s, node):
    lim = (s or {}).get('limits_cm') or {}
    sc.box(y, x, 13, w, 'ULTRASONIDO')
    sc.text(y, x + w - 25, ' /eltronico/ultrasonido ', color('dim'))
    med, raw = (s or {}).get('median_cm'), (s or {}).get('raw_cm')
    sc.text(y + 1, x + 2, '—' if med is None else f'{med:5.1f}', color(dist_color(med, lim), True))
    sc.text(y + 1, x + 8, 'cm ◆ decide (mediana quieto)', color('dim'))
    sc.text(y + 2, x + 2, '—' if raw is None else f'{raw:5.1f}', color(dist_color(raw, lim), True))
    sc.text(y + 2, x + 8, 'cm █ ahora (mínimo de los rayos)', color('dim'))
    # Barra 0..RANGE_CM: lectura actual, mediana (◆) y umbrales de esquivar.
    bw = w - 4
    pos = lambda cm: min(bw - 1, int(min(cm, RANGE_CM) / RANGE_CM * bw))
    for i in range(bw):
        full = raw is not None and i < pos(raw)
        sc.text(y + 3, x + 2 + i, '█' if full else '·', color(dist_color(i / bw * RANGE_CM, lim)) if full
                else color('dim'))
    for key, mark in (('stop', 'S'), ('backup', 'R'), ('obst', 'O')):
        if lim.get(key):
            sc.text(y + 3, x + 2 + pos(lim[key]), mark, color('magenta', True))
    if med is not None:
        sc.text(y + 3, x + 2 + pos(med), '◆', color('cyan', True))
    sc.text(y + 4, x + 2, '0', color('dim'))
    sc.text(y + 4, x + 2 + bw - 4, f'{RANGE_CM:.0f}cm', color('dim'))
    legend = '  '.join(f'{m} {lim[k]:.0f}' for k, m in (('stop', 'S'), ('backup', 'R'), ('obst', 'O')) if lim.get(k))
    sc.text(y + 4, x + 5, legend + '  (para·retrocede·obstáculo)', color('magenta'))
    scan = node.scan
    if scan is None:
        sc.text(y + 6, x + 2, 'sin mensajes del ultrasonido', color('yellow'))
    else:
        rays = list(scan.ranges)
        cols = 7
        rows = [rays[i * cols:(i + 1) * cols] for i in range(len(rays) // cols)]
        names = ['arr', 'med', 'aba'][:len(rows)]
        for r, row in enumerate(reversed(rows)):      # la primera fila del lidar es la más baja
            sc.text(y + 6 + r, x + 2, names[r] if r < len(names) else '', color('dim'))
            for c, v in enumerate(reversed(row)):      # izquierda a la izquierda
                cm = 100 * v if scan.range_min <= v <= scan.range_max else None
                sc.text(y + 6 + r, x + 6 + c * 6, '  —  ' if cm is None else f'{cm:5.1f}',
                        color(dist_color(cm, lim, on=True)))
        sc.text(y + 9, x + 6, 'izq ←  21 rayos, cono ±15°, en cm  → der', color('dim'))
    draw_spark(sc, y + 11, x + 2, w - 2, node.dist_hist, 'historial', 'cm', 'cyan')


def draw_heading(sc, y, x, w, s, node):
    sc.box(y, x, 6, w, 'RUMBO')
    sc.text(y, x + w - 31, ' IMU integrada por rueda.py ', color('dim'))
    if not s:
        return
    head, target = s['heading'], s.get('target', 0.0)
    gw = w - 4
    span = 120.0
    pos = lambda a: max(0, min(gw - 1, int((span - max(-span, min(span, a))) / (2 * span) * (gw - 1))))
    for i in range(gw):
        sc.text(y + 2, x + 2 + i, '─', color('dim'))
    for a in (-90, 90):
        sc.text(y + 2, x + 2 + pos(a), '┊', color('dim'))
    sc.text(y + 2, x + 2 + pos(0), '┼', color('dim'))
    sc.text(y + 2, x + 2 + pos(target), '◆', color('magenta', True))
    sc.text(y + 2, x + 2 + pos(head), '▲', color('yellow', True))
    sc.text(y + 3, x + 2, 'izq', color('dim'))
    sc.text(y + 3, x + 2 + pos(90) - 1, '+90', color('dim'))
    sc.text(y + 3, x + 2 + pos(0), '0', color('dim'))
    sc.text(y + 3, x + 2 + pos(-90) - 1, '-90', color('dim'))
    sc.text(y + 3, x + 2 + gw - 3, 'der', color('dim'))
    err = wrap(head - target)
    sc.text(y + 1, x + 2, f'▲ ahora {head:+6.1f}°', color('yellow', True))
    sc.text(y + 1, x + 20, f'◆ objetivo {target:+.0f}°', color('magenta', True))
    sc.text(y + 1, x + 38, f'error {err:+.1f}°',
            color('green' if abs(err) < 3 else 'yellow' if abs(err) < 15 else 'red', True))
    draw_spark(sc, y + 4, x + 2, w - 2, node.head_hist, 'historial', '°', 'yellow')


def knee_arrow(deg):
    # Tibia: 0° = abajo; avanza con ángulos negativos. Flecha en pantalla con x adelante.
    a = math.radians(deg) - math.pi / 2
    k = int(round(math.atan2(-math.cos(a + math.pi / 2), math.sin(a + math.pi / 2)) / (math.pi / 4))) % 8
    return ARROWS[k]


def draw_knees(sc, y, x, w, s):
    sc.box(y, x, 8, w, 'RODILLAS')
    sc.text(y, x + w - 28, ' /joint_states + rueda.py ', color('dim'))
    if not s:
        return
    meas = s.get('meas_deg') or {}
    eff, rev = s.get('effects') or {}, s.get('reverse_effects') or {}
    turn = s.get('turn')
    sc.text(y + 1, x + 2, 'tibia  ángulo  vueltas   ahora', color('dim'))
    for i, (key, side, pca) in enumerate(KNEES):
        row = y + 2 + 2 * i
        active = turn and str(turn['pca']) == key
        deg = meas.get(pca, 0.0)
        sc.text(row, x + 2, f'{side} {pca}', color('cyan' if active else 'dim', True))
        sc.text(row, x + 12, knee_arrow(deg), color('yellow', True))
        sc.text(row, x + 14, f'{wrap(-deg):+5.0f}°', color('dim'))
        sc.text(row, x + 21, f'{-deg / 360:6.1f}', color('dim'))
        if active:
            fwd = turn['dir'] > 0
            sc.text(row, x + 30, ' ▶ ADELANTE ' if fwd else ' ◀ ATRÁS ', color('on_green' if fwd else 'on_yellow', True))
        else:
            sc.text(row, x + 30, ' quieta', color('dim'))
        sc.text(row + 1, x + 4, 'gira el robot:', color('dim'))
        for j, (label, val) in enumerate((('adel', eff.get(key)), ('atrás', rev.get(key)))):
            col = x + 19 + 20 * j
            if val is None:
                sc.text(row + 1, col, f'{label}  ? ', color('dim'))
                continue
            c = 'green' if val > 0 else 'blue'
            sc.text(row + 1, col, f'{label}{val:+5.1f}°', color(c, True))
            sc.text(row + 1, col + 12, ('◂' if val > 0 else '▸') * min(6, max(1, int(abs(val) * 1.5))), color(c))
    sc.text(y + 6, x + 2, f'avance neto {s.get("net", 0):+d} v   ◂ izq ▸ der: giro aprendido por vuelta',
            color('dim'))


CUBE_LO, CUBE_HI = 200.0, 260.0     # escala de las barras del cubo (mm)


def draw_cube(sc, y, x, w, cube):
    """Sólo la postura de ahora: si cabe en el cubo y cuánto le sobra o falta en cada eje."""
    sc.box(y, x, 5, w, 'CUBO 250 mm · ahora')
    sc.text(y, x + w - 40, ' cubo_sim: mallas CAD + /joint_states ', color('dim'))
    if not cube or not cube.get('now'):
        sc.text(y + 1, x + 2, 'sin /eltronico_cubo/state (cubo_sim no lanzado)', color('yellow'))
        return
    side, size = cube['side_mm'], cube['now']['size']
    bw = max(10, min(w - 40, 60))
    pos = lambda mm: max(0, min(bw - 1, int((mm - CUBE_LO) / (CUBE_HI - CUBE_LO) * (bw - 1))))
    for i, axis in enumerate('XYZ'):
        row = y + 1 + i
        cur = size[i]
        col = 'red' if cur > side else 'yellow' if cur > side - 5 else 'green'
        sc.text(row, x + 2, f'{axis} {cur:5.1f}', color(col, True))
        for k in range(bw):
            sc.text(row, x + 10 + k, '█' if k <= pos(cur) else '·', color(col) if k <= pos(cur) else color('dim'))
        sc.text(row, x + 10 + pos(side), '│', color('magenta', True))
        sc.text(row, x + 12 + bw, f'{side - cur:+6.1f} mm', color(col))
    ok = cube['now']['fits']
    sc.text(y + 2, x + w - 12, ' CABE ' if ok else ' FUERA ', color('on_green' if ok else 'on_red', True))


HELP = [
    ('TECLAS', 'como el mando IR (publican /ir/evento): 1 teleop · 3 andar · 2 caminar de pie · 7 escalón · 5 aproximación · 9 esquivar · 0 y espacio subida'),
    ('', 'espacio/p = PLAY (parar) · flechas o 2/8/4/6 en teleop · sólo con modos_sim lanzado'),
    ('ULTRASONIDO', ''),
    ('  ahora █', '/eltronico/ultrasonido (gpu_lidar 7×3 en Gazebo, el HC-SR04): el rayo más corto.'),
    ('  decide ◆', 'rueda.py: mediana de la pausa de 0,8 s tras cada vuelta; es lo que usa esquivar.'),
    ('  MIRAR', 'antes de esquivar gira 30° y vuelve a medir: pared (escalón) ≈ 1,04×; tubo > 1,25× o sin eco.'),
    ('  S R O', 'nodo_andar: S para, R retroceder_hasta, O distancia_obstaculo (cm).'),
    ('  rayos', 'los 21 rayos del cono ±15°; rojo < R, amarillo < O, verde más lejos, gris sin eco.'),
    ('CUBO', 'cubo_sim: caja del CAD (mallas visuales) en el marco de la base con los ángulos de /joint_states;'),
    ('', '█ postura de ahora, │ 250 mm, a la derecha lo que sobra (+) o falta (−). Conservador (caja alineada).'),
    ('RUMBO', ''),
    ('  ▲ ahora', 'rueda.py integra el giróscopo de /eltronico/imu (vertical del acelerómetro); 0 = al empezar.'),
    ('  ◆ objetivo', 'rueda.py/esquivar: 0 avanzando, ±ángulo al girar y rodear, 0 al volver.'),
    ('RODILLAS', ''),
    ('  ángulo', '/joint_states: knee_left = PCA3, knee_right = PCA2; la flecha es la tibia.'),
    ('  ahora', 'vuelta que manda rueda.py (una sola rodilla cada vez).'),
    ('  gira el robot', 'rueda.py: rumbo después − antes de cada vuelta (media móvil), adelante y atrás aparte.'),
    ('  avance neto', 'vueltas adelante − atrás desde que empezó a girar (para no meterse en el obstáculo).'),
    ('', ''),
    ('Ninguno usa posiciones de Gazebo: el robot sólo sabe lo que miden sus sensores.', ''),
]


def draw_help(sc, y, w):
    sc.box(y, 0, len(HELP) + 2, w - 1, 'DE DÓNDE SALE CADA VALOR  (h cierra)')
    for i, (key, text) in enumerate(HELP):
        sc.text(y + 1 + i, 2, key, color('yellow') if key.startswith('  ') else color('cyan', True))
        sc.text(y + 1 + i, 18, text, color('dim') if text else 0)


def draw(win, node):
    sc = Screen(win)
    win.erase()
    h, w = win.getmaxyx()
    s = node.state
    draw_header(sc, s, node, w)
    if s and s.get('sim_mode'):
        draw_modes(sc, 1, s, node)
        draw_mode_line(sc, 2, s, w)
    else:
        draw_phases(sc, 2, s)
    left = min(50, w // 2)
    right = w - left - 1
    if node.help:
        draw_help(sc, 4, w)
    else:
        draw_ultra(sc, 4, 0, left, s, node)
        draw_heading(sc, 4, left, right, s, node)
        draw_knees(sc, 10, left, right, s)
        draw_cube(sc, 18, 0, w - 1, node.cube)
    if node.sent and not node.remote():
        sc.text(h - 2, 1, f'tecla {node.sent[0]}: {node.sent[1]}', color('yellow'))
    if s:
        sc.text(h - 1, 1, s.get('detail', '')[:w - 3], color('dim'))
    else:
        sc.text(h - 1, 1, 'Esperando /eltronico_andar/state: ¿está lanzado marcha:=andar en este ROS_DOMAIN_ID?',
                color('yellow'))
    win.refresh()


def main():
    rclpy.init()
    node = Panel()

    def loop(win):
        curses.curs_set(0)
        init_colors()
        win.timeout(100)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            draw(win, node)
            key = win.getch()
            if key in (ord('q'), ord('Q')):
                break
            if key in (ord('h'), ord('H')):
                node.help = not node.help
            elif key in KEY_BUTTON:
                node.press(KEY_BUTTON[key])
    try:
        curses.wrapper(loop)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
