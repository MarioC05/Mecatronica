"""Nodo /eltronico_modos: una sola simulación (robot, tubo, escalón) y modos que se cambian en marcha
con el mando IR, como en el robot real: escucha /ir/evento (JSON de eltronico_ir) y el panel publica
lo mismo con el teclado.

  PLAY / 5   QUIETO (parar)          1  TELEOP: 2 adelante, 8 atrás, 4 izquierda, 6 derecha
  3          ANDAR recto con IMU      9  ANDAR + ESQUIVAR
  0 y PLAY   SUBIDA (estando QUIETO, como el 0 + PLAY del robot real)
"""
import json
import math
from pathlib import Path

import rclpy
from std_msgs.msg import String

from eltronico_sim.nodo_andar import AndarNode, advance_targets
from eltronico_sim.rueda import KNEES

DATA_DIR = Path(__file__).resolve().parent / 'data'
MODE_BUTTONS = {'BTN_1': 'TELEOP', 'BTN_3': 'ANDAR', 'BTN_9': 'ESQUIVAR'}
STOP_BUTTONS = ('BTN_PLAY', 'BTN_5')
TELEOP_BUTTONS = {'BTN_2': 'adelante', 'BTN_8': 'atras', 'BTN_4': 'izquierda', 'BTN_6': 'derecha'}
GAIT_MODE = {'TELEOP': 'pasos_adelante', 'ANDAR': 'pasos_adelante', 'ESQUIVAR': 'esquivar'}
TELEOP_QUEUE = 3
# Sin efectos aprendidos: PCA2 (rodilla der.) adelante gira a la izquierda (+), como STEER_PLUS de rueda.py.
TURN_DEFAULT = {1: (2, 1), -1: (3, 1)}


def load_checkpoints(name='subida_escalon.json'):
    """Checkpoints de la pestaña GRABAR del robot: {canal: grados respecto al cero}."""
    data = json.loads((DATA_DIR / name).read_text(encoding='utf-8'))
    return [{int(c): float(v) for c, v in cp.items()} for cp in data['checkpoints']]


class ClimbReplay:
    """Recorre los checkpoints a velocidad máxima speed_deg_s (todas las articulaciones llegan a la vez,
    perfil coseno). Cada canal se alinea con la vuelta más cercana a donde está (las rodillas acumulan
    vueltas andando). Pasa al siguiente cuando llega (tol) o tras `wait_s` extra."""

    def __init__(self, checkpoints, angles, now, speed_deg_s=40.0, tol_deg=6.0, wait_s=3.0):
        first = checkpoints[0]
        offset = {c: 360.0 * round((angles[c] - first[c]) / 360.0) for c in first}
        self.goals = [{c: cp[c] + offset[c] for c in cp} for cp in checkpoints]
        self.speed, self.tol, self.wait = speed_deg_s, tol_deg, wait_s
        self.index = -1
        self.done = False
        self._next(dict(angles), now)

    def _next(self, start, now):
        self.index += 1
        self.start, self.t0 = start, now
        goal = self.goals[self.index]
        self.duration = max(0.5, max(abs(goal[c] - start[c]) for c in goal) / self.speed)

    def update(self, angles, now):
        goal = self.goals[self.index]
        u = min(1.0, (now - self.t0) / self.duration)
        k = 0.5 - 0.5 * math.cos(math.pi * u)
        targets = {c: self.start[c] + k * (goal[c] - self.start[c]) for c in goal}
        arrived = all(abs(angles[c] - goal[c]) <= self.tol for c in goal)
        if u >= 1.0 and (arrived or now - self.t0 > self.duration + self.wait):
            if self.index + 1 < len(self.goals):
                self._next(dict(goal), now)
            else:
                self.done = True
        return targets

    def error(self, angles):
        goal = self.goals[self.index]
        return max(abs(angles[c] - goal[c]) for c in goal)


class ModeMachine:
    """Qué hace cada botón. make_gait(mode) crea un SimWheelGait; sin ROS para poder probarlo."""

    def __init__(self, make_gait, checkpoints):
        self.make_gait = make_gait
        self.checkpoints = checkpoints
        self.mode = 'QUIETO'
        self.gait = make_gait('pasos_adelante')
        self.climb = None
        self.climb_ready = False
        self.pending = None            # cambio de modo pedido; se aplica en el siguiente tick
        self.trace = []
        self.last_order = None

    def note(self, text):
        self.trace = (self.trace + [text])[-6:]

    def button(self, event):
        name = event.get('boton')
        known = event.get('reconocido') is True and isinstance(name, str)
        label = name.replace('BTN_', '') if known else '?'
        if not known:
            return self.note('? | desconocido')
        if event.get('repeticion') is True:
            return None                # como el servidor real: las repeticiones no cuentan
        if name in STOP_BUTTONS:
            if self.mode != 'QUIETO':
                self.pending = 'QUIETO'
                return self.note(f'{label} | parar')
            if self.climb_ready and name == 'BTN_PLAY':
                self.climb_ready = False
                self.pending = 'SUBIDA'
                return self.note(f'{label} | subida')
            return self.note(f'{label} | ya quieto' + ('' if name != 'BTN_PLAY' else ' (0 antes para subir)'))
        if name == 'BTN_0':
            if self.mode != 'QUIETO':
                return self.note('0 | para antes (PLAY)')
            self.climb_ready = True
            return self.note('0 | PLAY para subir')
        if name in MODE_BUTTONS:
            self.climb_ready = False
            self.pending = MODE_BUTTONS[name]
            return self.note(f'{label} | {self.pending}')
        if name in TELEOP_BUTTONS:
            if self.mode != 'TELEOP':
                return self.note(f'{label} | sólo en TELEOP (1)')
            if len(self.gait.queue) >= TELEOP_QUEUE:
                return self.note(f'{label} | cola llena')
            self.gait.queue.append(self.teleop_move(TELEOP_BUTTONS[name]))
            self.last_order = TELEOP_BUTTONS[name]
            return self.note(f'{label} | {self.last_order}')
        return self.note(f'{label} | sin acción')

    def teleop_move(self, order):
        g = self.gait
        queued = [c for c, _ in g.queue]
        last = queued[-1] if queued else g.last_knee if g.turn is None else g.turn['channel']
        if order in ('adelante', 'atras'):
            direction = 1 if order == 'adelante' else -1
            allowed = KNEES if direction > 0 else [c for c in KNEES if c in g.REVERSE_KNEES]
            pick = [c for c in allowed if c != last] or list(allowed)
            return pick[0], direction
        sign = 1 if order == 'izquierda' else -1
        options = [(c, 1) for c in KNEES] + [(c, -1) for c in KNEES if c in g.REVERSE_KNEES]
        known = [(o, g.primitive_effect(*o)) for o in options]
        good = [(o, e) for o, e in known if e is not None and e * sign > 0.5]
        if not good:
            return TURN_DEFAULT[sign]
        # Prefiere hacia delante y, entre esas, la que más gira.
        return max(good, key=lambda oe: (oe[0][1] > 0, abs(oe[1])))[0]

    def enter(self, mode, angles, now, climb_speed):
        """Aplica el cambio: para lo que hubiera y arranca el modo nuevo desde donde está."""
        self.mode, self.climb, self.last_order = mode, None, None
        if mode == 'SUBIDA':
            self.gait = self.make_gait('pasos_adelante')
            self.climb = ClimbReplay(self.checkpoints, angles, now, climb_speed)
            return
        self.gait = self.make_gait(GAIT_MODE.get(mode, 'pasos_adelante'))
        if mode in GAIT_MODE:
            self.gait.start(dict(angles), now, walk=True)
            if mode == 'TELEOP':
                self.gait.queue = []   # sin aprender: sólo lo que se pida (aprende con las vueltas pedidas)

    def wants_update(self):
        """En TELEOP sólo se llama a rueda.py en CAL o con una vuelta pedida (si no, elegiría una)."""
        g = self.gait
        if self.mode in ('ANDAR', 'ESQUIVAR'):
            return g.phase is not None
        if self.mode == 'TELEOP':
            return g.phase == 'CAL' or (g.phase == 'STEP' and (g.turn is not None or bool(g.queue)))
        return False


class ModesNode(AndarNode):
    def __init__(self):
        super().__init__('eltronico_modos')
        self.climb_speed = float(self.declare_parameter('velocidad_subida', 40.0).value)
        self.machine = ModeMachine(self.make_gait, load_checkpoints())
        self.gait = self.machine.gait
        self.status = 'QUIETO'
        self.create_subscription(String, '/ir/evento', self._ir, 10)
        self.get_logger().info('Modos: 1 TELEOP · 3 ANDAR · 9 ESQUIVAR · 0+PLAY SUBIDA · PLAY parar')

    def _ir(self, msg):
        try:
            event = json.loads(msg.data)
            if isinstance(event, dict):
                self.machine.button(event)
        except ValueError as exc:
            self.get_logger().warn(f'Evento IR inválido: {exc}')

    def _tick(self):
        now = self._now()
        if self.measured is None or now <= 0.0:
            return
        m = self.machine
        if self.targets is None:
            self.targets = dict(self.measured)
        if m.pending is not None:
            mode, m.pending = m.pending, None
            m.enter(mode, self.measured, now, self.climb_speed)
            self.gait = m.gait
            self.targets = dict(self.measured)    # quieto donde está antes de empezar
            self.status = 'QUIETO' if mode == 'QUIETO' else 'ANDANDO'
            self.get_logger().info(f'Modo {mode}')
        dt = 0.0 if self.last_t is None else min(0.1, now - self.last_t)
        self.last_t = now
        fresh = self.distance_t is not None and now - self.distance_t < 0.5
        self.gait.distance = self.distance_cm if fresh else None
        if self.status == 'ANDANDO':
            try:
                if m.mode == 'SUBIDA':
                    self.targets.update(m.climb.update(self.measured, now))
                    if m.climb.done:
                        self.status = 'TERMINADO'
                elif m.wants_update():
                    commands = self.gait.update(dict(self.measured), self.imu, now)
                    self.targets = advance_targets(self.targets, self.measured, commands, dt, self.leash)
                    if self.gait.phase is None:
                        self.status = 'TERMINADO'
                        self.get_logger().info(self.gait.detail)
            except ValueError as exc:
                self.status = 'PARADO'
                self.targets = dict(self.measured)
                self.get_logger().warn(str(exc))
        self._publish()
        self.count += 1
        if self.count % 10 == 0:
            self._report(now)

    def _row(self, now):
        row = super()._row(now)
        m = self.machine
        row.update(mode=GAIT_MODE.get(m.mode, row['mode']), sim_mode=m.mode, ir_trace=m.trace,
                   climb_ready=m.climb_ready, teleop={'queue': len(self.gait.queue), 'order': m.last_order})
        if m.climb is not None:
            row['climb'] = {'step': m.climb.index + 1, 'total': len(m.climb.goals),
                            'error': round(m.climb.error(self.measured), 1), 'done': m.climb.done}
            row['detail'] = (f'SUBIDA: checkpoint {m.climb.index + 1}/{len(m.climb.goals)}, '
                             f'falta {row["climb"]["error"]:.0f}°' if not m.climb.done else 'SUBIDA: terminada')
        elif m.mode == 'QUIETO':
            row['detail'] = 'QUIETO: 1 teleop · 3 andar · 9 esquivar · 0 y PLAY subida'
        elif m.mode == 'TELEOP' and self.gait.phase == 'STEP' and self.gait.turn is None and not self.gait.queue:
            row['detail'] = f'TELEOP: esperando orden (2 ↑ 8 ↓ 4 ← 6 →) | rumbo {self.gait.heading:+.1f}°'
        return row


def main():
    rclpy.init()
    node = ModesNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
