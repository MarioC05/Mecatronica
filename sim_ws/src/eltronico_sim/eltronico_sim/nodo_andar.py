"""Nodo /eltronico_andar: la pestaña ANDAR del robot real (rueda.py, WheelGait) en Gazebo.

rueda.py da mandos de velocidad normalizados por canal PCA; aquí se integran en consignas de
posición para forward_position_controller. Canales como en el robot (config/posicion.yaml de la Pi):
PCA0 cadera der., PCA1 cadera izq., PCA2 rodilla der., PCA3 rodilla izq.
"""
import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Float64MultiArray, String

from eltronico_sim.rueda import KNEES, MODES, WheelGait

JOINTS = ['hip_left', 'knee_left', 'hip_right', 'knee_right']
CHANNEL_JOINT = {0: 'hip_right', 1: 'hip_left', 2: 'knee_right', 3: 'knee_left'}
CMD_TO_DEG_S = 1.0 / WheelGait.RAD_S_TO_CMD * 180.0 / math.pi   # mando 1 = 120 rpm motor = 240 °/s


class SimWheelGait(WheelGait):
    """WheelGait con cambios para el simulador (rueda.py queda como en el robot):
    - esquivar detecta el obstáculo también andando (rueda.py sólo mira la lectura inicial);
    - muy cerca, retrocede antes de girar; antes de esquivar mira de lado (tubo o escalón) y, si al
      enderezar vuelve a ver el tubo, rodea más;
    - qué rodillas pueden dar vueltas atrás y el máximo de vueltas son parámetros."""

    BACKUP_CM = 20.0   # más cerca: retrocede antes de girar (si no, las patas tocan el obstáculo)
    BACKUP_MAX_TURNS = 15   # tope de vueltas atrás (algo detrás o sin eco): gira igualmente
    # Vistazo de lado para distinguir tubo (estrecho) de escalón (pared): girado GLANCE_DEG, la pared
    # se ve en el borde del cono ±15° a d/cos15° ≈ 1,04·d; el tubo sale del cono y se ve lo de detrás
    # (tubo pegado al escalón a 20-25 cm: ≥ 1,45·d) o nada.
    GLANCE_DEG = 30.0
    NARROW_RATIO = 1.25
    REAVOID_TURNS = 15      # si al enderezar vuelve a ver el tubo: vueltas extra de rodeo
    MAX_REAVOID = 3

    MAX_STALLS = 3          # atascos seguidos antes de parar
    OUTLIER_DEG = 6.0       # una vuelta que gira esto más que lo aprendido: resbalón/enganche, no se aprende

    def step_update(self, angles, now):
        """Como rueda.py, pero sin aprender de una vuelta anómala (en Gazebo una vuelta giró 33° de golpe
        y la media pasó a +18,6°: después casi no usaba esa rodilla). El rumbo sí lo cuenta."""
        turn = self.turn
        before = (dict(self.effects), dict(self.reverse_effects), self.turns)
        try:
            out = super().step_update(angles, now)
        except ValueError as exc:
            # Rodilla atascada (19/12: el cuerpo se ladeó y la tibia empujaba el suelo): primero una
            # vuelta de la otra rodilla, que suele enderezarlo, y luego se reintenta. Sólo para si se repite.
            if 'no avanza' not in str(exc) or self.turn is None:
                raise
            self.stalls = getattr(self, 'stalls', 0) + 1
            if self.stalls > self.MAX_STALLS:
                raise ValueError(f'{exc} ({self.MAX_STALLS} atascos seguidos)') from exc
            c, d = self.turn['channel'], self.turn['direction']
            other = KNEES[0] if c == KNEES[1] else KNEES[1]
            self.queue[0:0] = [(other, 1), (c, d)]
            self.turn = None
            self.detail = (f'ATASCO {self.stalls}/{self.MAX_STALLS}: PCA{c} no avanza; '
                           f'una vuelta de PCA{other} y se reintenta')
            return {}
        if turn is not None and self.turns == before[2] + 1:
            self.stalls = 0
            table, old_table = ((self.effects, before[0]) if turn['direction'] > 0
                                else (self.reverse_effects, before[1]))
            c = turn['channel']
            old = old_table[c]
            change = self.heading - turn['heading']
            if old is not None and abs(change - old) > self.OUTLIER_DEG:
                table[c] = old
                self.outliers = getattr(self, 'outliers', 0) + 1
                self.detail += f' | anómala ({change:+.0f}°), no se aprende'
        return out

    def spins_in_place(self, sign):
        """¿Puede girar hacia `sign` sin avanzar? Hace falta una vuelta adelante y otra atrás que giren
        hacia ese lado (se compensan). Sin efectos aprendidos: se supone que sí."""
        known = {(c, d): self.primitive_effect(c, d) for c in KNEES for d in (1, -1)
                 if d > 0 or c in self.REVERSE_KNEES}
        if any(e is None for e in known.values()):
            return True
        turns = lambda d: any(e * sign > 0.5 for (c, dd), e in known.items() if dd == d)
        return turns(1) and turns(-1)

    def pick_side(self, a):
        """Lado preferido, salvo que hacia él sólo pueda girar avanzando (se metería en el tubo)."""
        side = a['side'] or (1 if a['prefer'] != 'derecha' else -1)
        if not self.spins_in_place(side) and self.spins_in_place(-side):
            side = -side
            a['side_changed'] = True
        a['side'] = side
        return side

    def _check(self, a, next_state, turn_target, sign):
        """Antes de girar o de dar por bueno el escalón: mirar de lado (hacia donde gire sin avanzar)."""
        # El lado del rodeo ya elegido siempre gira en el sitio: sólo cambia en el primer vistazo.
        if not self.spins_in_place(sign) and self.spins_in_place(-sign):
            sign = -sign
        a['check'] = {'base': self.dist, 'glance': None, 'result': None, 'sign': sign}
        a['next_state'], a['turn_target'] = next_state, turn_target
        if self.dist is not None and self.dist < self.BACKUP_CM and not a.get('backed_up'):
            a['backed_up'], a['back'] = True, 0
            a['state'], self.target = 'RETROCEDER', 0.0
        else:
            a['state'], self.target = 'COMPROBAR', sign * self.GLANCE_DEG
        self.net = 0

    def avoid_decide(self):
        a = self.avoid
        if a['state'] == 'RETROCEDER':
            a['back'] = a.get('back', 0) + 1
            if self.dist is None or self.dist >= self.BACKUP_CM or a['back'] > self.BACKUP_MAX_TURNS:
                a['check']['base'] = self.dist
                a['state'], self.target, self.net = 'COMPROBAR', a['check']['sign'] * self.GLANCE_DEG, 0
            return True
        if a['state'] == 'COMPROBAR':
            if abs(self.heading - self.target) > self.AIM_TOL_DEG:
                return True
            c = a['check']
            c['glance'] = self.dist
            base = c['base'] or 0.0
            narrow = self.dist is None or self.dist > base * self.NARROW_RATIO
            c['result'] = 'tubo' if narrow else 'escalón'
            if narrow:
                if a['next_state'] == 'GIRAR':
                    a['turn_target'] = self.pick_side(a) * a['angle']
                a['state'], self.target, self.net = a['next_state'], a['turn_target'], 0
            else:
                # Pared: es el escalón. Enderezar (VOLVER) y acercarse hasta STOP_CM.
                a['wall'] = True
                a['state'], self.target, self.net = 'VOLVER', 0.0, 0
            return True
        seen = self.dist is not None and self.dist < self.OBST_CM and not a.get('wall')
        if a['state'] == 'APROXIMAR' and a['left'] is None:
            first = a['initial'] if a['initial'] is not None else self.dist
            if first is not None and first < self.OBST_CM:
                if a['prefer'] == 'auto':
                    self._check(a, 'MIRAR_IZQ', self.SCAN_DEG, 1)
                else:
                    a['side'] = 1 if a['prefer'] == 'izquierda' else -1
                    a['left'] = a['right'] = 0.0
                    self._check(a, 'GIRAR', a['side'] * a['angle'], a['side'])
                return True
        if a['state'] == 'FINAL' and seen:
            if a['side'] == 0:
                # Primer obstáculo al acercarse: ¿tubo o escalón?
                a['initial'], a['state'] = self.dist, 'APROXIMAR'
                return self.avoid_decide()
            # Ya rodeó y vuelve a ver algo cerca: o el tubo otra vez, o el escalón.
            a['reavoid'] = a.get('reavoid', 0) + 1
            if a['reavoid'] > self.MAX_REAVOID:
                raise ValueError(f'Esquivar: sigue viendo el tubo tras {self.MAX_REAVOID} rodeos; parado.')
            a['backed_up'] = False
            a['pass_turns'] = self.REAVOID_TURNS
            self._check(a, 'GIRAR', a['side'] * a['angle'], a['side'])
            return True
        return super().avoid_decide()

    def choose_knee(self, allow_reverse=False):
        """Al girar, primero lo que deja el avance neto en 0 (adelante una, atrás la otra: gira en el
        sitio sin meterse en el obstáculo); entre esas, la que más acerca el rumbo."""
        if self.avoid is not None and self.avoid['state'] == 'RETROCEDER':
            # Atrás recto: la rodilla cuya vuelta atrás deja el rumbo más cerca; casi recto, alternar.
            error = self.heading - self.target
            options = [(c, -1) for c in KNEES if c in self.REVERSE_KNEES]
            if abs(error) <= self.STEP_DEADBAND_DEG or any(e is None for e in self.effects.values()):
                pick = [o for o in options if o[0] != self.last_knee]
                return (pick or options)[0]
            return min(options, key=lambda o: abs(error + self.primitive_effect(*o)))
        if not allow_reverse or any(e is None for e in self.effects.values()) or not self.imu_ok:
            return super().choose_knee(allow_reverse)
        error = self.heading - self.target
        options = [(c, 1) for c in KNEES] + [(c, -1) for c in KNEES if c in self.REVERSE_KNEES]
        known = {o: self.primitive_effect(*o) for o in options}
        improving = [o for o in options if abs(error + known[o]) < abs(error) - 0.5]
        if not improving:
            return super().choose_knee(allow_reverse)
        return min(improving, key=lambda o: (abs(self.net + o[1]), abs(error + known[o])))


def advance_targets(targets, measured, commands, dt, leash_deg):
    """Integra los mandos de velocidad en consignas (°). Un canal sin mando se queda donde está;
    la consigna no se separa más de leash_deg de la medida (el servo real no adelanta a su motor)."""
    out = dict(targets)
    for channel, cmd in commands.items():
        goal = out[channel] + cmd * CMD_TO_DEG_S * dt
        out[channel] = max(measured[channel] - leash_deg, min(measured[channel] + leash_deg, goal))
    return out


class AndarNode(Node):
    def __init__(self, name='eltronico_andar'):
        super().__init__(name)
        p = self.declare_parameter
        self.mode = p('modo', 'pasos_adelante').value
        self.speed = float(p('velocidad', 2.0).value)
        self.side = p('lado', 'izquierda').value
        # En Gazebo avanza ~0,65 cm por vuelta (el real ~2): más vueltas de rodeo.
        self.pass_turns = int(p('vueltas_rodeo', 40).value)
        self.avoid_angle = float(p('angulo_giro', 90.0).value)
        self.imu_steer = bool(p('rumbo_imu', True).value)
        self.invert = bool(p('invertir', False).value)
        self.leash = float(p('margen_deg', 15.0).value)
        self.front = math.radians(float(p('front_deg', 90.0).value))
        self.reverse = tuple(int(c) for c in p('rodillas_atras', [2, 3]).value)
        self.max_turns = int(p('max_vueltas', 800).value)
        self.obstacle_cm = float(p('distancia_obstaculo', 25.0).value)
        self.backup_cm = float(p('retroceder_hasta', 20.0).value)
        self.backup_turns = int(p('max_vueltas_atras', 15).value)
        self.reavoid_turns = int(p('vueltas_rodeo_extra', 15).value)
        self.log_file = p('log_file', '').value
        if self.mode not in MODES:
            raise ValueError(f'modo debe ser uno de {list(MODES)}')
        self.gait = self.make_gait(self.mode)
        self.measured = None
        self.imu = None
        self.distance_cm = None
        self.distance_t = None
        self.odom = None
        self.targets = None
        self.status = 'ESPERANDO'
        self.last_t = None
        self.count = 0
        self.log = open(self.log_file, 'a', encoding='utf-8') if self.log_file else None
        self.create_subscription(JointState, '/joint_states', self._joints, 20)
        self.create_subscription(Imu, '/eltronico/imu', self._imu, 50)
        self.create_subscription(LaserScan, '/eltronico/ultrasonido', self._scan, 10)
        self.create_subscription(Odometry, '/eltronico/odom', self._odom, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)
        self.state_pub = self.create_publisher(String, '/eltronico_andar/state', 10)
        self.create_timer(0.02, self._tick)
        self.get_logger().info(f'Andar: modo {self.mode} ({MODES[self.mode]["title"]})')

    def make_gait(self, mode):
        gait = SimWheelGait()
        gait.REVERSE_KNEES = self.reverse
        gait.AVOID_MAX_TURNS = self.max_turns
        gait.OBST_CM = self.obstacle_cm
        gait.BACKUP_CM = self.backup_cm
        gait.BACKUP_MAX_TURNS = self.backup_turns
        gait.REAVOID_TURNS = self.reavoid_turns
        gait.set_mode(mode)
        gait.speed = self.speed
        gait.imu_steer, gait.invert = self.imu_steer, self.invert
        gait.avoid_side, gait.avoid_pass, gait.avoid_angle = self.side, self.pass_turns, self.avoid_angle
        return gait

    def _joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(name in pos for name in JOINTS):
            self.measured = {c: math.degrees(pos[j]) for c, j in CHANNEL_JOINT.items()}

    def _imu(self, msg):
        g, a = msg.angular_velocity, msg.linear_acceleration
        self.imu = {'gyro': tuple(math.degrees(v) for v in (g.x, g.y, g.z)), 'accel': (a.x, a.y, a.z)}

    def _scan(self, msg):
        valid = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max]
        self.distance_cm = 100.0 * min(valid) if valid else None
        self.distance_t = self._now()

    def _odom(self, msg):
        self.odom = msg.pose.pose

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self):
        q = {j: math.radians(self.targets[c]) for c, j in CHANNEL_JOINT.items()}
        self.pub.publish(Float64MultiArray(data=[q[j] for j in JOINTS] + [self.front]))

    def _tick(self):
        now = self._now()
        if self.measured is None or now <= 0.0:
            return
        if self.targets is None:
            self.targets = dict(self.measured)
            self.gait.start(dict(self.measured), now, walk=True)
            self.status = 'ANDANDO'
        dt = 0.0 if self.last_t is None else min(0.1, now - self.last_t)
        self.last_t = now
        fresh = self.distance_t is not None and now - self.distance_t < 0.5
        self.gait.distance = self.distance_cm if fresh else None
        if self.status == 'ANDANDO':
            try:
                commands = self.gait.update(dict(self.measured), self.imu, now)
                self.targets = advance_targets(self.targets, self.measured, commands, dt, self.leash)
                if self.gait.phase is None:
                    self.status = 'TERMINADO'
                    self.get_logger().info(self.gait.detail)
            except ValueError as exc:
                # Como en el robot: la marcha para y los motores se quedan quietos.
                self.status = 'PARADO'
                self.targets = dict(self.measured)
                self.get_logger().warn(str(exc))
        self._publish()
        self.count += 1
        if self.count % 10 == 0:
            self._report(now)

    def _report(self, now):
        self._send(self._row(now))

    def _send(self, row):
        text = json.dumps(row, ensure_ascii=False, default=str)
        self.state_pub.publish(String(data=text))
        if self.log:
            self.log.write(text + '\n')
            self.log.flush()

    def _row(self, now):
        state = self.gait.state()
        row = {'t': round(now, 2), 'status': self.status, 'phase': state['phase'], 'detail': state['detail'],
               'heading': state['heading'], 'turns': state['turns'], 'effects': state['effects'],
               'avoid': state['avoid'], 'dist_cm': None if self.gait.distance is None else round(self.gait.distance, 1),
               'meas_deg': {f'PCA{c}': round(v, 1) for c, v in self.measured.items()},
               'raw_cm': None if self.distance_cm is None else round(self.distance_cm, 1),
               'median_cm': None if self.gait.dist is None else round(self.gait.dist, 1),
               'target': round(self.gait.target, 1), 'net': self.gait.net, 'mode': self.mode,
               'limits_cm': {'obst': self.gait.OBST_CM, 'backup': getattr(self.gait, 'BACKUP_CM', None),
                             'stop': self.gait.STOP_CM, 'min': self.gait.MIN_CM},
               'reverse_effects': {str(c): None if e is None else round(e, 1)
                                   for c, e in self.gait.reverse_effects.items()},
               'turn': None if self.gait.turn is None else {
                   'pca': self.gait.turn['channel'], 'dir': self.gait.turn['direction']}}
        if self.odom is not None:
            o, q = self.odom.position, self.odom.orientation
            row.update(x=round(o.x, 3), y=round(o.y, 3), z=round(o.z, 3),
                       yaw=round(math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                                         1 - 2 * (q.y * q.y + q.z * q.z))), 1),
                       pitch=round(math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))), 1),
                       roll=round(math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z),
                                                          1 - 2 * (q.x * q.x + q.y * q.y))), 1))
        return row


def main():
    rclpy.init()
    node = AndarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
