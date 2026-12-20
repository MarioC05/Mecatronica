"""Gemelo cinemático de los movimientos LIFECYCLE con el controlador real.

Ejecuta el código del servidor (eltronico_common: LegZero + WalkCycle) cada 20 ms contra
cuatro motores simulados y el microservo con su rampa, y registra cada postura con
cubo.Registro (caja de las mallas CAD y verificación del cubo de 250 mm).

Motores: 120 rpm a mando 1, retraso de primer orden (TAU_S) y el sentido medido en el robot
(orden + => el encoder baja en los cuatro canales). Orientaciones y mapa de servos: los de
servos.ini y posicion.yaml del robot. Opcional: picos del encoder cerca de 0/360° y huecos de
muestras (vistos en PCA2) y PCA0 sin obedecer el signo (visto el 13/12).

No modela suelo, escalón, peso ni par: la base está fija. Sirve para comprobar la secuencia,
la oscilación, la simetría y la envolvente; no demuestra que el robot suba físicamente.

    ros2 run eltronico_twin simular_subida --modo climb --salida /tmp/subida
"""
import argparse
import json
import math
from pathlib import Path
import random
from types import SimpleNamespace

from .cubo import Registro
from .geometry import Model

MOTOR_DEG_S = 720.0           # 120 rpm a mando 1 (FULL_SCALE_RPM del servidor)
TAU_S = .06
DT = .02
LOG_PERIOD = .05
GEAR = 3.0
# servos.ini [orientation] del robot (13/12/2026): (pwm, encoder)
ORIENTATIONS = {0: (-1, 1), 1: (1, -1), 2: (-1, 1), 3: (1, -1)}
# Canal PCA -> articulación del URDF. El URDF tiene *_left en -Y (lado derecho del robot),
# así que la pata real izquierda (servo2 cadera izq. = PCA1, servo4 rodilla izq. = PCA3) se
# dibuja en *_right, como hace gemelo_gazebo con swap_sides.
URDF_JOINT = {0: 'hip_left', 2: 'knee_left', 1: 'hip_right', 3: 'knee_right'}


# Motor "lento" (--retraso), ajustado a la oscilación real de PCA2 del 16/12 (diag_motor3):
# la orden actúa con retardo, el motor tarda más en frenar y las rpm medidas van con retraso.
LAG_DEAD_S = .06
LAG_TAU_S = .10
LAG_RPM_WINDOW_S = .08


# Pulso real (servidor, 16/12): neutro ± (25 µs de margen + 236 µs por unidad de mando). El servo
# no se mueve por debajo de unos 45 µs desde su neutro VERDADERO (zona muerta + carga).
PULSE_MARGIN_US = 25.0
PULSE_US_PER_UNIT = 236.0
SERVO_DEADZONE_US = 45.0


class Motor:
    def __init__(self, angle, rng, glitches=False, ignore_sign=False, lag=False, neutral_error_us=0.0):
        self.position = angle          # grados de motor, continuo
        self.velocity = 0.0
        self.lag = lag
        self.neutral_error_us = neutral_error_us   # neutro verdadero - neutro guardado (PCA0: ~+25 µs)
        self.queue = [0.0] * int(round(LAG_DEAD_S / DT)) if lag else []
        self.history = []
        self.rng = rng
        self.glitches = glitches
        self.ignore_sign = ignore_sign
        self.seen = 0.0
        self.reading = angle % 360

    def step(self, command, dt):
        if self.ignore_sign and command:
            command = abs(command)
        if self.neutral_error_us and command:
            pulse = math.copysign(PULSE_MARGIN_US + PULSE_US_PER_UNIT * abs(command), command)
            pulse -= self.neutral_error_us
            command = (0.0 if abs(pulse) < SERVO_DEADZONE_US
                       else math.copysign((abs(pulse) - SERVO_DEADZONE_US) / PULSE_US_PER_UNIT, pulse))
        if self.lag:
            self.queue.append(command)
            command = self.queue.pop(0)
        target = -MOTOR_DEG_S * command         # orden + => el encoder baja
        self.velocity += (target - self.velocity) * min(1.0, dt / (LAG_TAU_S if self.lag else TAU_S))
        self.position += self.velocity * dt
        self.history = (self.history + [self.velocity])[-max(1, int(round(LAG_RPM_WINDOW_S / DT))):]

    def read(self, now):
        angle = self.position % 360
        near_wrap = min(angle, 360 - angle) < 12
        # En el robot los picos salían con el motor en marcha (ruido del PWM), no en reposo.
        if self.glitches and near_wrap and abs(self.velocity) > 30 and self.rng.random() < .35:
            if self.rng.random() < .5:
                return self.reading, None, max(0.0, now - self.seen)   # hueco: sin rpm
            return (angle + self.rng.uniform(-70, 70)) % 360, self.velocity / 6 * 4, 0.0  # pico
        self.reading, self.seen = angle, now
        velocity = sum(self.history) / len(self.history) if self.lag and self.history else self.velocity
        return angle, velocity / 6, 0.0


class FeedbackAdapter:
    def __init__(self, motor):
        self.motor = motor

    def read(self, now):
        return self.motor.read(now)


# Ángulos de motor al empezar la prueba real del 13/12 (diag_estado.log, 16:33:13).
REAL_START_MOTOR_DEG = (122.0, 163.0, 219.0, 348.0)


def build(config, start_motor_deg=REAL_START_MOTOR_DEG, glitches=False, fault_pca0=False, seed=0, start_joint_deg=None,
          lag=False, neutral_error_pca0=0.0):
    from eltronico_common.leg_zero import LegZero
    from eltronico_common.servos_tui import Control
    from eltronico_common.walk_cycle import WalkCycle

    rng = random.Random(seed)
    motors = [Motor(a, rng, glitches, fault_pca0 and i == 0, lag, neutral_error_pca0 if i == 0 else 0.0)
              for i, a in enumerate(start_motor_deg)]
    feedback = [FeedbackAdapter(m) for m in motors]
    args = SimpleNamespace(channels=[0, 1, 2, 3], limit=1.0, uncalibrated_channels=[])
    ctrl = Control(SimpleNamespace(feedback=feedback), [1700, 1720, 1730, 1720], args)
    walk = WalkCycle(Path(config), [0, 1, 2, 3])
    zero = LegZero(ctrl, orientations=dict(ORIENTATIONS), walk=walk)
    zero.keyboard_command('save', 0.0)
    if not zero.reference_confirmed:
        raise RuntimeError('El gemelo no pudo fijar el cero.')
    for channel, angle in (start_joint_deg or {}).items():
        # Empezar en otra postura: se desplaza el cero (robot y estimación del servidor a la vez).
        zero.reference[channel] -= ORIENTATIONS[channel][1] * GEAR * angle
    micro = {'angle': 0.0}

    def front(angle, rate=20.0):
        step = rate * DT
        delta = angle - micro['angle']
        micro['angle'] += max(-step, min(step, delta))
        return abs(angle - micro['angle']) <= .5
    walk.front = front
    start = [m.position for m in motors]
    return SimpleNamespace(ctrl=ctrl, zero=zero, walk=walk, motors=motors, micro=micro, start=start)


def true_joint(sim, channel):
    """Ángulo articular REAL del motor simulado (el controlador solo ve su estimación)."""
    travel = sim.motors[channel].position - sim.start[channel] - sim.zero.reference[channel]
    return ORIENTATIONS[channel][1] * travel / GEAR


def pose_deg(sim):
    pose = {URDF_JOINT[c]: true_joint(sim, c) for c in range(4)}
    pose['front_pitch'] = sim.micro['angle'] / 180 * 90     # PCA4 0° extendida, 180° recogida
    return pose


def simulate(mode, out, config, urdf, speed=.3, advance_cycles=2, max_s=600.0, glitches=False,
             fault_pca0=False, seed=0, model=None, on_record=None, start_joint_deg=None, lag=False, replay=None, neutral_error_pca0=0.0):
    sim = build(config, glitches=glitches, fault_pca0=fault_pca0, seed=seed, start_joint_deg=start_joint_deg, lag=lag,
                neutral_error_pca0=neutral_error_pca0)
    if replay is not None:
        sim.walk.replay = replay
    sim.walk.set_speed(speed)
    out = Path(out)
    reg = Registro(out / 'registro.jsonl', urdf, model=model,
                   origen=f'simular_subida modo={mode} velocidad={speed} picos={glitches} '
                          f'fallo_pca0={fault_pca0} semilla={seed} inicio={start_joint_deg} retraso={lag} neutro_pca0={neutral_error_pca0}')
    now = 0.0
    sim.zero.start_walk(now, mode)
    last_log = -1.0
    last_sign = [0, 0, 0, 0]
    reversals = {}
    phases = []
    asym = {}
    peak = {}
    pressed_n = False
    worst_track = 0.0
    while now < max_s:
        now = round(now + DT, 6)
        sim.zero.tick(now, tui_alive=True, walk_alive=True)
        phase = sim.walk.phase()
        if phase and (not phases or phases[-1][0] != phase):
            phases.append([phase, now])
        if (sim.walk.waiting_next() and not pressed_n and 'ciclo' in sim.walk.detail
                and int(sim.walk.detail.split('ciclo ')[1].split()[0]) > advance_cycles):
            sim.walk.next_phase(now)          # la tecla N de la TUI
            pressed_n = True
        speeds = list(sim.ctrl.speeds) if sim.ctrl.armed else [0.0] * 4
        for i, motor in enumerate(sim.motors):
            motor.step(speeds[i], DT)
            sign = (speeds[i] > 0) - (speeds[i] < 0)
            if sign and last_sign[i] and sign != last_sign[i]:
                reversals[(phase, i)] = reversals.get((phase, i), 0) + 1
            if sign:
                last_sign[i] = sign
            peak[phase] = max(peak.get(phase, 0.0), abs(speeds[i]))
        if phase in ('LIFT_LEGS', 'LIFT_CLEAN'):
            hips = (true_joint(sim, 0), true_joint(sim, 1))
            knees = (true_joint(sim, 2), true_joint(sim, 3))
            asym[phase] = max(asym.get(phase, 0.0), abs(hips[0] - hips[1]), abs(knees[0] - knees[1]))
        if sim.zero.reference is not None:
            track_err = max(abs(sim.zero.joint_angle(c) - true_joint(sim, c)) for c in range(4))
            worst_track = max(worst_track, track_err)
        if now - last_log >= LOG_PERIOD - 1e-9 or not sim.ctrl.armed:
            last_log = now
            record = reg.postura(now, pose_deg(sim), fase=phase, detalle=sim.walk.detail,
                                 motor_deg=[round(m.position, 2) for m in sim.motors],
                                 mando=[round(s, 3) for s in speeds], micro_deg=round(sim.micro['angle'], 2))
            if on_record is not None:
                on_record(record)
        if not sim.ctrl.armed:
            break
    finished = sim.walk.done and not sim.ctrl.armed
    waypoints = max(1, len(sim.walk.waypoints))
    result = {
        'modo': mode, 'velocidad': speed, 'picos_encoder': glitches, 'fallo_pca0': fault_pca0,
        'completado': finished, 'mensaje_final': sim.ctrl.message, 'duracion_s': now,
        'fases': phases, 'pulsado_N': pressed_n,
        'inversiones': {f'{p}/PCA{c}': n for (p, c), n in sorted(reversals.items(), key=str)},
        'inversiones_por_waypoint_lift': round(sum(n for (p, _), n in reversals.items()
                                                   if p and p.startswith(('LIFT', 'IMITATE', 'REPLAY'))) / waypoints, 2),
        'asimetria_max_deg': {k: round(v, 2) for k, v in asym.items()},
        'mando_max': {str(k): round(v, 3) for k, v in peak.items()},
        'error_seguimiento_max_deg': round(worst_track, 2),
        'error_seguimiento_final_deg': (round(max(abs(sim.zero.joint_angle(c) - true_joint(sim, c))
                                                  for c in range(4)), 2)
                                        if sim.zero.reference is not None else None),
        'postura_final_deg': {k: round(v, 1) for k, v in pose_deg(sim).items()},
    }
    summary = reg.cerrar(simulacion=result)
    result['cubo'] = {k: summary[k] for k in ('posturas', 'tam_max_mm', 'posturas_fuera', 'cabe_siempre',
                                              'peor_postura')}
    result['limpia'] = bool(finished and summary['cabe_siempre']
                            and result['inversiones_por_waypoint_lift'] <= 1.0
                            and all(v <= 10 for v in asym.values()))
    (out / 'resultado.json').write_text(json.dumps(result, indent=1, ensure_ascii=False) + '\n')
    return result


def render(out, urdf, frames=8, model=None):
    """Hoja de vistas laterales de varias posturas del registro, con el cubo de 250 mm."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    import numpy as np
    from .cubo import leer, pose_rad
    from .geometry import transform_points

    header, poses, _ = leer(Path(out) / 'registro.jsonl')
    model = model or Model(urdf)
    picks = sorted({int(round(i)) for i in np.linspace(0, len(poses) - 1, frames)})
    fig, axes = plt.subplots(2, len(picks), figsize=(3.2 * len(picks), 6.6))
    colors = {'thigh': '#1f77b4', 'shin': '#17becf', 'front': '#2ca02c', 'motor': '#7f7f7f'}
    for col, index in enumerate(picks):
        record = poses[index]
        transforms = model.link_transforms(pose_rad(record['pose_deg']))
        low = np.asarray(record['caja_mm']['min'])
        for row, (a, b, label) in enumerate(((0, 2, 'X'), (1, 2, 'Y'))):
            ax = axes[row][col]
            for name, mesh in model.meshes.items():
                tris = transform_points(mesh[::3], transforms[name]) * 1000
                color = next((c for k, c in colors.items() if name.startswith(k)), '#c8c8c8')
                ax.add_collection(PolyCollection(tris[:, :, [a, b]], facecolor=color, edgecolor='none', alpha=.5))
            ax.add_patch(plt.Rectangle((low[a], low[b]), 250, 250, fill=False, ls='--', color='k', lw=.8))
            ax.set_xlim(low[a] - 30, low[a] + 280)
            ax.set_ylim(low[b] - 30, low[b] + 280)
            ax.set_aspect('equal')
            ax.set_xticks([])
            ax.set_yticks([])
            if row == 0:
                size = record['caja_mm']['tam']
                ax.set_title(f"t={record['t']:.1f}s {record.get('fase') or ''}\n"
                             f"{size[0]:.0f}×{size[1]:.0f}×{size[2]:.0f} mm", fontsize=8)
            ax.set_xlabel(f'{label} (mm)', fontsize=7)
    fig.suptitle('Gemelo: lateral (arriba) y frontal (abajo); discontinua = cubo de 250 mm', fontsize=10)
    fig.tight_layout()
    path = Path(out) / 'vistas.png'
    fig.savefig(path, dpi=90)
    plt.close(fig)
    return path


def default_paths():
    here = Path(__file__).resolve()
    for parent in here.parents:
        urdf = parent / 'eltronico/urdf/eltronico.urdf'
        config = parent / 'eltronico_common/config/posicion.yaml'
        if urdf.is_file() and config.is_file():
            return urdf, config
    from ament_index_python.packages import get_package_share_directory
    return (Path(get_package_share_directory('eltronico')) / 'urdf/eltronico.urdf',
            Path(get_package_share_directory('eltronico_common')) / 'config/posicion.yaml')


class RvizPlayer:
    """Publica cada postura en /digital_twin/* al ritmo real, para verla con ver_gemelo.launch.py."""

    def __init__(self, rate=1.0):
        import rclpy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from visualization_msgs.msg import MarkerArray
        self.rclpy, self.JointState, self.String, self.MarkerArray = rclpy, JointState, String, MarkerArray
        rclpy.init()
        self.node = rclpy.create_node('eltronico_gemelo_subida')
        self.joints = self.node.create_publisher(JointState, '/digital_twin/joint_states', 10)
        self.markers = self.node.create_publisher(MarkerArray, '/digital_twin/markers', 10)
        self.envelope = self.node.create_publisher(String, '/digital_twin/envelope', 10)
        self.rate = rate
        self.t0 = None
        self.swept = None

    def __call__(self, record):
        import time
        import numpy as np
        from .rviz_cubo import cube_markers
        if self.t0 is None:
            self.t0 = time.monotonic() - record['t'] / self.rate
        delay = self.t0 + record['t'] / self.rate - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        stamp = self.node.get_clock().now().to_msg()
        low = np.asarray(record['caja_mm']['min']) / 1000
        high = np.asarray(record['caja_mm']['max']) / 1000
        self.swept = (low, high) if self.swept is None else (np.minimum(self.swept[0], low),
                                                             np.maximum(self.swept[1], high))
        msg = self.JointState()
        msg.header.stamp = stamp
        positions = {name: math.radians(v) for name, v in record['pose_deg'].items()}
        positions.update(caster_left_roll=0.0, caster_right_roll=0.0)
        msg.name, msg.position = list(positions), list(positions.values())
        self.joints.publish(msg)
        markers, now_fits, always = cube_markers(low, high, *self.swept, stamp)
        self.markers.publish(self.MarkerArray(markers=markers))
        self.envelope.publish(self.String(data=json.dumps(
            {'t': record['t'], 'fase': record.get('fase'), 'caja_mm': record['caja_mm'],
             'cabe': now_fits, 'cabe_siempre': always}, ensure_ascii=False)))
        self.rclpy.spin_once(self.node, timeout_sec=0)

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def load_movement(path):
    data = json.loads(Path(path).read_text())
    return [{int(c): float(a) for c, a in cp.items()} for cp in data['checkpoints']]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--modo', default='climb', help='Movimiento LIFECYCLE: climb, lift_clean, lift, paired...')
    parser.add_argument('--salida', type=Path, required=True)
    parser.add_argument('--velocidad', type=float, default=.3)
    parser.add_argument('--ciclos-avance', type=int, default=2, help='Ciclos de ADVANCE antes de pulsar N')
    parser.add_argument('--picos', action='store_true', help='Picos y huecos del encoder cerca de 0/360°')
    parser.add_argument('--fallo-pca0', action='store_true', help='PCA0 gira igual con + y con -')
    parser.add_argument('--semilla', type=int, default=0)
    parser.add_argument('--retraso', action='store_true',
                        help='Motor con retardo y rpm retrasadas, como PCA2 real (oscilación del 16/12)')
    parser.add_argument('--neutro-pca0', type=float, default=0.0, metavar='US',
                        help='Error del neutro de PCA0 en µs (verdadero - guardado; el 16/12 ~+25)')
    parser.add_argument('--movimiento', type=Path,
                        help='Con --modo replay: JSON de la pestaña GRABAR (~/.config/eltronico/movimientos)')
    parser.add_argument('--inicio', type=float, nargs=4, metavar=('PCA0', 'PCA1', 'PCA2', 'PCA3'),
                        help='Postura articular inicial (°, respecto al cero); por defecto 0 0 0 0')
    parser.add_argument('--sin-vistas', action='store_true')
    parser.add_argument('--rviz', action='store_true',
                        help='Publica el robot y el cubo de 250 mm a tiempo real (ver_gemelo.launch.py)')
    parser.add_argument('--ritmo', type=float, default=1.0, help='Con --rviz: 2 = el doble de rápido')
    args = parser.parse_args()
    urdf, config = default_paths()
    model = Model(urdf)
    player = RvizPlayer(args.ritmo) if args.rviz else None
    try:
        result = simulate(args.modo, args.salida, config, urdf, args.velocidad, args.ciclos_avance,
                          glitches=args.picos, fault_pca0=args.fallo_pca0, seed=args.semilla, model=model,
                          on_record=player,
                          start_joint_deg=dict(enumerate(args.inicio)) if args.inicio else None,
                          lag=args.retraso, neutral_error_pca0=args.neutro_pca0, replay=load_movement(args.movimiento) if args.movimiento else None)
    except KeyboardInterrupt:
        return 130
    finally:
        if player is not None:
            player.close()
    if not args.sin_vistas:
        result['vistas'] = str(render(args.salida, urdf, model=model))
    print(json.dumps(result, indent=1, ensure_ascii=False))
    return 0 if result['limpia'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
