#!/usr/bin/env python3
"""ROS 2 device interface and remote client for the Eltronico curses TUI."""
from collections import deque
from datetime import datetime
import curses
import json
from pathlib import Path
import math
import os
import sys
import threading
import time
from types import SimpleNamespace

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String, Empty, Bool, Float64
from . import servos_tui as app
from .auto_neutral import NeutralSearch
from .leg_zero import LegZero
from .movimientos import Movimientos
from .rueda import PHASE_COLORS, WheelGait
from .walk_cycle import WalkCycle


def write_later(owner, job):
    """A disco en el hilo de escritura del nodo (sin él, p. ej. nodos simulados en pruebas, en el acto)."""
    disk = getattr(owner, 'disk', None)
    if disk is None:
        job()
    else:
        disk.submit(job)


class DiskWriter:
    """Escrituras a disco fuera del bucle del servidor (20/12/2026).

    save_config hace fsync y, con la SD lenta (o bajo voltaje), tardaba 0,3-0,8 s: el servidor dejaba de
    atender los latidos y paraba la subida con «interfaz sin respuesta» justo al soltar la retráctil."""

    def __init__(self):
        self.jobs = deque()
        self.cond = threading.Condition()
        self.busy = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def submit(self, job):
        with self.cond:
            self.jobs.append(job)
            self.cond.notify()

    def run(self):
        while True:
            with self.cond:
                while not self.jobs:
                    self.cond.wait()
                job = self.jobs.popleft()
                self.busy = True
            try:
                job()
            except Exception:
                pass
            finally:
                with self.cond:
                    self.busy = False
                    self.cond.notify_all()

    def flush(self, timeout=5.0):
        """Espera a que se escriba lo pendiente (pruebas y al cerrar)."""
        end = time.monotonic() + timeout
        with self.cond:
            while (self.jobs or self.busy) and time.monotonic() < end:
                self.cond.wait(.05)


class DeviceNode(Node):
    PUBLISH_PERIOD = .05
    # 20/12/2026: /robot/state ya lleva servos, IMU, distancia, LEDs y microservo; la tablet, el examen y la
    # TUI solo leen ese. Los otros 8 topics de estado iban también a 20 Hz (~180 mensajes/s) y el bucle de
    # ROS se comía un núcleo de la Pi (atascos de 0,4-0,9 s, cero perdido). Ahora van a 2 Hz (y /x/get).
    SECONDARY_EVERY = 10
    MICROSERVO_RATE_DEG_S = 20.0
    # NeoPixel según la fase del movimiento LIFECYCLE (RGB, brillo 0..100).
    PHASE_LEDS = {
        'WALK': (0, 200, 255), 'APPROACH_STEP': (0, 60, 255), 'RETRACT_FRONT': (255, 140, 0),
        'EXTEND_FRONT': (255, 140, 0), 'ADVANCE': (0, 255, 40), 'LIFT_LEGS': (190, 0, 255),
        'LIFT_CLEAN': (190, 0, 255), 'IMITATE': (255, 0, 160), 'REPLAY': (0, 255, 200), 'STAIR': (190, 0, 255),
        'DONE': (0, 255, 0), 'STOP': (255, 0, 0),
    }
    PHASE_BRIGHTNESS = 40
    FRONT_RELEASE_DEG = 179.5       # retráctil recogida (180°): soltar el microservo al llegar
    FRONT_RELEASE_S = .4

    def __init__(self, args):
        super().__init__('eltronico_devices')
        self.args = args
        if 4 in args.channels:
            raise ValueError('PCA4 está reservado al microservo; no usarlo como motor continuo')
        if args.ir_zero and set(args.channels) != set(range(4)):
            raise ValueError('--ir-zero requiere los canales PCA0–3.')
        neutrals = app.load_neutrals(args)
        four_legs = set(args.channels) == set(range(4))
        orientations = app.load_orientations(args.config, args.channels) if four_legs else {}
        saved_zero = {}
        if four_legs and not args.simulate:
            try:
                saved_zero = app.load_zero_phases(args.config, args.channels, args.pins)
            except ValueError as exc:
                self.get_logger().warn(f'Cero guardado inválido: {exc}')
        walk = WalkCycle(args.walk_real_config, args.channels) if args.walk_real_config and four_legs else None
        if args.walk_real_config and not four_legs:
            raise ValueError("WALK requiere PCA0–3.")
        self.hw = app.Hardware(args, neutrals)
        if args.auto_neutral:
            neutrals = self.auto_neutral(neutrals)
        self.ctrl = app.Control(self.hw, neutrals, args)
        self.leg_zero = (LegZero(self.ctrl, orientations, self.save_orientation,
                                 saved_zero, self.save_leg_zero, walk) if four_legs else None)
        if self.leg_zero is not None:
            self.leg_zero.wheel = WheelGait()
            self.load_andar_settings()
            self.leg_zero.gyro_z = self.gyro_z
            self.leg_zero.distance_cm = self.distance_cm
        self.failure_log = Path(args.config).expanduser().parent / 'fallos.jsonl'
        self.disk = DiskWriter()
        if self.leg_zero is not None:
            self.leg_zero.on_failure = self.log_failure
        self.leds_blink = None
        self.front_released = None
        self.front_arrived = None
        self.movimientos = Movimientos(Path(args.config).expanduser().parent / 'movimientos') if four_legs else None
        self.last_tui_heartbeat = self.last_walk_heartbeat = -math.inf
        self.walk = walk
        if self.walk:
            self.walk.front = self.front_to
            self.create_subscription(Empty, "/robot/walk_heartbeat", self.walk_heartbeat, 10)
        self.microservo = app.MicroServoControl(self.hw)
        self.leds_phase = None
        self.microservo_target = None
        # Último ángulo alcanzado, guardado entre sesiones. Al arrancar se parte de él
        # para que el primer pulso no lleve el servo de golpe a 90° (pico de corriente).
        self.microservo_saved = self.load_microservo_angle()
        if self.microservo_saved is not None:
            self.microservo.angle = self.microservo_saved
        self.extras = app.Extras(args)
        self.distance = app.DistanceSensor(args)
        self.imu = app.IMUSensor(args, self.hw.i2c)
        self.sources = {}
        self.bind('robot', self.robot_state)
        self.bind('leds', self.extras.snapshot)
        self.bind('imu', self.imu.snapshot)
        self.bind('distance', self.distance.snapshot)
        self.bind('microservo', self.microservo_state)
        self.create_subscription(Float64, '/microservo/set', self.microservo_command, 10)
        self.create_subscription(Empty, '/microservo/stop/set', lambda m: self.stop_microservo(), 10)
        for i in range(len(args.channels)):
            self.bind(f'servos/servo{i+1}', lambda i=i: self.servo_state(i))
            self.create_subscription(Float64, f'/servos/servo{i+1}/set', lambda m, i=i: self.set_speed(i, m.data), 10)
        self.create_subscription(String, '/robot/set', self.command, 10)
        self.create_subscription(String, '/leds/set', self.led_command, 10)
        self.create_subscription(Empty, '/robot/heartbeat/set', self.heartbeat, 10)
        self.create_subscription(Bool, '/robot/armed/set', self.set_armed, 10)
        self.create_subscription(Empty, '/robot/stop/set', lambda m: self.stop(), 10)
        self.ir_enabled = self.ir_ready = False
        # 19/12: el botón previo elige el programa que lanza PLAY/INTRO (0 -> LIFECYCLE 7, 1 -> ANDAR 8).
        self.ir_program = None
        self.last_ir_heartbeat = -math.inf
        self.ir_trace = deque(maxlen=7)
        if walk:
            self.create_subscription(Empty, '/robot/ir_heartbeat', self.ir_heartbeat, 10)
        if args.ir_zero or walk:
            self.create_subscription(String, '/ir/evento', self.ir_event, 10)
        if self.leg_zero is not None:
            self.create_timer(.02, self.guarded(self.update_leg_zero))
        self.ctrl.start()
        self.extras.start()
        self.distance.start()
        self.imu.start()
        self.create_timer(self.PUBLISH_PERIOD, self.guarded(self.publish_all))
        if self.leg_zero is not None:
            threading.Thread(target=self.stall_watch, name='vigia_atascos', daemon=True).start()

    def auto_neutral(self, neutrals):
        logger = self.get_logger()
        eligible = []
        for index, channel in enumerate(self.args.channels):
            if channel in self.args.uncalibrated_channels:
                logger.warn(f'PCA{channel}: falta un neutro inicial guardado.')
            else:
                eligible.append(index)

        def report(index, message):
            logger.info(f'PCA{self.args.channels[index]}: {message}')

        logger.info('Comprobando neutros uno a uno.')
        try:
            result, verified = NeutralSearch(self.hw, cancelled=lambda: not rclpy.ok()).adjust(
                neutrals, eligible, app.MIN_US, app.MAX_US, report,
            )
            changes = [i for i in verified if result[i] != neutrals[i]]
            if changes and not self.args.simulate:
                app.save_config(self.args.config, [result[i] for i in changes],
                                [self.args.channels[i] for i in changes])
            return result
        except BaseException:
            self.hw.close(neutrals)
            raise

    def bind(self, name, source):
        publisher = self.create_publisher(String, '/' + name + '/state', 10)
        self.sources[name] = (publisher, source)
        self.create_subscription(Empty, '/' + name + '/get', lambda m: self.publish(name), 10)

    def servo_state(self, i):
        now = time.monotonic()
        angle, rpm, age = self.hw.feedback[i].read(now)
        channel = self.args.channels[i]
        calibration = self.leg_zero.servo_calibration(channel, now, rpm) if self.leg_zero else {}
        return dict(servo=i+1, channel=channel, gpio=self.args.pins[i],
                    command=self.ctrl.speeds[i], pwm_calculated_us=self.hw.pulses[i],
                    neutral_us=self.ctrl.neutrals[i], angle_deg=angle, rpm=rpm,
                    feedback_age_s=age if math.isfinite(age) else None, **calibration)

    def save_orientation(self, channel, pwm, encoder):
        if not self.args.simulate:
            app.save_config(self.args.config, [f'{pwm},{encoder}'], [channel], section='orientation')

    def save_leg_zero(self, phases):
        if not self.args.simulate:
            values = [f'{pin},{phases[channel]}' for channel, pin in zip(self.args.channels, self.args.pins)]
            app.save_config(self.args.config, values, self.args.channels, section='leg_zero')

    def robot_state(self):
        with self.ctrl.lock:
            return dict(armed=self.ctrl.armed, message=self.ctrl.message, fault=self.ctrl.fault,
                        uncalibrated_channels=self.args.uncalibrated_channels,
                        servos=[self.servo_state(i) for i in range(len(self.args.channels))],
                        led=self.extras.snapshot(), imu=self.imu.snapshot(), distance=self.distance.snapshot(),
                        microservo=self.microservo_state(),
                        ir=dict(enabled=self.ir_enabled, ready=self.ir_ready, trace=list(self.ir_trace),
                                program=self.IR_PROGRAMS.get(self.ir_program, (None, None))[1] if self.ir_ready else None),
                        walk_real=self.walk.state() if self.walk else None,
                        cero_ir=self.leg_zero.state() if self.leg_zero is not None else None,
                        movimientos=self.movimientos.state() if self.movimientos is not None else None,
                        fallo=self.leg_zero.failure_state() if self.leg_zero is not None else None,
                        rueda=self.leg_zero.wheel.state() if self.leg_zero is not None and self.leg_zero.wheel else None)

    def microservo_state(self):
        target = self.microservo_target
        return dict(angle=self.microservo.angle if target is None else target,
                    commanded_angle=self.microservo.angle if self.microservo.active else None,
                    active=self.microservo.active, known=self.microservo_saved is not None)

    def microservo_command(self, msg):
        if not math.isfinite(msg.data) or not 0 <= msg.data <= 180:
            self.get_logger().error('Microservo: objetivo fuera de 0..180 grados')
            return
        if time.monotonic() - self.ctrl.last_ui > .5:
            self.get_logger().warn('Microservo: falta heartbeat de la TUI')
            return
        self.microservo_target = msg.data

    def load_microservo_angle(self):
        try:
            cfg = app.configparser.ConfigParser()
            cfg.read(self.args.config)
            angle = cfg.getfloat('microservo', 'channel_4', fallback=None)
        except (ValueError, app.configparser.Error) as exc:
            self.get_logger().warn(f'Microservo: ángulo guardado ilegible: {exc}')
            return None
        if angle is None or not math.isfinite(angle) or not 0 <= angle <= 180:
            return None
        return angle

    def save_microservo_angle(self):
        angle = round(self.microservo.angle, 1)
        if angle == self.microservo_saved:
            return
        self.microservo_saved = angle

        def write():           # 20/12: en el hilo de disco (fsync lento en la SD)
            try:
                app.save_config(self.args.config, [angle], [4], section='microservo')
            except OSError as exc:
                self.get_logger().warn(f'Microservo: no se pudo guardar el ángulo: {exc}')
        write_later(self, write)

    def front_to(self, angle):
        """Apoyo delantero para las rutinas: rampa del microservo; True al llegar.

        Recogida (>= FRONT_RELEASE_DEG): al llegar y tras FRONT_RELEASE_S se corta la señal de PCA4
        para que el microservo no haga fuerza (16/12/2026, pedido por el usuario). Si ya está suelto
        en ese ángulo, no se vuelve a activar.
        """
        now = time.monotonic()
        if (angle >= self.FRONT_RELEASE_DEG and not self.microservo.active
                and self.front_released is not None and abs(self.front_released - angle) < .5):
            return True
        self.front_released = None
        self.microservo_target = angle
        arrived = self.microservo.active and abs(self.microservo.angle - angle) < .5
        if not arrived:
            self.front_arrived = None
            return False
        if angle < self.FRONT_RELEASE_DEG:
            return True
        self.front_arrived = now if self.front_arrived is None else self.front_arrived
        if now - self.front_arrived < self.FRONT_RELEASE_S:
            return False
        self.stop_microservo()
        self.front_released = angle
        self.front_arrived = None
        return True

    def stop_microservo(self):
        self.microservo_target = None
        if self.microservo.active:
            self.save_microservo_angle()
            self.microservo.stop()

    def stop(self, message='Parada ROS'):
        with self.ctrl.lock:
            self.ir_ready = False
            if self.leg_zero is not None:
                self.leg_zero.stop(message)
            else:
                self.ctrl.stop(message)
        self.stop_microservo()

    def ir_event(self, message):
        try:
            event = json.loads(message.data)
            if not isinstance(event, dict):
                raise ValueError('se esperaba un objeto JSON')
            now = time.monotonic()
            button = event.get('boton')
            known = event.get('reconocido') is True and isinstance(button, str)
            repeat = event.get('repeticion') is True
            if self.ir_enabled and now - self.last_ir_heartbeat > .35:
                return
            if self.ir_enabled:
                busy = self.ctrl.armed or (self.leg_zero.failure_state() or {}).get('auto_pending')
                action = 'sin acción'
                if repeat:
                    action = 'repetición ignorada'
                elif known and button in self.IR_PROGRAMS and not busy:
                    self.ir_ready, self.ir_program = True, button
                    action = f'{button[4:]} recibido: {self.IR_PROGRAMS[button][1]}'
                elif known and button == 'BTN_PLAY':
                    if busy:
                        self.stop('Parada desde el mando IR.')
                        action = 'parada'
                    elif self.ir_ready:
                        action = self.confirm_ir(now)
                    else:
                        action = 'falta 0 o 1'
                self.ir_trace.append(f'{button[:32] if known else "desconocido"} | {action}')
            else:
                self.ir_trace.append(f'{button[:32] if known else "desconocido"} | IR desactivado')
                if self.args.ir_zero:
                    self.leg_zero.event(event, now)
                    if known and not repeat and button in ('BTN_PLAY', 'BTN_5'):
                        self.stop_microservo()
        except (ValueError, TypeError) as exc:
            self.get_logger().warn(f'Evento IR inválido: {exc}')

    IR_PROGRAMS = {'BTN_0': ('climb_n', 'modo 7 LIFECYCLE (subida)'),
                   'BTN_1': ('aprox_giro90', 'modo 8 ANDAR (recto hasta 30 cm + giro 90)'),
                   'BTN_2': ('pasos_adelante', 'modo 4 ANDAR (andar recto con IMU)'),
                   'BTN_3': ('pose_inicial', 'pose inicial (caderas 140°, rodillas -5°)')}

    def ir_heartbeat(self, msg):
        self.last_ir_heartbeat = time.monotonic()

    def start_walk(self, now, mode):
        if self.walk is None or now - self.last_walk_heartbeat > .35:
            raise ValueError('Abre LIFECYCLE o IR con el servidor iniciado con --walk-real-config.')
        if 'eltronico_posicion' in self.get_node_names():
            raise ValueError('Detén el nodo eltronico_posicion antes de usar LIFECYCLE.')
        self.leg_zero.start_walk(now, mode)

    def confirm_ir(self, now):
        if not self.ir_enabled or not self.ir_ready or now - self.last_ir_heartbeat > .35:
            return 'activa IR y pulsa 0, 1, 2 o 3 en el mando'
        self.ir_ready = False
        program, self.ir_program = self.ir_program or 'BTN_0', None
        if self.ctrl.armed or (self.leg_zero.failure_state() or {}).get('auto_pending'):
            return 'movimiento en curso'
        mode, title = self.IR_PROGRAMS[program]
        try:
            if mode == 'climb_n':
                self.start_walk(now, 'climb_n')
            else:
                if now - self.last_walk_heartbeat > .35:
                    raise ValueError('Abre la pestaña IR con el servidor iniciado con --walk-real-config.')
                pose_only = mode == 'pose_inicial'
                self.leg_zero.wheel.set_mode('pasos_adelante' if pose_only else mode)
                self.leg_zero.start_wheel(now, walk=not pose_only)
        except ValueError as exc:
            self.ctrl.message = str(exc)
            return str(exc)
        return f'{title} iniciado'

    STALL_DUMP_S = .25

    def stall_watch(self):
        """20/12/2026: atascos de 0,3-1,2 s sin causa clara. Si el bucle del cero lleva más de STALL_DUMP_S
        sin ejecutarse, apunta en fallos.jsonl dónde está cada hilo en ese momento (una vez por atasco)."""
        import traceback
        dumped = None
        while rclpy.ok():
            time.sleep(.05)
            last = getattr(self, 'last_leg_zero_update', None)
            if last is None or time.monotonic() - last < self.STALL_DUMP_S or dumped == last:
                continue
            dumped = last
            names = {t.ident: t.name for t in threading.enumerate()}
            stacks = {}
            for ident, frame in sys._current_frames().items():
                if ident == threading.get_ident():
                    continue
                frames = traceback.extract_stack(frame)[-8:]
                stacks[names.get(ident, str(ident))] = [f'{f.filename.rsplit("/", 1)[-1]}:{f.lineno} {f.name}'
                                                       for f in frames]
            self.leg_zero.log_event(f'Atasco en curso ({time.monotonic() - last:.2f} s): pilas de los hilos',
                                    pilas=stacks)

    def update_leg_zero(self):
        now = time.monotonic()
        # 19/12 (noche): apunta en fallos.jsonl si este bucle se atascó (cero perdido de PCA3 sin causa clara).
        previous, self.last_leg_zero_update = getattr(self, 'last_leg_zero_update', None), now
        if previous is not None and now - previous > .3:
            self.leg_zero.log_event(f'Servidor atascado {now - previous:.2f} s (bucle del cero sin ejecutarse).',
                                    atasco_s=round(now - previous, 3), movimiento=self.leg_zero.button)
        if self.ir_enabled and (now - self.last_ir_heartbeat > .35 or now - self.last_tui_heartbeat > .35):
            self.ir_enabled = False
            self.stop('IR desactivado: se perdió la pestaña IR.')
        self.leg_zero.tick(now, tui_alive=now - self.last_tui_heartbeat <= .35,
                           walk_alive=now - self.last_walk_heartbeat <= .35)

    def leg_zero_moving(self):
        return self.leg_zero is not None and self.leg_zero.button is not None

    def set_armed(self, message):
        if not message.data:
            self.stop()
        elif not self.leg_zero_moving():
            self.ctrl.arm(time.monotonic())

    def publish(self, name):
        pub, source = self.sources[name]
        pub.publish(String(data=json.dumps(source(), allow_nan=False)))

    def update_phase_leds(self):
        """Cambia el color de los NeoPixel al cambiar la fase; rojo si se para a medias."""
        if self.walk is None:
            return
        zero = getattr(self, 'leg_zero', None)
        if zero is not None and zero.blinking(time.monotonic()):
            # Fallo o recién retomado: rojo parpadeando (2,5 Hz).
            on = int(time.monotonic() * 5) % 2 == 0
            if self.leds_blink != on:
                self.leds_blink = on
                self.extras.set_color((255, 0, 0), self.PHASE_BRIGHTNESS, on)
                self.leds_phase = 'BLINK'
            return
        self.leds_blink = None
        wheel = getattr(zero, 'wheel', None) if zero is not None else None
        if wheel is not None and (zero.button == 'WHEEL' or (
                zero.button is None and str(self.leds_phase).startswith('W:'))):
            # Pestaña ANDAR: un color por fase (depuración); al acabar verde, si se para a medias rojo.
            brightness, on = self.PHASE_BRIGHTNESS, True
            if zero.button == 'WHEEL':
                key = wheel.led_key()
                color = PHASE_COLORS.get(key, (255, 255, 255))
                style = wheel.led_style()
                if style == 'pause':                    # quieto midiendo: brillo bajo
                    brightness = max(4, self.PHASE_BRIGHTNESS // 5)
                elif style == 'back':                   # vuelta hacia atrás: parpadeo
                    on = int(time.monotonic() * 4) % 2 == 0
                key = f'{key}:{style}:{on}'
            else:
                key = 'DONE' if wheel.done else 'STOP'
                color = self.PHASE_LEDS[key]
            if 'W:' + str(key) != self.leds_phase:
                self.leds_phase = 'W:' + str(key)
                self.extras.set_color(color, brightness, on)
            return
        phase = self.walk.phase()
        if phase is None:
            if self.leds_phase in (None, 'STOP', 'DONE'):
                return
            phase = 'DONE' if self.walk.done else 'STOP'
        if phase == self.leds_phase:
            return
        self.leds_phase = phase
        self.extras.set_color(self.PHASE_LEDS.get(phase, (255, 255, 255)), self.PHASE_BRIGHTNESS)

    def publish_all(self):
        self.update_phase_leds()
        if time.monotonic() - self.ctrl.last_ui > .5:
            self.stop_microservo()
        elif self.microservo_target is not None:
            angle = self.microservo.angle
            remaining = self.microservo_target - angle
            step = self.MICROSERVO_RATE_DEG_S * self.PUBLISH_PERIOD
            if remaining or not self.microservo.active:
                self.microservo.command(angle + max(-step, min(step, remaining)))
            elif self.microservo.angle != self.microservo_saved:
                self.save_microservo_angle()
        self.publish_count = getattr(self, 'publish_count', -1) + 1
        secondary = self.publish_count % self.SECONDARY_EVERY == 0
        for name in self.sources:
            if name == 'robot' or secondary:
                self.publish(name)

    def heartbeat(self, msg):
        self.last_tui_heartbeat = self.ctrl.last_ui = time.monotonic()

    def walk_heartbeat(self, msg):
        self.last_walk_heartbeat = time.monotonic()

    def set_speed(self, i, value):
        if not math.isfinite(value) or abs(value) > self.args.limit:
            self.get_logger().error('Velocidad fuera de rango')
            return
        with self.ctrl.lock:
            if self.ctrl.armed and not self.leg_zero_moving():
                self.ctrl.speeds[i] = value
                self.ctrl.last_command = time.monotonic()

    def led_command(self, msg):
        try:
            data = json.loads(msg.data)
            self.extras.led_change(**data)
        except (ValueError, TypeError, IndexError) as exc:
            self.get_logger().error(str(exc))

    def command(self, msg):
        try:
            data = json.loads(msg.data)
            op = data['op']
            now = time.monotonic()
            if op == 'stop':
                self.stop(data.get('message', 'Parada ROS'))
            elif op == 'walk_real':
                self.start_walk(now, str(data.get('mode', 'walk')))
            elif op == 'ir_toggle':
                if self.walk is None or now - self.last_ir_heartbeat > .35:
                    raise ValueError('IR requiere la pestaña abierta y --walk-real-config.')
                self.stop('Modo IR desactivado.' if self.ir_enabled else 'Modo IR activo. Pulsa 0 en el mando.')
                self.ir_enabled = not self.ir_enabled
            elif op == 'ir_leave':
                if self.ir_enabled:
                    self.ir_enabled = False
                    self.stop('Modo IR desactivado.')
            elif op == 'ir_confirm':
                self.ir_trace.append('INTRO | ' + self.confirm_ir(now))
            elif op == 'walk_resume':
                if self.walk is None or now - self.last_walk_heartbeat > .35:
                    raise ValueError('Continuar requiere la pestaña LIFECYCLE o REPETIR abierta.')
                self.leg_zero.resume_walk(now)
            elif op == 'walk_next':
                if self.walk is None:
                    raise ValueError('Siguiente fase: servidor sin --walk-real-config.')
                with self.ctrl.lock:
                    self.walk.next_phase(now)
                    self.ctrl.message = f'{self.walk.state()["title"]}: siguiente fase {self.walk.detail}'
            elif op == 'walk_speed':
                if self.walk is None:
                    raise ValueError('Velocidad: servidor sin --walk-real-config.')
                speed = self.walk.set_speed(min(float(data['value']), self.args.limit))
                self.ctrl.message = f'Velocidad de LIFECYCLE: {speed:.2f}'
            elif op == 'wheel':
                self.wheel_command(data, now)
            elif op == 'mov':
                self.movement_command(data, now)
            elif op == 'leg_zero':
                if self.leg_zero is None:
                    self.ctrl.message = 'El cero de patas requiere PCA0–3.'
                elif now - self.last_tui_heartbeat > .35:
                    self.ctrl.message = 'Esperando conexión con la TUI.'
                else:
                    self.leg_zero.keyboard_command(data['action'], now, data.get('channel'), data.get('speed'),
                                                   pulse=data.get('pulse'))
            elif self.leg_zero_moving():
                return
            elif op == 'arm':
                self.ctrl.arm(now)
            elif op in ('jog', 'trim'):
                selected = data['selected']
                if not selected or any(type(i) is not int or i < 0 or i >= len(self.args.channels) for i in selected):
                    raise ValueError('Selección inválida')
                delta = float(data['delta'])
                if not math.isfinite(delta) or abs(delta) > (10 if op == 'trim' else .1):
                    raise ValueError('Incremento inválido')
                if op == 'trim':
                    self.ctrl.trim(selected, delta)
                else:
                    self.ctrl.jog(selected, delta, bool(data.get('mirror', False)), now)
            elif op == 'save':
                self.ctrl.stop('Guardando neutros ROS')
                app.save_config(self.args.config, self.ctrl.neutrals, self.args.channels)
                self.args.uncalibrated_channels = []
            else:
                raise ValueError('Operación desconocida')
        except (ValueError, TypeError, KeyError, OSError) as exc:
            self.ctrl.message = str(exc)
            self.get_logger().error(str(exc))

    def gyro_z(self):
        """IMU para ANDAR: {'gyro': (x, y, z) °/s, 'accel': (x, y, z) m/s²} si es válida y reciente; None si no.
        La marcha calcula con el acelerómetro (en reposo) el eje vertical real y el giro alrededor de él."""
        imu = getattr(self, 'imu', None)
        if imu is None:
            return None
        snap = imu.snapshot()
        if not snap.get('valid') or not snap.get('gyro_deg_s') or not snap.get('accel_m_s2'):
            return None
        return {'gyro': tuple(snap['gyro_deg_s'][k] for k in 'xyz'),
                'accel': tuple(snap['accel_m_s2'][k] for k in 'xyz')}

    def distance_cm(self):
        """Ultrasonido filtrado (cm) si la lectura es válida; None si no."""
        sensor = getattr(self, 'distance', None)
        if sensor is None:
            return None
        snap = sensor.snapshot()
        value = snap.get('kalman_cm') if snap.get('valid') else None
        return float(value) if value is not None else None

    AVOID_CYCLES = (0, 40)          # 0 permitido: el puente de la app manda avoid_0 a avoid_20

    def andar_settings_path(self):
        return Path(self.args.config).expanduser().parent / 'andar.json'

    def load_andar_settings(self):
        """Ajustes de ANDAR guardados (ciclos avoid), para que sobrevivan a reiniciar el servidor."""
        try:
            data = json.loads(self.andar_settings_path().read_text())
            value = int(data['ciclos_avoid'])
            if self.AVOID_CYCLES[0] <= value <= self.AVOID_CYCLES[1]:
                self.leg_zero.wheel.routine_advance = value
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def save_andar_settings(self):
        if self.args.simulate:
            return
        text = json.dumps({'ciclos_avoid': self.leg_zero.wheel.routine_advance}) + '\n'

        def write():
            try:
                path = self.andar_settings_path()
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text)
            except OSError as exc:
                self.get_logger().warn(f'No se pudo guardar andar.json: {exc}')
        write_later(self, write)

    def wheel_command(self, data, now):
        """Pestaña ANDAR (rueda): modo, pose, andar, velocidad, rumbo con IMU."""
        zero = self.leg_zero
        if zero is None or zero.wheel is None:
            raise ValueError('Andar requiere PCA0–3.')
        wheel, action = zero.wheel, data.get('action')
        if action in ('pose', 'walk', 'pose_inicial'):
            if now - self.last_walk_heartbeat > .35:
                raise ValueError('Andar requiere la pestaña ANDAR abierta en la TUI.')
            if action == 'pose_inicial':          # 19/12: para la tablet: caderas 140°, rodillas -5°, sin andar
                with self.ctrl.lock:
                    wheel.set_mode('pasos_adelante')
            zero.start_wheel(now, walk=action == 'walk')
            return
        with self.ctrl.lock:
            if action == 'mode':
                wheel.set_mode(str(data.get('mode')))
                self.ctrl.message = f'Andar: {wheel.config()["title"]}.'
            elif action == 'speed':
                self.ctrl.message = f'Andar: rodillas a {wheel.change_speed(float(data["delta"])):.1f} rad/s.'
            elif action == 'advance':
                # 19/12: «N ciclos avoid» de la calibración de la app: vueltas avanzando girado (modos 7 y 8).
                value = data.get('value')
                if type(value) is not int or not self.AVOID_CYCLES[0] <= value <= self.AVOID_CYCLES[1]:
                    raise ValueError(f'Ciclos avoid: entero de {self.AVOID_CYCLES[0]} a {self.AVOID_CYCLES[1]}.')
                wheel.routine_advance = value
                self.save_andar_settings()
                self.ctrl.message = f'Ciclos avoid: {value} vueltas avanzando girado (guardado).'
            elif action == 'pass' and wheel.mode in ('giro90', 'aprox_giro90'):
                wheel.routine_advance = max(self.AVOID_CYCLES[0], min(self.AVOID_CYCLES[1],
                                                                       wheel.routine_advance + int(data['delta'])))
                self.save_andar_settings()
                self.ctrl.message = f'Giro 90: {wheel.routine_advance} vueltas avanzando entre los giros.'
            elif action == 'angle' and wheel.mode in ('giro90', 'aprox_giro90'):
                options = wheel.ROUTINE_ANGLES
                wheel.routine_angle = options[(options.index(wheel.routine_angle) + 1) % len(options)] \
                    if wheel.routine_angle in options else wheel.ROUTINE_ANGLE
                self.ctrl.message = f'Giro 90: gira {wheel.routine_angle:g}°.'
            elif action == 'pass':
                wheel.avoid_lateral = max(10.0, min(40.0, wheel.avoid_lateral + 5 * int(data['delta'])))
                self.ctrl.message = f'Esquivar: endereza tras desplazarse {wheel.avoid_lateral:g} cm de lado.'
            elif action == 'side':
                sides = wheel.SIDES
                wheel.avoid_side = sides[(sides.index(wheel.avoid_side) + 1) % len(sides)]
                self.ctrl.message = f'Esquivar: rodea por la {wheel.avoid_side}' if wheel.avoid_side != 'auto' \
                    else 'Esquivar: el ultrasonido elige el lado.'
            elif action == 'angle':
                options = wheel.ANGLES
                wheel.avoid_angle = options[(options.index(wheel.avoid_angle) + 1) % len(options)] \
                    if wheel.avoid_angle in options else wheel.AVOID_DEG
                self.ctrl.message = f'Esquivar: gira {wheel.avoid_angle:g}° para rodear.'
            elif action == 'imu':
                wheel.imu_steer = not wheel.imu_steer
                self.ctrl.message = f'Andar: rumbo con IMU {"ACTIVADO" if wheel.imu_steer else "DESACTIVADO"}.'
            elif action == 'invert':
                wheel.invert = not wheel.invert
                self.ctrl.message = f'Andar: corrección de rumbo {"INVERTIDA" if wheel.invert else "normal"}.'
            else:
                raise ValueError('Acción de andar no válida.')

    def log_failure(self, record):
        """Una línea JSON por fallo de LIFECYCLE/REPETIR en ~/.config/eltronico/fallos.jsonl."""
        self.get_logger().error(f"FALLO {record.get('modo')} {record.get('detalle')}: {record['mensaje']}")
        line = json.dumps(record, ensure_ascii=False, default=str) + '\n'

        def write():           # 20/12: en el hilo de disco
            try:
                self.failure_log.parent.mkdir(parents=True, exist_ok=True)
                with self.failure_log.open('a') as log:
                    log.write(line)
            except OSError as exc:
                self.get_logger().error(f'No se pudo escribir {self.failure_log}: {exc}')
        write_later(self, write)

    def movement_command(self, data, now):
        """Pestañas GRABAR y REPETIR: checkpoints de las cuatro articulaciones y su reproducción."""
        if self.movimientos is None or self.leg_zero is None:
            raise ValueError('Grabar movimientos requiere PCA0–3.')
        action = data.get('action')
        with self.ctrl.lock:
            if action == 'checkpoint':
                zero = self.leg_zero
                if not zero.reference_confirmed:
                    raise ValueError('Checkpoint: no hay cero activo (pestaña CERO: G o R).')
                if zero.button is not None:
                    raise ValueError('Checkpoint: espera a que pare el motor.')
                healthy = zero.track(now)
                if len(healthy) != 4:
                    raise ValueError('Checkpoint: feedback no fiable; prueba otra vez.')
                count = self.movimientos.add({c: zero.joint_angle(c) for c in range(4)})
                self.ctrl.message = f'Checkpoint {count} guardado en la lista.'
            elif action == 'undo':
                self.movimientos.undo()
                self.ctrl.message = f'Último checkpoint borrado; quedan {len(self.movimientos.checkpoints)}.'
            elif action == 'clear':
                self.movimientos.clear()
                self.ctrl.message = 'Lista de checkpoints vacía: nueva grabación.'
            elif action == 'save':
                path = self.movimientos.save()
                self.ctrl.message = f'Movimiento guardado: {path.stem} ({len(self.movimientos.checkpoints)} checkpoints).'
            elif action == 'play':
                if self.walk is None or now - self.last_walk_heartbeat > .35:
                    raise ValueError('Repetir requiere el servidor con --walk-real-config y la pestaña REPETIR abierta.')
                name = data.get('name')
                self.walk.replay = self.movimientos.load(None if name in (None, '') else str(name))
                self.leg_zero.start_walk(now, 'replay')
            else:
                raise ValueError('Acción de movimiento no válida.')

    def guarded(self, callback):
        """20/12/2026: un error en un temporizador (p. ej. Errno 5 de I2C) ya no mata el servidor: se paran los
        motores, se apunta el error con su traza en fallos.jsonl y se sigue (antes el proceso moría y la PCA
        seguía mandando el último pulso: el motor en marcha giraba sin control hasta el respawn)."""
        def run():
            try:
                callback()
            except Exception as exc:
                import traceback
                trace = traceback.format_exc()
                self.get_logger().error(f'Error en {callback.__name__}: {exc}\n{trace}')
                try:
                    self.stop(f'Parada por error interno ({type(exc).__name__}: {exc}). Vuelve a lanzar.')
                except Exception:
                    with self.ctrl.lock:
                        self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
                        self.ctrl.armed = False
                now = time.monotonic()
                if now - getattr(self, 'last_error_log', -1e9) > 1.0:
                    self.last_error_log = now
                    self.log_failure({'hora': datetime.now().isoformat(timespec='milliseconds'),
                                      'mensaje': f'Error interno en {callback.__name__}: {exc}', 'traza': trace})
        return run

    def close(self):
        """20/12: cada paso por separado; pase lo que pase, los motores acaban en neutro (ctrl.finish)."""
        for step in (self.stop, self.imu.close, self.distance.close, self.extras.close):
            try:
                step()
            except Exception as exc:
                self.get_logger().error(f'Al cerrar ({getattr(step, "__name__", step)}): {exc}')
        self.ctrl.finish()


class RemoteControl:
    def __init__(self, node, args):
        self.node, self.args = node, args
        self.lock = threading.RLock()
        self.neutrals = [1500] * len(args.channels)
        self.speeds = [0.] * len(args.channels)
        self.armed, self.fault = False, None
        self.message = 'Esperando estado ROS 2'
        self.last_ui = time.monotonic()
        self.received = 0.
        self.state = {}
        self.hw = SimpleNamespace(pulses=list(self.neutrals), feedback=[])
        for i in range(len(args.channels)):
            self.hw.feedback.append(SimpleNamespace(read=lambda now, i=i: self.feedback(i, now)))
        self.publisher = node.create_publisher(String, '/robot/set', 10)
        self.heartbeat_pub = node.create_publisher(Empty, '/robot/heartbeat/set', 10)
        self.walk_visible = self.ir_visible = False
        self.ir_pub = node.create_publisher(Empty, '/robot/ir_heartbeat', 10) if args.walk_real else None
        self.walk_pub = node.create_publisher(Empty, '/robot/walk_heartbeat', 10) if args.walk_real else None
        node.create_subscription(String, '/robot/state', self.update, 10)
        node.create_timer(.1, self.heartbeat)

    def update(self, msg):
        state = json.loads(msg.data)
        with self.lock:
            self.state, self.received = state, time.monotonic()
            self.armed, self.fault, self.message = state['armed'], state['fault'], state['message']
            self.neutrals = [s['neutral_us'] for s in state['servos']]
            self.speeds = [s['command'] for s in state['servos']]
            self.hw.pulses = [s['pwm_calculated_us'] for s in state['servos']]
            self.args.uncalibrated_channels = state.get('uncalibrated_channels', [])

    def heartbeat(self):
        if time.monotonic() - self.last_ui < .3:
            self.heartbeat_pub.publish(Empty())
            if self.walk_pub and self.walk_visible:
                self.walk_pub.publish(Empty())
            if self.ir_pub and self.ir_visible:
                self.ir_pub.publish(Empty())
        if time.monotonic() - self.received > .5:
            self.armed = False
            self.message = 'Estado ROS caducado'

    def feedback(self, i, now):
        servos = self.state.get('servos', [])
        if i >= len(servos):
            return None, None, float('inf')
        s = servos[i]
        age = s['feedback_age_s']
        return s['angle_deg'], s['rpm'], float('inf') if age is None else age + now - self.received

    def send(self, op, **values):
        self.publisher.publish(String(data=json.dumps(dict(op=op, **values))))

    def stop(self, message='Parada solicitada'):
        self.send('stop', message=message)

    def arm(self, now):
        self.send('arm')

    def jog(self, selected, delta, mirror, now):
        self.send('jog', selected=selected, delta=delta, mirror=mirror)

    def trim(self, selected, delta):
        self.send('trim', selected=selected, delta=delta)


class RemoteSensor:
    def __init__(self, ctrl, name):
        self.ctrl, self.name = ctrl, name

    def snapshot(self):
        state = self.ctrl.state.get(self.name)
        if state is None or time.monotonic() - self.ctrl.received > .5:
            return None
        return state


class RemoteExtras(RemoteSensor):
    def snapshot(self):
        return super().snapshot() or dict(rgb=[0, 0, 0], brightness=0, led_on=False, led_status='Sin conexión ROS')

    def led_change(self, field=None, delta=0, absolute=None, toggle=False, off=False):
        self.ctrl.led_pub.publish(String(data=json.dumps(dict(field=field, delta=delta, absolute=absolute, toggle=toggle, off=off))))


class RemoteMicroServo:
    def __init__(self, node, ctrl):
        self.ctrl = ctrl
        self.publisher = node.create_publisher(Float64, '/microservo/set', 10)
        self.stop_pub = node.create_publisher(Empty, '/microservo/stop/set', 10)

    @property
    def angle(self):
        return self.ctrl.state.get('microservo', {}).get('angle', 90.0)

    @property
    def active(self):
        return (time.monotonic() - self.ctrl.received <= .5
                and self.ctrl.state.get('microservo', {}).get('active', False))

    def command(self, angle):
        if math.isfinite(angle) and 0 <= angle <= 180:
            self.publisher.publish(Float64(data=float(angle)))

    def stop(self):
        self.stop_pub.publish(Empty())


def refuse_second_server(wait_s=2.0):
    """19/12: con el servidor de la terminal 1 en marcha se lanzó examen.launch.py, que arranca otro; al
    iniciarse reinicializa la PCA9685 y da un tirón a los motores. Antes de tocar el hardware se mira si
    ya hay un servidor VIVO: el nodo eltronico_devices en la red Y publicando /robot/state. (Solo el
    nombre no basta: un servidor recién cerrado sigue «visto» unos segundos y bloqueaba el arranque.)"""
    probe = rclpy.create_node('eltronico_comprobar_servidor')
    alive = []
    probe.create_subscription(String, '/robot/state', lambda msg: alive.append(time.monotonic()), 10)
    try:
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            rclpy.spin_once(probe, timeout_sec=.1)
            if alive and 'eltronico_devices' in probe.get_node_names():
                raise SystemExit('Ya hay un servidor de Eltronico en marcha (nodo eltronico_devices publicando). '
                                 'No se arranca otro: tocaría la placa PCA a la vez. Para el modo examen, cierra '
                                 'antes servidor y TUI.')
    finally:
        probe.destroy_node()


def spin_server(node):
    """20/12/2026: EventsExecutor (rclpy de Jazzy) gasta mucha menos CPU que el ejecutor por defecto, que
    rehacía la lista de esperas en cada despertar. ELTRONICO_EXECUTOR=clasico vuelve al de siempre."""
    if os.environ.get('ELTRONICO_EXECUTOR', '').lower() != 'clasico':
        try:
            from rclpy.experimental import EventsExecutor
        except ImportError:
            EventsExecutor = None
        if EventsExecutor is not None:
            executor = EventsExecutor()
            executor.add_node(node)
            node.get_logger().info('Ejecutor: EventsExecutor')
            try:
                executor.spin()
            finally:
                executor.shutdown()
            return
    rclpy.spin(node)


def main(ros_args=None):
    mode = sys.argv.pop(1) if len(sys.argv) > 1 else 'tui'
    if mode not in ('server', 'tui'):
        raise SystemExit('Uso: servos_ros2.py server|tui [opciones de servos_tui]')
    args = app.parse_args()
    if args.mqtt_host:
        raise SystemExit('La TUI ROS 2 publica telemetría por topics; no usa --mqtt-host.')
    if args.auto_neutral and args.neutral is not None:
        raise SystemExit('--auto-neutral usa los valores iniciales guardados en --config.')
    if args.walk_preview:
        if mode != 'tui':
            raise SystemExit('--walk-preview se usa con el ejecutable tui.')
        from .walk_preview import require_simulation_domain, run
        require_simulation_domain()
        rclpy.init(args=ros_args or [])
        run()
        return
    rclpy.init(args=ros_args or [])
    if mode == 'server':
        node = None
        try:
            if not args.simulate:
                refuse_second_server()
            node = DeviceNode(args)
            spin_server(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if node is not None:
                node.close()
                node.disk.flush(2.0)
                node.destroy_node()
            rclpy.try_shutdown()
        return
    node = Node('eltronico_tui')
    ctrl = RemoteControl(node, args)
    ctrl.led_pub = node.create_publisher(String, '/leds/set', 10)
    microservo = RemoteMicroServo(node, ctrl)
    save_config_original = app.save_config
    app.save_config = lambda *a: ctrl.send('save')
    thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    try:
        curses.wrapper(app.tui, ctrl, args, threading.Event(), RemoteExtras(ctrl, 'led'),
                       None, RemoteSensor(ctrl, 'distance'), RemoteSensor(ctrl, 'imu'), microservo,
                       leg_setup=True)
    finally:
        ctrl.stop('TUI cerrada')
        microservo.stop()
        time.sleep(.1)
        rclpy.try_shutdown()
        thread.join(timeout=2)
        node.destroy_node()
        app.save_config = save_config_original


if __name__ == '__main__':
    main()
