"""Referencia relativa de las patas y movimiento desde IR o TUI."""
from datetime import datetime
import math


class LegZero:
    HOLD_SECONDS = .30
    TAP_SECONDS = .18
    MAX_FEEDBACK_AGE = .12
    # 18/12/2026: un corte del feedback (PCA2 estuvo >1 min sin señal) solo borra el cero si en ese
    # tiempo el motor pudo girar más de GAP_SAFE_DEG (19/12 tarde: ahora, si cabe más de una vuelta en el
    # margen [mínimo, máximo] recorrido posible); si no, al volver la señal se sigue por el camino
    # corto. Giro posible = (mando × 720 °/s, o la velocidad que llevaba, la mayor) + margen.
    GAP_SAFE_DEG = 150.0
    GAP_MARGIN_DEG_S = 30.0         # con mando
    GAP_REST_MARGIN_DEG_S = 5.0     # sin mando: arrastre de un neutro algo desviado (~0,8 rpm); ~30 s de corte
    GAP_SPIKE_DEG = 10.0
    GAP_SPEED_UNCERTAINTY = .3      # con el motor girando se estima dónde está; ±30 % de lo recorrido
    GAP_REJECT_S = .3               # 19/12: si la lectura «que no cuadra» se repite tanto, no es un pico: cero perdido
    WALK_GLITCH_SECONDS = .25
    WHEEL_GLITCH_SECONDS = 3.0      # ANDAR: espera al feedback antes de parar (bajadas de tensión)   # pico aislado de feedback durante WALK: motores en neutro y se espera
    TOLERANCE_DEG = 5.0
    JOG_SPEED = .08
    MIN_JOG_SPEED = .02
    MAX_JOG_SPEED = 1.0
    KEYBOARD_TAP_SECONDS = .20
    RETURN_SPEED = .05
    MAX_HOLD_TIME = 15.0
    RETURN_TIMEOUT = 60.0
    RETURN_SETTLE_TIMEOUT = 2.0
    RETURN_STALL_TIMEOUT = 3.0
    RETURN_PROGRESS_DEG = 3.0
    MOTOR_TO_JOINT_RATIO = 3.0
    ENCODER_TURN_DEG = 360.0
    BOOT_STABLE_SECONDS = .25
    PROBE_MIN_TRAVEL_DEG = 8.0
    FULL_SCALE_RPM = 120.0
    JOG_BUTTONS = {'BTN_ANTERIOR': -1, 'BTN_SIGUIENTE': 1}
    # Tolerancia a fallos de LIFECYCLE/REPETIR (16/12/2026): al fallar se registra dónde (on_failure),
    # parpadean los NeoPixel en rojo y se retoma solo desde ese punto tras RETRY_DELAY_S, hasta
    # MAX_AUTO_RETRIES veces en el mismo sitio. Después: C en la TUI. Espacio cancela el reintento.
    MAX_AUTO_RETRIES = 3
    RETRY_DELAY_S = 2.0
    RETRY_WAIT_MAX_S = 6.0          # si en este tiempo no hay condiciones para retomar, queda para C
    BLINK_AFTER_RESUME_S = 2.0

    def __init__(self, ctrl, orientations=None, save_orientation=None, saved_zero=None, save_zero=None, walk=None):
        self.ctrl = ctrl
        self.indices = {channel: ctrl.args.channels.index(channel) for channel in range(4)}
        self.calibrating = False
        self.selected = 0
        self.reference = None
        self.reference_confirmed = False
        self.saved_zero = dict(saved_zero or {})
        self.boot_recovery_pending = bool(self.saved_zero)
        self.boot_stable_since = None
        self.save_zero = save_zero
        self.positions = {}
        self.directions = {}
        self.orientations = dict(orientations or {})
        self.directions.update({channel: pwm * encoder for channel, (pwm, encoder) in self.orientations.items()})
        self.save_orientation = save_orientation
        self.orientation_channel = None
        self.orientation_motion = None
        self.orientation_button = None
        self.orientation_travel = 0.0
        self.regulator = None
        self.target_rpm = None
        self.button = None
        self.last_button = None
        self.started = None
        self.jog_start = None
        self.waiting_repeat = False
        self.keyboard = False
        self.jog_speed = self.JOG_SPEED
        self.return_waiting = False
        self.return_progress = None
        self.walk = walk
        self.group = None
        self.gap_covered = {}           # canal -> segundos del corte ya contados en gap_pred/gap_travel
        self.gap_travel = {}            # canal -> incertidumbre (°) de la posición estimada durante un corte
        self.gap_pred = {}              # canal -> giro estimado (°, sentido del encoder) durante el corte
        self.gap_since = {}
        self.gap_reject = {}            # canal -> desde cuándo se rechaza la lectura de vuelta
        self.last_rpm = {}
        self.last_track = None
        self.wheel = None               # WheelGait de la pestaña ANDAR (lo asigna el servidor)
        self.gyro_z = lambda: None      # IMU para ANDAR (lo asigna el servidor), o None
        self.distance_cm = lambda: None # ultrasonido (cm) si la lectura es válida, o None
        self.failure = None             # último fallo de un movimiento (para retomarlo)
        self.on_failure = None          # callback(registro) del servidor: log en disco
        self.blink_until = -math.inf

    def stop(self, message):
        if self.probing() and self.jog_start is not None:
            self.orientation_travel += self.positions[self.selected][1] - self.jog_start
            self.record_orientation(self.orientation_travel)
        if self.failure is not None:
            self.failure['auto_at'] = None      # Espacio u otra parada: sin reintento automático
            self.failure['acknowledged'] = True
        self.button = None
        self.return_waiting = False
        self.return_progress = None
        if self.wheel is not None and self.wheel.phase is not None:
            self.wheel.phase = None
        if self.walk:
            self.walk.started = None
        self.regulator = self.target_rpm = None
        self.ctrl.stop(message)

    def state(self):
        return {'configured': self.reference_confirmed, 'calibrating': self.calibrating,
                'selected_channel': self.selected, 'moving': self.button is not None,
                'speed_limit': self.ctrl.args.limit, 'orientation_channel': self.orientation_channel,
                'saved_zero': bool(self.saved_zero),
                'preview_zero': self.reference is not None and not self.reference_confirmed,
                'orientation_ready': self.orientation_motion is not None}

    def probing(self):
        return (self.button in self.JOG_BUTTONS and self.keyboard
                and self.orientation_channel == self.selected)

    def reset_orientation_probe(self, button=None):
        self.orientation_button = button
        self.orientation_travel = 0.0
        self.orientation_motion = None

    def record_orientation(self, travel):
        if abs(travel) >= self.PROBE_MIN_TRAVEL_DEG:
            encoder = 1 if travel > 0 else -1
            self.orientation_motion = (self.JOG_BUTTONS[self.orientation_button], encoder)
        else:
            self.orientation_motion = None

    def servo_calibration(self, channel, now, rpm):
        orientation = self.orientations.get(channel)
        position = self.positions.get(channel)
        valid = rpm is not None and position is not None and now - position[2] <= self.MAX_FEEDBACK_AGE
        relative = None
        if valid and self.reference is not None:
            # 19/12: lo que se publica (TUI, app) va envuelto a ±180°: tras una vuelta es -5°, no -5 ± 360.
            # Por dentro se sigue usando joint_angle() sin envolver (cuenta las vueltas).
            relative = self.joint_angle(channel)
            if not -180.0 < relative <= 180.0:
                relative = (relative + 180.0) % 360.0 - 180.0
        return {'angle_relative_deg': relative, 'orientation_calibrated': orientation is not None,
                'rpm_forward': rpm * orientation[1] if rpm is not None and orientation else None,
                'target_rpm': self.target_rpm[1] if self.button is not None and self.target_rpm
                and self.target_rpm[0] == channel else None}

    def joint_angle(self, channel):
        encoder_sign = self.orientations.get(channel, (1, 1))[1]
        return encoder_sign * (self.positions[channel][1] - self.reference[channel]) / self.MOTOR_TO_JOINT_RATIO

    def start_walk(self, now, mode='walk'):
        with self.ctrl.lock:
            if self.button == 'WALK_REAL':
                return
            if self.ctrl.armed or self.ctrl.fault or getattr(self.ctrl.args, 'uncalibrated_channels', []):
                raise ValueError('WALK: comprueba los neutros y deja primero los motores desarmados.')
            if not self.reference_confirmed or len(self.orientations) != 4:
                raise ValueError('WALK requiere el cero ACTIVO y las cuatro orientaciones guardadas.')
            healthy = self.track(now)
            if not self.reference_confirmed or len(healthy) != 4 or any(abs(rpm) > 4 for rpm in healthy.values()):
                raise ValueError('WALK requiere cuatro lecturas fiables en reposo.')
            self.walk.prepare({channel: self.joint_angle(channel) for channel in self.indices},
                              self.orientations, now, mode)
            self.failure = None
            self.button = 'WALK_REAL'
            self.walk_glitch = None
            self.keyboard = True
            self.ctrl.armed = True
            self.ctrl.rpm_control = True
            self.ctrl.last_ui = self.ctrl.last_command = now
            self.ctrl.message = f'{self.walk.state()["title"]} en el soporte. Espacio para parar.'

    def start_wheel(self, now, walk=True):
        """Pestaña ANDAR: P (solo pose) o W (pose, calibrar IMU y andar). Mueve los cuatro motores a la vez."""
        with self.ctrl.lock:
            if self.wheel is None:
                raise ValueError('Andar: servidor sin la pestaña ANDAR.')
            if self.button is not None:
                raise ValueError('Andar: para primero el movimiento actual (Espacio).')
            if self.ctrl.armed or self.ctrl.fault or getattr(self.ctrl.args, 'uncalibrated_channels', []):
                raise ValueError('Andar: comprueba los neutros y deja primero los motores desarmados.')
            if not self.reference_confirmed or len(self.orientations) != 4:
                raise ValueError('Andar requiere el cero ACTIVO (pestaña CERO) y las cuatro orientaciones.')
            healthy = self.track(now)
            if len(healthy) != 4 or any(abs(rpm) > 4 for rpm in healthy.values()):
                raise ValueError('Andar requiere cuatro lecturas fiables en reposo.')
            self.wheel.start({c: self.joint_angle(c) for c in self.indices}, now, walk)
            self.failure = None
            self.button = 'WHEEL'
            self.walk_glitch = None
            self.keyboard = True
            self.regulator = self.target_rpm = None
            self.ctrl.armed = True
            self.ctrl.rpm_control = False
            self.ctrl.last_ui = self.ctrl.last_command = now
            self.ctrl.message = f'{self.wheel.config()["title"]}: {self.wheel.detail}. Espacio para parar.'

    def step_wheel(self, healthy, now, walk_alive):
        if not walk_alive:
            self.stop('ANDAR detenido: se perdió la TUI (pestaña ANDAR cerrada).')
            return
        if not self.reference_confirmed:
            self.stop('ANDAR detenido: cero perdido. Pestaña CERO: R.')
            return
        if len(healthy) != 4:
            # 19/12 (tarde): con bajo voltaje un servo deja de dar señal un rato. En ANDAR se espera en
            # neutro hasta WHEEL_GLITCH_SECONDS (antes 0,25 s) y se sigue con la misma vuelta.
            first = getattr(self, 'walk_glitch', None)
            self.walk_glitch = now if first is None else first
            self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
            self.ctrl.last_ui = self.ctrl.last_command = now
            lost = ', '.join(f'PCA{c}' for c in self.indices if c not in healthy)
            if now - self.walk_glitch > self.WHEEL_GLITCH_SECONDS:
                self.log_event(f'ANDAR detenido: feedback no fiable en {lost}.', modo='andar', **self.wheel.state())
                self.stop(f'ANDAR detenido: feedback no fiable en {lost}.')
                return
            self.wheel.pause(now)
            self.ctrl.message = (f'{self.wheel.config()["title"]} | esperando el feedback de {lost} '
                                 f'({now - self.walk_glitch:.1f} s) | Espacio para parar.')
            return
        self.walk_glitch = None
        angles = {c: self.joint_angle(c) for c in self.indices}
        try:
            self.wheel.distance = self.distance_cm()
            commands = self.wheel.update(angles, self.gyro_z(), now)
        except ValueError as exc:
            self.log_event(str(exc), modo='andar', **self.wheel.state())
            self.stop(str(exc))
            return
        if self.wheel.done:
            self.stop(self.wheel.detail)
            return
        self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
        limit = self.ctrl.args.limit
        for channel, command in commands.items():
            self.ctrl.speeds[self.indices[channel]] = max(-limit, min(limit, command * self.orientations[channel][0]))
        self.ctrl.last_ui = self.ctrl.last_command = now
        self.ctrl.message = f'{self.wheel.config()["title"]} | {self.wheel.detail} | Espacio para parar.'

    def fail(self, message, now, auto=True):
        """Parada por fallo de un movimiento: registra dónde, y prepara el reintento desde ahí."""
        walking = self.walk is not None and self.walk.started is not None and not self.walk.done
        if walking and self.walk.near_end():
            # Fallo en el tramo final: se da por completado (LED verde), sin log de fallo ni reintento.
            where = f'{self.walk.waypoint + 1}/{len(self.walk.waypoints)}'
            title = self.walk.state()['title']
            self.walk.done = True
            self.walk.detail = f'{title} completado.'
            self.stop(f'{title} completado (waypoint {where}; aviso tolerado: {message})')
            self.failure = None
            return
        snapshot = self.walk.snapshot() if walking else None
        previous = self.failure
        key = lambda s: (s['mode'], s['segment'], s['waypoint']) if s else None
        retries = previous['retries'] if previous and key(previous['snapshot']) == key(snapshot) else 0
        angles = ({c: round(self.joint_angle(c), 2) for c in self.indices if c in self.positions}
                  if self.reference is not None else {})
        self.stop(message)
        can_retry = auto and snapshot is not None and retries < self.MAX_AUTO_RETRIES
        self.failure = {'snapshot': snapshot, 'message': message, 'retries': retries, 'since': now,
                        'auto_at': now + self.RETRY_DELAY_S if can_retry else None,
                        'acknowledged': False, 'resumed': False}
        if snapshot is not None:
            hint = (f' | Reintento {retries + 1}/{self.MAX_AUTO_RETRIES} en {self.RETRY_DELAY_S:g} s '
                    f'(Espacio lo cancela)' if can_retry else ' | C: continuar desde aquí')
            self.ctrl.message = message + hint
        if self.on_failure is not None:
            waypoints = snapshot['waypoints'] if snapshot else []
            self.on_failure({
                'hora': datetime.now().isoformat(timespec='milliseconds'), 'mensaje': message,
                'modo': snapshot and snapshot['mode'], 'fase': snapshot and snapshot['phase'],
                'segmento': snapshot and snapshot['segment'], 'detalle': snapshot and snapshot['detail'],
                'waypoint': snapshot['waypoint'] + 1 if snapshot and waypoints else None,
                'waypoints': len(waypoints),
                'objetivo_deg': {str(c): round(v, 2) for c, v in (snapshot or {}).get('targets', {}).items()},
                'angulos_deg': {str(c): v for c, v in angles.items()},
                'reintentos_previos': retries, 'reintento_automatico': can_retry})

    def resume_walk(self, now, auto=False):
        """Retoma el movimiento del último fallo desde donde falló (C en la TUI o reintento automático).
        Con auto=True devuelve False si aún no se puede (en vez de lanzar el error)."""
        with self.ctrl.lock:
            failure = self.failure
            if not failure or not failure.get('snapshot'):
                raise ValueError('No hay ningún fallo del que continuar.')
            problem = None
            if self.button is not None:
                problem = 'Para el movimiento actual antes de continuar.'
            elif self.ctrl.armed or self.ctrl.fault or getattr(self.ctrl.args, 'uncalibrated_channels', []):
                problem = 'Continuar: revisa el estado del servidor (motores armados o fallo de hardware).'
            elif not self.reference_confirmed:
                problem = 'Continuar: no hay cero activo. Pestaña CERO: R (o G) y luego C.'
            else:
                healthy = self.track(now)
                if (not self.reference_confirmed or len(healthy) != 4
                        or any(abs(rpm) > 4 for rpm in healthy.values())):
                    problem = 'Continuar: espera a que las cuatro patas estén quietas y con lectura fiable.'
            if problem:
                if auto:
                    return False
                raise ValueError(problem)
            snapshot = failure['snapshot']
            self.walk.resume(snapshot, {c: self.joint_angle(c) for c in self.indices}, now)
            failure['retries'] = failure['retries'] + 1 if auto else 0
            failure['auto_at'] = None
            failure['resumed'] = True
            self.blink_until = now + self.BLINK_AFTER_RESUME_S
            self.button = 'WALK_REAL'
            self.walk_glitch = None
            self.keyboard = True
            self.ctrl.armed = True
            self.ctrl.rpm_control = True
            self.ctrl.last_ui = self.ctrl.last_command = now
            how = f'reintento {failure["retries"]}/{self.MAX_AUTO_RETRIES}' if auto else 'continuar (C)'
            self.ctrl.message = f'Retomando {self.walk.state()["title"]} desde {self.walk.detail} ({how}).'
            return True

    def blinking(self, now):
        """NeoPixel en rojo parpadeando: fallo sin atender o recién retomado."""
        failure = self.failure
        if failure is None:
            return False
        pending = not failure['resumed'] and not failure['acknowledged'] and failure['snapshot'] is not None
        return pending or now < self.blink_until

    def failure_state(self):
        failure = self.failure
        if failure is None:
            return None
        snapshot = failure['snapshot'] or {}
        return {'message': failure['message'], 'mode': snapshot.get('mode'), 'detail': snapshot.get('detail'),
                'retries': failure['retries'], 'max_retries': self.MAX_AUTO_RETRIES,
                'auto_pending': failure['auto_at'] is not None, 'resumed': failure['resumed'],
                'can_resume': bool(snapshot) and self.button is None}

    def step_walk(self, healthy, now, walk_alive):
        if not walk_alive:
            self.fail('WALK detenido: se perdió la TUI.', now, auto=False)
            return
        if not self.reference_confirmed:
            self.fail('WALK detenido: se perdió el feedback articular (cero perdido).', now, auto=False)
            return
        if len(healthy) != 4:
            # Un pico aislado del feedback no para la marcha: neutro y espera. Si el canal no vuelve
            # en WALK_GLITCH_SECONDS se para; si falta más de MAX_FEEDBACK_AGE además se pierde el cero.
            first = getattr(self, 'walk_glitch', None)
            self.walk_glitch = now if first is None else first
            self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
            self.regulator = self.target_rpm = None
            if now - self.walk_glitch > self.WALK_GLITCH_SECONDS:
                lost = ', '.join(f'PCA{c}' for c in self.indices if c not in healthy)
                self.fail(f'WALK detenido: feedback no fiable en {lost} durante más de '
                          f'{self.WALK_GLITCH_SECONDS:g} s.', now)
            return
        self.walk_glitch = None
        angles = {channel: self.joint_angle(channel) for channel in self.indices}
        try:
            self.walk.feed_imu(self.gyro_z(), now)        # 20/12: rumbo con la IMU en la subida
            self.walk.distance = self.distance_cm()         # 20/12: el avance para a < 20 cm de la contrahuella
            move = self.walk.update(angles, now)
        except ValueError as exc:
            self.fail(str(exc), now)
            return
        if self.walk.done:
            self.stop(self.walk.detail)
            self.failure = None
            return
        if self.walk.pulsing():
            self.step_walk_pulses(now, healthy)
            return
        self.ctrl.rpm_control = True
        self.ctrl.message = f'{self.walk.state()["title"]} | {self.walk.detail} | Espacio para parar.'
        if move is None:
            self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
            self.regulator = self.target_rpm = None
            return
        channel, direction = move
        signed = self.walk.error(channel, angles[channel])
        error = abs(signed)
        limit = self.walk.speed_cap()
        regulate = True
        if self.walk.clean:
            # rpm del encoder -> °/s de articulación (6 °/s por rpm, reducción 3, signo del encoder)
            joint_speed = healthy[channel] * 6 / self.MOTOR_TO_JOINT_RATIO * self.orientations[channel][1]
            limit, hold, regulate = self.walk.clean_drive(signed, joint_speed, now, channel, angles[channel])
            if hold:
                self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
                self.regulator = self.target_rpm = None
                self.ctrl.last_ui = self.ctrl.last_command = now
                return
        speed = (limit if not regulate else min(self.walk.move_speed(error), limit)) \
            * direction * self.orientations[channel][0]
        self.drive(channel, speed, now, healthy[channel], regulate=regulate, actuator_limit=limit)

    def step_walk_pulses(self, now, healthy=None):
        """20/12 (usuario): avance de climb_n con los pulsos alternos de la pestaña PULSO (dos motores a la
        vez, sin regulador). WalkCycle decide cuándo parar (ultrasonido) y cuenta los ciclos."""
        key = (self.walk.started, self.walk.segment)
        if getattr(self, 'walk_pulse_key', None) != key:
            spec = self.walk.PULSE_ADVANCE
            hips = (spec['hip'][0] * spec['hip'][2], spec['hip'][1])
            knees = (spec['knee'][0] * spec['knee'][2], spec['knee'][1])
            self.pulse_plan, self.pulse_repeat = self.pulse_plan_for(spec, hips, knees)
            # 20/12 (noche, prueba real: «se espatarraba, desacompasado»): tras andar, las patas quedan en
            # la postura final de la marcha, asimétrica (caderas −4° / −14°, rodillas +5° / 0°), y el empuje
            # es RELATIVO. Cada ciclo empieza ahora por la compensación (rodillas −5°, caderas 0°, ángulos
            # fijos): el primer empuje sale de la postura simétrica, como en la pestaña PULSO.
            first = next(i for i, step in enumerate(self.pulse_plan) if step[3] == 'pausa entre pulsos') + 1
            self.pulse_plan = self.pulse_plan[first:] + self.pulse_plan[:first]
            self.pulse_stage, self.pulse_since, self.pulse_targets, self.pulse_late = 0, now, None, []
            self.walk_pulse_key = key
        self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
        self.ctrl.rpm_control = False
        self.regulator = self.target_rpm = None
        self.ctrl.last_ui = self.ctrl.last_command = now
        while True:
            name = self.pulse_steps(now, healthy)
            if name is not None:
                break
            try:
                self.walk.pulse_cycle_done(now)
            except ValueError as exc:
                self.fail(str(exc), now)
                return
            if not self.walk.pulsing():                    # sin sensor: tras los ciclos fijos, la subida
                self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
                self.walk_pulse_key = None
                return
            self.pulse_stage, self.pulse_since, self.pulse_targets = 0, now, None
        self.ctrl.message = f'{self.walk.state()["title"]} | {self.walk.detail} | {name} | Espacio para parar.'

    def gap_rates(self, channel, index):
        """(mínima, máxima) velocidad creíble (°/s, sentido del encoder) mientras falta la lectura.

        19/12 (tarde): incluye SIEMPRE «parado»: con bajo voltaje el servo se apaga un instante y deja de
        girar, y antes se suponía que seguía a la misma velocidad (cero perdido en plena marcha). El
        máximo es lo que llevaba (±30 %) o lo que pide el mando, más un margen."""
        command = self.ctrl.speeds[index]
        measured = self.last_rpm.get(channel, 0.0) * 6
        pwm, encoder = self.orientations.get(channel, (None, None))
        commanded = command * self.FULL_SCALE_RPM * 6
        speeds = [0.0, measured * (1 - self.GAP_SPEED_UNCERTAINTY), measured * (1 + self.GAP_SPEED_UNCERTAINTY)]
        speeds += [commanded, -commanded] if pwm is None else [commanded * pwm * encoder]
        margin = self.GAP_MARGIN_DEG_S if command else self.GAP_REST_MARGIN_DEG_S
        return min(speeds) - margin, max(speeds) + margin

    def log_event(self, message, **extra):
        if self.on_failure is not None:
            self.on_failure({'hora': datetime.now().isoformat(timespec='milliseconds'), 'mensaje': message, **extra})

    def track(self, now):
        healthy = {}
        dt = 0.0 if self.last_track is None else max(0.0, min(.5, now - self.last_track))
        self.last_track = now
        for channel, index in self.indices.items():
            angle, rpm, age = self.ctrl.hw.feedback[index].read(now)
            # La posición se sigue con el ángulo aunque falten las rpm un momento (huecos del
            # encoder cerca de 0/360°); las rpm solo deciden si el canal está sano.
            if angle is None or not math.isfinite(angle) or age > self.MAX_FEEDBACK_AGE:
                if channel in self.positions:
                    low, high = self.gap_rates(channel, index)
                    if channel not in self.gap_since:
                        # Lo que no se llegó a contar entre la última lectura y este primer tick sin ella.
                        lag = min(max(0.0, now - self.positions[channel][2]), self.MAX_FEEDBACK_AGE)
                        self.gap_since[channel] = self.positions[channel][2]
                        self.gap_pred[channel] = low * lag          # recorrido mínimo posible (°)
                        self.gap_travel[channel] = high * lag       # recorrido máximo posible (°)
                        self.gap_covered[channel] = lag
                    self.gap_pred[channel] += low * dt
                    self.gap_travel[channel] += high * dt
                    self.gap_covered[channel] = self.gap_covered.get(channel, 0.0) + dt
                continue
            previous, position, seen = self.positions.get(channel, (angle, 0.0, now))
            elapsed = now - seen
            low = self.gap_pred.pop(channel, 0.0)
            high = self.gap_travel.pop(channel, 0.0)
            covered = self.gap_covered.pop(channel, 0.0)
            self.gap_since.pop(channel, None)
            if elapsed > self.MAX_FEEDBACK_AGE and channel in self.positions and elapsed > covered:
                # 19/12 (noche): si este bucle no se ejecutó durante parte del corte (servidor atascado
                # ~0,5 s), ese tiempo no se había contado: el margen era 0 y se perdía el cero de PCA3.
                rate_low, rate_high = self.gap_rates(channel, index)
                low += rate_low * (elapsed - covered)
                high += rate_high * (elapsed - covered)
            reason, travel = None, math.inf
            if elapsed > self.MAX_FEEDBACK_AGE and channel in self.positions:
                # Vueltas compatibles con la lectura dentro de [mínimo, máximo] recorrido posible.
                base = (angle - previous + 180) % 360 - 180
                fits = [base + 360 * k for k in range(-6, 7)
                        if low - self.GAP_SPIKE_DEG <= base + 360 * k <= high + self.GAP_SPIKE_DEG]
                if len(fits) == 1:
                    self.gap_reject.pop(channel, None)
                    self.positions[channel] = (angle, position + fits[0], now)
                    if rpm is not None and math.isfinite(rpm) and abs(rpm) <= 200:
                        healthy[channel] = rpm
                        self.last_rpm[channel] = rpm
                    continue
                if not fits:
                    first = self.gap_reject.setdefault(channel, now)
                    if now - first <= self.GAP_REJECT_S:
                        self.gap_pred[channel], self.gap_travel[channel] = low, high   # pico: otra lectura
                        self.gap_covered[channel] = elapsed
                        self.gap_since[channel] = seen
                        continue
                    # 19/12: antes se quedaba rechazando para siempre (motores 2 y 4 sin posición).
                    self.gap_reject.pop(channel, None)
                    reason = 'no cuadra'
                else:
                    reason = 'ambigua'
                travel = high - low
            if elapsed > self.MAX_FEEDBACK_AGE:
                if self.orientation_channel == channel:
                    self.reset_orientation_probe()
                    if self.probing():
                        self.jog_start = None
                        self.stop('Orientación interrumpida: mueve el motor de nuevo.')
                if self.reference is not None:
                    self.reference = None
                    self.reference_confirmed = False
                    why = (f'Cero perdido en PCA{channel}: tras {elapsed:.2f} s sin señal la posición no cuadra '
                           f'(se movió más de lo posible). Extiende las patas y pulsa R.' if reason == 'no cuadra' else
                           f'Cero perdido en PCA{channel}: {elapsed:.2f} s sin señal de feedback '
                           f'(pudo girar {travel:.0f}° de motor: más de una vuelta posible). Extiende las patas y pulsa R.')
                    self.log_event(why, canal=channel, corte_s=round(elapsed, 3),
                                   incertidumbre_deg=round(travel, 1) if math.isfinite(travel) else None,
                                   movimiento=self.button, mando=round(self.ctrl.speeds[index], 3))
                    if self.button is not None:
                        self.stop(why)
                    else:
                        self.ctrl.message = why
                position, previous = 0.0, angle
            delta = (angle - previous + 180) % 360 - 180
            if abs(delta) > 1200 * elapsed + 4:
                continue
            self.positions[channel] = (angle, position + delta, now)
            if rpm is not None and math.isfinite(rpm) and abs(rpm) <= 200:
                healthy[channel] = rpm
                self.last_rpm[channel] = rpm
        return healthy

    def event(self, event, now):
        if event.get('reconocido') is not True:
            return
        button = event.get('boton')
        repeat = event.get('repeticion') is True
        with self.ctrl.lock:
            if self.button is not None and self.keyboard:
                if button in ('BTN_PLAY', 'BTN_5'):
                    self.stop('Parada solicitada por IR.')
                return
            if (self.button is not None and self.button == button
                    and now - self.last_button <= self.HOLD_SECONDS):
                self.last_button = now
                self.waiting_repeat = False
                return
            if repeat:
                return
            if button in ('BTN_PLAY', 'BTN_5'):
                self.stop('Parada solicitada por IR.')
            elif button == 'BTN_CH':
                self.calibrating = not self.calibrating
                self.stop('Calibración IR: 1–4 selecciona, << / >> mueve, EQ guarda.'
                          if self.calibrating else 'Calibración IR cerrada.')
            elif self.calibrating and button in ('BTN_1', 'BTN_2', 'BTN_3', 'BTN_4'):
                self.selected = int(button[-1]) - 1
                self.stop(f'Calibración IR: PCA{self.selected} seleccionado.')
            elif self.calibrating and button == 'BTN_EQ':
                self.capture(now)
            elif (self.calibrating and button in self.JOG_BUTTONS) or (not self.calibrating and button == 'BTN_0'):
                self.start(button, now)
            elif self.button is not None:
                self.stop('Parada IR: se pulsó otro botón.')

    # 20/12/2026 (usuario), pestaña PULSO de la TUI: cada INTRO, pulso corto de las dos caderas a la vez,
    # pausa, pulso corto de las dos rodillas a la vez y pausa. Sin retorno a cero (lo quitó el usuario).
    # Lazo abierto: mando fijo durante el tiempo del pulso, en sentido articular (+ = ángulo +).
    PULSE_HIPS, PULSE_KNEES = (0, 1), (2, 3)
    PULSE_GAP_S = .3
    # 20/12: con until_cm, repite ciclos hasta que el ultrasonido marque < until_cm PULSE_NEAR_SAMPLES
    # lecturas seguidas (para en ese momento, aunque sea a mitad de ciclo); como mucho PULSE_MAX_CYCLES.
    PULSE_NEAR_SAMPLES = 3
    PULSE_MAX_CYCLES = 40
    # 20/12 (usuario): con repeat, pulsos seguidos y rápidos hasta Espacio (pausa PULSE_FAST_GAP_S).
    PULSE_FAST_GAP_S = .1
    # 20/12 (usuario: «una rodilla acaba distinta a la otra»): el pulso ya no es por tiempo sino por ángulo.
    # Cada motor del grupo gira `deg` grados de articulación al mando pedido y se para él solo al llegar
    # (a PULSE_REACH_DEG, por la inercia); si alguno no llega en PULSE_MOVE_TIMEOUT_S se sigue sin él.
    # Un corte del feedback de menos de PULSE_GLITCH_S deja los motores en neutro y espera, sin cancelar.
    PULSE_REACH_DEG = 3.0
    PULSE_MOVE_TIMEOUT_S = 1.5
    PULSE_GLITCH_S = .5
    # 20/12 (usuario, botón «Subir» de la tablet): empuje y compensación alternos sin fin (hasta Parar),
    # con PULSE_BETWEEN_S entre un pulso y el siguiente.
    PULSE_BETWEEN_S = .5
    # 20/12 (noche, «la cadera se mueve de más y van a descompás»): en los tramos a ángulo fijo, (1) se suelta
    # el motor si con su velocidad llegará a la meta en PULSE_LEAD_S (la inercia hace el resto, no se pasa) y
    # (2) las dos patas van acompasadas: la que va por delante baja el mando en proporción a lo que le queda
    # frente a la otra (mínimo PULSE_SYNC_MIN del mando).
    PULSE_LEAD_S = .12
    PULSE_SYNC_MIN = .35

    def start_pulse(self, now, pulse):
        def group(key):
            try:
                speed, deg, sign = (float(v) for v in pulse[key])
            except (KeyError, TypeError, ValueError):
                raise ValueError('Pulso: parámetros no válidos.')
            if not (self.MIN_JOG_SPEED <= speed <= 1.0 and (deg == 0 or 2 <= deg <= 180) and sign in (1.0, -1.0)):
                raise ValueError('Pulso: mando 2–100 %, ángulo 0 o 2–180°, sentido ±1.')
            return speed * sign, deg
        hips, knees = group('hip'), group('knee')
        until = pulse.get('until_cm')
        if until is not None:
            try:
                until = float(until)
            except (TypeError, ValueError):
                raise ValueError('Pulso: distancia no válida.')
            if not 3.0 <= until <= 200.0:
                raise ValueError('Pulso: distancia fuera de 3–200 cm.')
            if self.distance_cm() is None:
                self.stop('Pulso hasta la distancia: el ultrasonido no da lectura válida.')
                return
        if not self.reference_confirmed:
            self.stop('Pulso: sin cero activo (pestaña CERO: G o R).')
            return
        missing = [c for c in self.indices if c not in self.orientations]
        if missing:
            self.stop('Pulso: falta la orientación de ' + ', '.join(f'PCA{c}' for c in missing))
            return
        self.start('PULSE', now, keyboard=True, channels=tuple(self.indices))
        if self.button != 'PULSE':
            return
        self.pulse_plan, self.pulse_repeat = self.pulse_plan_for(pulse, hips, knees)
        self.pulse_stage, self.pulse_since = 0, now
        self.pulse_until, self.pulse_cycle, self.pulse_near = until, 1, 0
        self.pulse_targets, self.pulse_glitch, self.pulse_late = None, None, []

    def pulse_plan_for(self, pulse, hips, knees):
        """Pasos del pulso y si se repite sin fin. hips/knees = (mando con signo, grados)."""
        self.pulse_repeat = bool(pulse.get('repeat'))
        gap = self.PULSE_FAST_GAP_S if self.pulse_repeat else self.PULSE_GAP_S
        # Pasos: (motores, mando con signo, grados o segundos de pausa, nombre, ángulo absoluto o None)
        self.pulse_plan = [(self.PULSE_HIPS, hips[0], hips[1], 'caderas', None),
                           ((), 0.0, gap, 'pausa', None),
                           (self.PULSE_KNEES, knees[0], knees[1], 'rodillas', None),
                           ((), 0.0, gap, 'pausa', None)]
        # 20/12: un grupo con 0° no se mueve (p. ej. pulsos de solo rodillas), y su pausa sobra.
        if hips[1] == 0:
            self.pulse_plan = self.pulse_plan[2:]
        if knees[1] == 0:
            self.pulse_plan = [step for step in self.pulse_plan if step[3] != 'rodillas'][:2]
        to = pulse.get('to')
        if pulse.get('alternate'):
            if to is None:
                raise ValueError('Pulso alterno: faltan los ángulos de compensación.')
            self.pulse_repeat = True
        if to is not None:
            # 20/12 (usuario): pulso de compensación: rodillas y luego caderas A UN ÁNGULO FIJO respecto al
            # cero (p. ej. rodillas −5°, caderas 0°), para deshacer el pulso anterior sin chocar con el escalón.
            try:
                knee_to, hip_to = float(to['knee']), float(to['hip'])
            except (KeyError, TypeError, ValueError):
                raise ValueError('Pulso: ángulos de compensación no válidos.')
            if not (-90 <= knee_to <= 90 and -90 <= hip_to <= 90):
                raise ValueError('Pulso: compensación fuera de ±90°.')
            compensation = [(self.PULSE_KNEES, abs(knees[0]), 0.0, f'rodillas a {knee_to:+g}°', knee_to),
                            ((), 0.0, gap, 'pausa', None),
                            (self.PULSE_HIPS, abs(hips[0]), 0.0, f'caderas a {hip_to:+g}°', hip_to),
                            ((), 0.0, gap, 'pausa', None)]
            push_to = pulse.get('push_to')
            if push_to is not None:
                try:
                    hip_push, knee_push = float(push_to['hip']), float(push_to['knee'])
                except (KeyError, TypeError, ValueError):
                    raise ValueError('Pulso: ángulos de empuje no válidos.')
                if not (-90 <= hip_push <= 90 and -90 <= knee_push <= 90):
                    raise ValueError('Pulso: empuje fuera de ±90°.')
                self.pulse_plan = [(self.PULSE_HIPS, abs(hips[0]), 0.0, f'caderas a {hip_push:+g}°', hip_push),
                                   ((), 0.0, gap, 'pausa', None),
                                   (self.PULSE_KNEES, abs(knees[0]), 0.0, f'rodillas a {knee_push:+g}°', knee_push),
                                   ((), 0.0, gap, 'pausa', None)]
            if pulse.get('alternate'):
                push = [step for step in self.pulse_plan if step[1] or step[3] != 'pausa']
                between = ((), 0.0, self.PULSE_BETWEEN_S, 'pausa entre pulsos', None)
                inner = ((), 0.0, self.PULSE_GAP_S, 'pausa', None)
                moves_push = [step for step in push if step[0]]
                moves_comp = [step for step in compensation if step[0]]
                self.pulse_plan = ([x for m in moves_push for x in (m, inner)][:-1] + [between]
                                   + [x for m in moves_comp for x in (m, inner)][:-1] + [between])
            else:
                self.pulse_plan = compensation
        return self.pulse_plan, self.pulse_repeat

    def pulse_steps(self, now, healthy=None):
        """Avanza el plan de pulsos; devuelve el paso en curso, o None si el plan terminó."""
        while self.pulse_stage < len(self.pulse_plan):
            channels, demand, amount, name, absolute = self.pulse_plan[self.pulse_stage]
            if not channels:                                      # pausa (amount = segundos)
                if now - self.pulse_since < amount:
                    return name
            else:                                                 # giro (amount = grados de articulación)
                if self.pulse_targets is None:
                    if absolute is None:
                        sign = 1 if demand > 0 else -1
                        self.pulse_targets = {c: self.joint_angle(c) + sign * amount for c in channels}
                        self.pulse_signs = {c: sign for c in channels}
                    else:
                        self.pulse_targets = {c: absolute for c in channels}
                        self.pulse_signs = {c: 1 if absolute >= self.joint_angle(c) else -1 for c in channels}
                    self.pulse_since = now
                remaining = {c: (self.pulse_targets[c] - self.joint_angle(c)) * self.pulse_signs[c] for c in channels}
                pending = [c for c in channels if remaining[c] > self.PULSE_REACH_DEG]
                if pending and now - self.pulse_since < self.PULSE_MOVE_TIMEOUT_S:
                    limit = self.ctrl.args.limit
                    longest = max(remaining[c] for c in pending)
                    for channel in pending:
                        scale = 1.0
                        if absolute is not None and healthy is not None:   # solo en la subida (la TUI, igual)
                            if channel in healthy:
                                # rpm del encoder -> °/s de articulación, positivo = hacia la meta
                                toward = (healthy[channel] * 6 / self.MOTOR_TO_JOINT_RATIO
                                          * self.orientations[channel][1] * self.pulse_signs[channel])
                                if toward > 0 and remaining[channel] - toward * self.PULSE_LEAD_S <= self.PULSE_REACH_DEG:
                                    continue                       # frenar antes: llega por inercia
                            scale = max(self.PULSE_SYNC_MIN, remaining[channel] / longest)
                        command = abs(demand) * scale * self.pulse_signs[channel] * self.orientations[channel][0]
                        self.ctrl.speeds[self.indices[channel]] = max(-limit, min(limit, command))
                    return name
                self.pulse_late = [f'PCA{c}' for c in pending]
                self.pulse_targets = None
            self.pulse_stage += 1
            self.pulse_since = now
        return None

    def step_pulse(self, healthy, now, tui_alive):
        if not tui_alive:
            self.stop('Parada: se perdió la conexión con la TUI.')
            return
        self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
        self.ctrl.rpm_control = False
        self.regulator = self.target_rpm = None
        self.ctrl.last_ui = self.ctrl.last_command = now
        if len(healthy) != 4:
            self.pulse_glitch = now if self.pulse_glitch is None else self.pulse_glitch
            if now - self.pulse_glitch > self.PULSE_GLITCH_S:
                lost = ', '.join(f'PCA{c}' for c in self.indices if c not in healthy)
                self.stop(f'Pulso cancelado: feedback no fiable en {lost}.')
            return
        if self.pulse_glitch is not None:
            self.pulse_since += now - self.pulse_glitch          # la espera no cuenta para el tramo
            self.pulse_glitch = None
        until = getattr(self, 'pulse_until', None)
        distance = self.distance_cm() if until is not None else None
        if until is not None:
            self.pulse_near = self.pulse_near + 1 if distance is not None and distance < until else 0
            if self.pulse_near >= self.PULSE_NEAR_SAMPLES:
                self.stop(f'Distancia alcanzada: {distance:.1f} cm < {until:g} cm tras {self.pulse_cycle} ciclos.')
                return
        while True:
            name = self.pulse_steps(now)
            if name is not None:
                break
            # 20/12 (usuario): sin retorno a cero al acabar; el siguiente pulso sale desde donde quede.
            if until is None and not self.pulse_repeat:
                late = f' (no llegó: {", ".join(self.pulse_late)})' if self.pulse_late else ''
                self.stop('Pulso hecho.' + late)
                return
            if until is not None and self.pulse_cycle >= self.PULSE_MAX_CYCLES:
                self.stop(f'Pulsos: {self.PULSE_MAX_CYCLES} ciclos sin bajar de {until:g} cm; parado.')
                return
            self.pulse_cycle += 1
            self.pulse_stage, self.pulse_since, self.pulse_targets = 0, now, None
        self.ctrl.message = f'Pulso: {name}.'
        if self.pulse_repeat and until is None:
            self.ctrl.message = f'Pulsos seguidos | ciclo {self.pulse_cycle} | {name} | Espacio para parar'
        if until is not None:
            sensor = '—' if distance is None else f'{distance:.1f} cm'
            self.ctrl.message = f'Pulsos hasta < {until:g} cm | ciclo {self.pulse_cycle} | {name} | ultrasonido {sensor}'

    def keyboard_command(self, action, now, channel=None, speed=None, pulse=None):
        with self.ctrl.lock:
            if self.button == 'WALK_REAL':
                return
            if action == 'pulse':
                if self.button is not None:
                    self.ctrl.message = 'Pulso: espera a que acabe el movimiento (o Espacio).'
                    return
                self.start_pulse(now, pulse or {})
                return
            if self.button is not None and not self.keyboard:
                self.ctrl.message = 'Para el mando IR antes de mover desde la TUI.'
                return
            if action == 'save':
                self.capture(now, keyboard=True)
            elif action == 'recover':
                self.recover(now)
            elif action in ('sector_previous', 'sector_next'):
                self.select_sector(channel, 1 if action == 'sector_next' else -1, now)
            elif action == 'return':
                if self.button != 'BTN_0':
                    self.start('BTN_0', now, keyboard=True)
            elif action in ('orientation', 'forward', 'backward'):
                self.calibrate_orientation(action, channel, now)
            elif action == 'jog_group':
                self.jog_group(channel, speed, now)
            elif action == 'jog':
                if channel not in self.indices or type(channel) is not int:
                    raise ValueError('Canal de calibración no válido.')
                if type(speed) not in (int, float) or not self.MIN_JOG_SPEED <= abs(speed) <= self.MAX_JOG_SPEED:
                    raise ValueError('Velocidad de calibración fuera del 2–100 %.')
                button = 'BTN_ANTERIOR' if speed < 0 else 'BTN_SIGUIENTE'
                if self.button == button and self.keyboard and self.selected == channel:
                    self.last_button = now
                    self.jog_speed = abs(speed)
                else:
                    self.selected = channel
                    if self.orientation_channel == channel and self.orientation_button != button:
                        self.reset_orientation_probe(button)
                    self.start(button, now, keyboard=True, jog_speed=abs(speed))
            else:
                raise ValueError('Acción de cero no válida.')

    def jog_group(self, channels, speed, now):
        """Pestaña GRABAR, teclas 5 y 6: dos articulaciones a la vez y en el mismo sentido articular
        (orden + => ángulo +, con la orientación guardada de cada motor). Mando en lazo abierto."""
        if (not isinstance(channels, (list, tuple)) or not 1 <= len(channels) <= 4
                or any(type(c) is not int or c not in self.indices for c in channels)
                or len(set(channels)) != len(channels)):
            raise ValueError('Grupo de motores no válido.')
        if type(speed) not in (int, float) or not self.MIN_JOG_SPEED <= abs(speed) <= self.MAX_JOG_SPEED:
            raise ValueError('Velocidad de ajuste fuera del 2–100 %.')
        missing = [c for c in channels if c not in self.orientations]
        if missing:
            self.ctrl.message = 'Mover juntos requiere la orientación de ' + ', '.join(f'PCA{c}' for c in missing)
            return
        group = tuple(sorted(channels))
        sign = 1 if speed > 0 else -1
        if self.button == 'JOG_GROUP' and self.keyboard and self.group == (group, sign):
            self.last_button = now
            self.jog_speed = abs(speed)
            return
        self.selected = group[0]
        self.start('JOG_GROUP', now, keyboard=True, jog_speed=abs(speed), channels=group)
        if self.button == 'JOG_GROUP':
            self.group = group, sign
            self.ctrl.message = 'Moviendo ' + ' + '.join(f'motor {c + 1}' for c in group) + '.'

    def calibrate_orientation(self, action, channel, now):
        if type(channel) is not int or channel not in self.indices:
            raise ValueError('Canal de calibración no válido.')
        if self.button is not None or self.ctrl.armed:
            self.stop('Orientación: espera a que el motor se pare.')
            return
        if action == 'orientation':
            self.orientation_channel = None if self.orientation_channel == channel else channel
            self.reset_orientation_probe()
            self.ctrl.message = ('Mueve el motor y pulsa A si fue adelante o B si fue atrás.'
                                 if self.orientation_channel is not None else 'Calibración de orientación cerrada.')
            return
        if self.orientation_channel != channel:
            self.ctrl.message = 'Pulsa O para calibrar la orientación del motor seleccionado.'
            return
        if self.orientation_motion is None:
            self.ctrl.message = 'Da más toques con la misma flecha hasta que aparezca «A/B listo».'
            return
        healthy = self.track(now)
        if channel not in healthy or abs(healthy[channel]) > 4:
            self.ctrl.message = 'Orientación: espera una lectura fiable con el motor parado.'
            return
        sign = 1 if action == 'forward' else -1
        pwm, encoder = (sign * direction for direction in self.orientation_motion)
        if self.save_orientation is not None:
            self.save_orientation(channel, pwm, encoder)
        self.orientations[channel] = (pwm, encoder)
        self.directions[channel] = pwm * encoder
        self.orientation_channel = None
        self.reset_orientation_probe()
        self.ctrl.message = f'PCA{channel}: adelante y atrás calibrados.'

    def capture(self, now, keyboard=False):
        key = 'G' if keyboard else 'EQ'
        if self.button is not None or self.ctrl.armed:
            self.stop(f'Cero: espera a que se paren las patas y pulsa {key} de nuevo.')
            return
        healthy = self.track(now)
        if len(healthy) != 4 or any(abs(rpm) > 4 for rpm in healthy.values()):
            self.ctrl.message = 'Cero: hacen falta cuatro lecturas fiables en reposo.'
            return
        phases = {channel: self.positions[channel][0] for channel in healthy}
        if self.save_zero is not None:
            self.save_zero(phases)
        self.saved_zero = phases
        self.reference = {channel: self.positions[channel][1] for channel in healthy}
        self.reference_confirmed = True
        self.boot_recovery_pending = False
        self.calibrating = False
        instruction = 'Pulsa 0' if keyboard else 'Mantén 0'
        self.stop(f'Cero guardado. {instruction} para volver.')

    def recover(self, now):
        if self.button is not None or self.ctrl.armed:
            self.stop('Recuperación de cero: espera a que se paren las patas y pulsa R de nuevo.')
            return
        if self.reference_confirmed:
            self.ctrl.message = 'La referencia cero ya está activa.'
            return
        if not self.saved_zero:
            self.ctrl.message = 'No hay un cero guardado. Extiende las patas y pulsa G.'
            return
        healthy = self.track(now)
        if len(healthy) != 4 or any(abs(rpm) > 4 for rpm in healthy.values()):
            self.ctrl.message = 'Recuperar cero requiere cuatro lecturas fiables en reposo.'
            return
        if self.reference is None:
            self.reference = self.reference_from_phases()
            self.boot_recovery_pending = False
            self.ctrl.message = 'Revisa los ángulos. [ / ] cambia sector; pulsa R para confirmar.'
            return
        self.reference_confirmed = True
        self.boot_recovery_pending = False
        self.stop('Cero recuperado. Pulsa 0 si quieres volver a la postura guardada.')

    def reference_from_phases(self):
        reference = {}
        for channel, zero_phase in self.saved_zero.items():
            phase, position, _ = self.positions[channel]
            offset = (phase - zero_phase + 180) % 360 - 180
            reference[channel] = position - offset
        return reference

    def select_sector(self, channel, step, now):
        if type(channel) is not int or channel not in self.indices:
            raise ValueError('Canal de recuperación no válido.')
        if self.reference_confirmed or not self.saved_zero:
            self.ctrl.message = 'El sector se elige al recuperar un cero guardado.'
            return
        if self.button is not None or self.ctrl.armed:
            self.ctrl.message = 'Para las patas antes de elegir el sector.'
            return
        healthy = self.track(now)
        if len(healthy) != 4 or any(abs(rpm) > 4 for rpm in healthy.values()):
            self.ctrl.message = 'Para elegir el sector hacen falta cuatro lecturas fiables en reposo.'
            return
        if self.reference is None:
            self.reference = self.reference_from_phases()
        self.boot_recovery_pending = False
        position = self.positions[channel][1]
        sign = self.orientations.get(channel, (1, 1))[1]
        revolution = self.ENCODER_TURN_DEG * self.MOTOR_TO_JOINT_RATIO
        offset = position - self.reference[channel] + step * sign * self.ENCODER_TURN_DEG
        self.reference[channel] = position - ((offset + revolution / 2) % revolution - revolution / 2)
        self.ctrl.message = f'PCA{channel}: sector cambiado. Comprueba el ángulo y confirma con R.'

    def preview_at_boot(self, healthy, now):
        if self.ctrl.armed or len(healthy) != 4 or any(abs(rpm) > 4 for rpm in healthy.values()):
            self.boot_stable_since = None
            return
        if self.boot_stable_since is None:
            self.boot_stable_since = now
        if now - self.boot_stable_since >= self.BOOT_STABLE_SECONDS:
            self.reference = self.reference_from_phases()
            self.boot_recovery_pending = False

    def start(self, button, now, keyboard=False, jog_speed=JOG_SPEED, channels=None):
        if self.ctrl.fault or getattr(self.ctrl.args, 'uncalibrated_channels', []):
            self.stop('Movimiento bloqueado: revisa los neutros y el estado del servidor.')
            return
        if self.ctrl.armed and self.button is None:
            self.ctrl.message = 'Pulsa Espacio para parar antes de mover desde la calibración.'
            return
        healthy = self.track(now)
        required = self.indices if button == 'BTN_0' else channels or (self.selected,)
        if button == 'BTN_0' and not self.reference_confirmed:
            key = 'R en CERO' if self.saved_zero else 'G' if keyboard else 'CH y EQ'
            self.stop(f'Sin cero activo. Usa {key}.')
            return
        if any(channel not in healthy for channel in required):
            self.stop('Movimiento bloqueado: feedback no fiable.')
            return
        returning = button == 'BTN_0'
        if returning and not keyboard and any(abs(rpm) > 4 for rpm in healthy.values()):
            self.stop('Retorno: espera a que se paren las patas.')
            return
        self.return_waiting = returning and keyboard
        self.return_progress = None
        self.button = button
        self.regulator = self.target_rpm = None
        self.keyboard = keyboard
        self.jog_speed = jog_speed
        self.last_button = self.started = now
        self.jog_start = None
        self.ctrl.armed = True
        self.ctrl.rpm_control = False
        self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
        # En la TUI basta una pulsación. Por IR se siguen exigiendo repeticiones.
        self.waiting_repeat = not keyboard
        self.ctrl.last_ui = self.ctrl.last_command = now
        if keyboard:
            self.ctrl.message = 'Retorno a cero en marcha.' if button == 'BTN_0' else 'Ajustando la articulación.'
        else:
            self.ctrl.message = 'Mantén pulsado el botón IR para mover.'

    def tick(self, now, tui_alive=False, walk_alive=False):
        with self.ctrl.lock:
            if self.button is not None and (not self.ctrl.armed or self.ctrl.fault):
                self.stop(self.ctrl.message)
            failure = self.failure
            if failure is not None and failure['auto_at'] is not None and self.button is None \
                    and now >= failure['auto_at']:
                if not (walk_alive and self.resume_walk(now, auto=True)) \
                        and now - failure['auto_at'] > self.RETRY_WAIT_MAX_S:
                    failure['auto_at'] = None
                    self.ctrl.message = failure['message'] + ' | No se pudo retomar solo: C para continuar.'
                if self.button is not None:
                    return
            if not (self.boot_recovery_pending or self.calibrating or self.orientation_channel is not None
                    or self.reference is not None or self.button is not None):
                return
            healthy = self.track(now)
            if self.boot_recovery_pending:
                self.preview_at_boot(healthy, now)
            if self.button is None:
                return
            if self.button == 'WALK_REAL':
                self.step_walk(healthy, now, walk_alive)
                return
            if self.button == 'WHEEL':
                self.step_wheel(healthy, now, walk_alive)
                return
            if self.button == 'PULSE':
                self.step_pulse(healthy, now, tui_alive)
                return
            timeout = self.TAP_SECONDS if self.waiting_repeat and self.button != 'BTN_0' else self.HOLD_SECONDS
            if self.keyboard and not tui_alive:
                self.stop('Parada: se perdió la conexión con la TUI.')
                return
            if self.keyboard and self.button != 'BTN_0' and now - self.last_button > self.KEYBOARD_TAP_SECONDS:
                self.stop('Ajuste terminado. G guarda el cero.')
                return
            if not self.keyboard and now - self.last_button > timeout:
                self.stop('Parada IR: botón soltado o señal perdida.')
                return
            max_time = self.RETURN_TIMEOUT if self.keyboard and self.button == 'BTN_0' else self.MAX_HOLD_TIME
            if now - self.started > max_time:
                self.stop('Parada: se alcanzó el tiempo máximo de movimiento.')
                return
            if self.waiting_repeat and self.button == 'BTN_0':
                return
            if self.button == 'JOG_GROUP':
                group, sign = self.group
                if any(channel not in healthy for channel in group):
                    self.stop('Ajuste cancelado: feedback no fiable.')
                    return
                self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
                self.ctrl.rpm_control = False
                self.regulator = self.target_rpm = None
                limit = self.ctrl.args.limit
                for channel in group:
                    demand = sign * self.jog_speed * self.orientations[channel][0]
                    self.ctrl.speeds[self.indices[channel]] = max(-limit, min(limit, demand))
                self.ctrl.last_ui = self.ctrl.last_command = now
                return
            if self.button == 'BTN_0':
                if not self.reference_confirmed or len(healthy) != 4:
                    self.stop('Retorno cancelado: feedback no fiable.')
                    return
                self.step_return(healthy, now)
            else:
                channel = self.selected
                if channel not in healthy:
                    self.stop('Ajuste cancelado: feedback no fiable.')
                    return
                if self.jog_start is None:
                    if abs(healthy[channel]) > 4:
                        return
                    self.jog_start = self.positions[channel][1]
                demand = self.JOG_BUTTONS[self.button]
                probing = self.probing()
                orientation = None if probing else self.orientations.get(channel)
                if orientation:
                    demand *= orientation[0]
                travel = self.positions[channel][1] - self.jog_start
                if probing:
                    self.record_orientation(self.orientation_travel + travel)
                if abs(travel) >= self.PROBE_MIN_TRAVEL_DEG and orientation is None:
                    encoder = 1 if travel > 0 else -1
                    if channel not in self.orientations:
                        self.directions[channel] = encoder * demand
                self.drive(channel, demand * self.jog_speed, now, healthy[channel], regulate=not probing)

    def step_return(self, healthy, now):
        if self.return_waiting:
            if any(abs(rpm) > 4 for rpm in healthy.values()):
                if now - self.started > self.RETURN_SETTLE_TIMEOUT:
                    self.stop('Retorno cancelado: las patas no se han parado.')
                return
            self.return_waiting = False

        pending = [(channel, target - self.positions[channel][1])
                   for channel, target in self.reference.items()
                   if abs(target - self.positions[channel][1]) > self.TOLERANCE_DEG]
        if not pending:
            self.stop('Las cuatro patas están en la referencia cero.')
            return
        for channel, _ in pending:
            if channel not in self.directions:
                keys = 'O y las flechas en CERO' if self.keyboard else '<< o >> en modo CH'
                self.stop(f'PCA{channel}: calibra su sentido con {keys}.')
                return

        channel, error = pending[0]
        if self.keyboard:
            progress = self.return_progress
            if progress is None or progress[0] != channel or progress[1] - abs(error) >= self.RETURN_PROGRESS_DEG:
                self.return_progress = channel, abs(error), now
            elif now - progress[2] > self.RETURN_STALL_TIMEOUT:
                self.stop(f'Retorno cancelado: PCA{channel} no avanza hacia cero.')
                return
            self.ctrl.message = f'Retorno a cero: PCA{channel} | {len(pending)} patas pendientes | Espacio para parar.'
        self.drive(channel, math.copysign(self.RETURN_SPEED, error) * self.directions[channel],
                   now, healthy[channel])

    def drive(self, channel, speed, now, measured, regulate=True, actuator_limit=1.0):
        self.ctrl.speeds[:] = [0.0] * len(self.ctrl.speeds)
        limit = min(self.ctrl.args.limit, actuator_limit)
        demand = max(-limit, min(limit, speed))
        self.ctrl.rpm_control = regulate and channel in self.orientations
        self.target_rpm = None
        if self.ctrl.rpm_control:
            direction = 1 if demand > 0 else -1
            pwm, encoder = self.orientations[channel]
            self.target_rpm = (channel, demand * pwm * self.FULL_SCALE_RPM)
            error = abs(demand) - measured * direction * pwm * encoder / self.FULL_SCALE_RPM
            axis = (channel, direction)
            integral, stamp = (self.regulator[1:] if self.regulator and self.regulator[0] == axis
                               else (0.0, now))
            output = abs(demand) + .55 * error + integral
            if (0 < output < limit) or (output >= limit and error < 0) or (output <= 0 and error > 0):
                # Integrador acotado y que se descarga deprisa cuando el motor ya va más rápido
                # de lo pedido, para no acumular mando y soltarlo de golpe.
                gain = 1.4 if error > 0 else 4.0
                integral = max(-.12, min(.12, integral + gain * error * min(.05, now - stamp)))
            self.regulator = axis, integral, now
            demand = direction * max(0.0, min(limit, abs(demand) + .55 * error + integral))
        else:
            self.regulator = None
        self.ctrl.speeds[self.indices[channel]] = demand
        self.ctrl.last_ui = self.ctrl.last_command = now
