"""Pestaña ANDAR: llevar a pose, calibrar IMU y andar con las rodillas girando (modo rueda)."""
import math

import pytest

from eltronico_common.rueda import HIPS, KNEES, MODES, WheelGait, wrap
from test_walk_cycle import ORIENTATIONS, config, prepared


def plant(angles, commands, dt, gain=240.0):
    """Articulación ideal: mando 1 -> 240 °/s (120 rpm de motor / 3)."""
    for c, cmd in commands.items():
        angles[c] += cmd * gain * dt


def test_pose_then_calibrate_then_knees_spin_and_hips_hold():
    gait = WheelGait()
    angles = {0: 3.0, 1: -2.0, 2: 1.0, 3: -1.0}
    gait.start(angles, 0.0, walk=True)
    assert gait.pose[0] == pytest.approx(120) and abs(gait.pose[3]) == pytest.approx(180)   # adelante
    now, phases = 0.0, []
    while now < 30 and gait.phase != 'RUN':
        now += .02
        plant(angles, gait.update(angles, 0.0, now), .02)
        if gait.phase not in phases:
            phases.append(gait.phase)
    assert phases == ['POSE', 'CAL', 'RUN']
    start = {c: angles[c] for c in KNEES}
    for _ in range(500):                                   # 10 s andando
        now += .02
        plant(angles, gait.update(angles, 0.0, now), .02)
    speed = math.degrees(gait.speed) * 10                  # rad/s -> grados en 10 s
    for c in KNEES:
        assert angles[c] - start[c] == pytest.approx(-speed, rel=.05)   # adelante: rodillas en -
    assert all(abs(angles[c] - gait.pose[c]) < 3 for c in HIPS)        # caderas quietas
    assert abs((angles[3] - angles[2]) % 360 - 180) < 5                 # siguen desfasadas media vuelta


def test_imu_steers_with_hips_forward_and_knee_phase_backward():
    for mode, kind in (('adelante', 'caderas'), ('atras', 'fase')):
        gait = WheelGait()
        gait.set_mode(mode)
        angles = {c: 0.0 for c in range(4)}
        gait.start(angles, 0.0)
        now = 0.0
        while gait.phase != 'RUN':
            now += .02
            plant(angles, gait.update(angles, 0.0, now), .02)
        for _ in range(50):                                 # gira a +yaw 10 °/s durante 1 s
            now += .02
            gait.update(angles, 10.0, now)
        assert gait.heading == pytest.approx(10, abs=1) and gait.correction < 0
        if kind == 'caderas':
            assert gait.targets[0] < gait.pose[0] and gait.targets[1] > gait.pose[1]
        else:
            assert gait.targets[2] - gait.targets[3] < -1
        gait.invert = True
        gait.integral = 0.0
        gait.update(angles, 0.0, now + .02)
        assert gait.correction > 0                          # D invierte la corrección
    gait.imu_steer = False
    gait.update(angles, 10.0, now + .04)
    assert gait.correction == 0


def test_without_imu_it_walks_without_correcting_and_a_stuck_joint_stops_it():
    gait = WheelGait()
    angles = {c: 0.0 for c in range(4)}
    gait.start(angles, 0.0)
    now = 0.0
    while gait.phase != 'RUN':
        now += .02
        plant(angles, gait.update(angles, None, now), .02)
    gait.update(angles, None, now + .02)
    assert gait.correction == 0 and 'SIN IMU' in gait.detail
    with pytest.raises(ValueError, match='PCA2 no sigue'):
        for _ in range(200):                                # rodilla PCA2 atascada
            now += .02
            commands = gait.update(angles, None, now)
            commands[2] = 0.0
            plant(angles, commands, .02)


def test_pose_only_stops_at_the_pose_and_mode_change_needs_stop():
    gait = WheelGait()
    gait.set_mode('atras')
    angles = {c: 0.0 for c in range(4)}
    gait.start(angles, 0.0, walk=False)
    assert gait.pose[0] == pytest.approx(-120)              # 240° por el camino corto
    with pytest.raises(ValueError):
        gait.set_mode('adelante')
    now = 0.0
    while not gait.done and now < 30:
        now += .02
        plant(angles, gait.update(angles, 0.0, now), .02)
    assert gait.done and gait.phase is None and 'pose inicial' in gait.detail


def test_leg_zero_moves_the_four_motors_at_once_and_space_stops(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    zero.wheel = WheelGait()
    zero.gyro_z = lambda: 0.0
    zero.start_wheel(.02, walk=True)
    now, seen_multi = .02, False
    for _ in range(int(25 / .02)):
        now += .02
        zero.tick(now, tui_alive=True, walk_alive=True)
        seen_multi = seen_multi or sum(bool(s) for s in ctrl.speeds) >= 3
        for channel, speed in enumerate(ctrl.speeds):
            sign = ORIENTATIONS[channel][0] * ORIENTATIONS[channel][1]
            feedback[channel].angle = (feedback[channel].angle + speed * sign * 720 * .02) % 360
            feedback[channel].rpm = speed * 120
        assert ctrl.armed, ctrl.message
    assert zero.wheel.phase == 'RUN' and seen_multi
    knee = zero.joint_angle(2)
    zero.stop('Parada de emergencia desde la TUI.')
    assert not ctrl.armed and ctrl.speeds == [0] * 4 and zero.wheel.phase is None
    assert abs(knee - zero.wheel.pose[2]) > 90                # la rodilla ha girado de verdad


def test_tui_never_reassigns_its_own_parameters():
    """18/12: la pestaña ANDAR usaba `imu` para un texto y la TUI se caía en la vuelta siguiente."""
    import ast
    import inspect
    from eltronico_common import servos_tui
    tree = ast.parse(inspect.getsource(servos_tui.tui))
    function = tree.body[0]
    params = {a.arg for a in function.args.args + function.args.kwonlyargs}
    assigned = {t.id for node in ast.walk(function) if isinstance(node, (ast.Assign, ast.AugAssign))
                for t in (node.targets if isinstance(node, ast.Assign) else [node.target])
                if isinstance(t, ast.Name)}
    assert not (assigned & params - {'screen'}), assigned & params


def run_steps(gait, effects, turns, drift=0.0, dt=.02, limit_s=600):
    """Robot simulado: cada vuelta de rodilla c gira el robot effects[c]° (repartido en la vuelta)."""
    angles = {c: 0.0 for c in range(4)}
    gait.start(angles, 0.0)
    now, yaw_rate, max_moving, used = 0.0, 0.0, 0, set()
    while gait.turns < turns and now < limit_s:
        now += dt
        commands = gait.update(angles, yaw_rate + drift, now)
        moving = [c for c, cmd in commands.items() if cmd and c in KNEES]   # caderas: pose/sujeción
        max_moving = max(max_moving, len(moving))
        used.update(moving)
        yaw_rate = 0.0
        for c, cmd in commands.items():
            step = cmd * 240 * dt
            angles[c] += step
            if c in effects:
                yaw_rate += effects[c] * abs(step) / 360 / dt
    return angles, max_moving, used, now


def test_step_mode_learns_each_knee_and_keeps_the_heading():
    gait = WheelGait()
    gait.set_mode('pasos_adelante')
    angles, max_moving, used, now = run_steps(gait, {2: 8.0, 3: -5.0}, turns=30)
    assert max_moving == 1                                   # nunca dos motores a la vez
    assert used == {2, 3}                                    # ni las caderas
    assert gait.effects[2] == pytest.approx(8.0, abs=1.0) and gait.effects[3] == pytest.approx(-5.0, abs=1.0)
    assert abs(gait.heading) < 8.0                           # sin control: 30 vueltas alternas -> +45°
    assert angles[2] < -360 and angles[3] < -360             # adelante: rodillas en -
    assert gait.phase == 'STEP' and 'VUELTA' in gait.detail


def test_step_mode_uses_the_knee_against_the_drift():
    gait = WheelGait()
    gait.set_mode('pasos_atras')
    angles, max_moving, used, now = run_steps(gait, {2: 3.0, 3: 3.0}, turns=12, drift=-.5)
    assert max_moving == 1 and angles[2] > 0                 # atrás: rodillas en +


def test_step_mode_pose_only_and_a_stuck_knee_stops_it():
    gait = WheelGait()
    gait.set_mode('pasos_adelante')
    # 19/12: botón 3 = solo pose inicial: lleva caderas y rodillas y termina sin andar.
    angles, now = {0: 100.0, 1: 170.0, 2: 40.0, 3: -60.0}, 0.0
    gait.start(angles, now, walk=False)
    while not gait.done and now < 60:
        commands = gait.update(angles, 0.0, now)
        for c, cmd in commands.items():
            angles[c] += cmd * 240 * .02
        now += .02
    assert gait.done and gait.turns == 0 and 'pose inicial' in gait.detail
    assert all(abs(wrap(angles[c] - gait.STEP_HIP_POSE)) <= gait.POSE_TOL_DEG for c in HIPS)
    assert all(abs(wrap(angles[c] - gait.STEP_KNEE_POSE)) <= gait.POSE_TOL_DEG for c in KNEES)
    gait = WheelGait()
    gait.set_mode('pasos_adelante')
    angles, now = {0: gait.STEP_HIP_POSE, 1: gait.STEP_HIP_POSE, 2: gait.STEP_KNEE_POSE, 3: gait.STEP_KNEE_POSE}, 0.0
    gait.start(angles, 0.0)
    with pytest.raises(ValueError, match='PCA2 no avanza'):
        for _ in range(400):
            now += .02
            gait.update(angles, 0.0, now)                    # la rodilla no se mueve


def test_step_mode_survives_gyro_drift_and_a_tilted_imu():
    """18/12: en el robot favorecía PCA2 y acababa girado: deriva del sesgo y robot inclinado al arrastrar."""
    import random
    rng = random.Random(1)
    tilt = math.radians(50)
    up = (math.sin(tilt), 0.0, math.cos(tilt))             # IMU inclinada 50°: z ya no es la vertical
    gait = WheelGait()
    gait.set_mode('pasos_adelante')
    effects = {2: 8.0, 3: -5.0}
    angles = {c: 0.0 for c in range(4)}
    gait.start(angles, 0.0)
    now, yaw_rate, true_heading, bias = 0.0, 0.0, 0.0, [-2.0, -.3, -.6]
    while gait.turns < 30 and now < 600:
        now += .02
        bias[2] += .02 * .02                               # el sesgo z deriva 0,02 °/s cada segundo
        imu = {'gyro': tuple(b + yaw_rate * u + rng.gauss(0, .2) for b, u in zip(bias, up)),
               'accel': tuple(9.81 * u + rng.gauss(0, .05) for u in up)}
        commands = gait.update(angles, imu, now)
        assert sum(bool(v) for c, v in commands.items() if c in KNEES) <= 1
        yaw_rate = 0.0
        for c, cmd in commands.items():
            step = cmd * 240 * .02
            angles[c] += step
            yaw_rate += effects.get(c, 0.0) * abs(step) / 360 / .02
        true_heading += yaw_rate * .02
    assert gait.turns == 30
    assert abs(true_heading) < 10.0, true_heading          # sin recalibrar: la deriva lo torcía
    assert gait.effects[2] == pytest.approx(8.0, abs=2.0) and gait.effects[3] == pytest.approx(-5.0, abs=2.0)


def avoid_scene(tube_y, effects=None, step_cm=4.0, lateral_cm=25.0, limit_s=900, side='auto', reverse_log=None,
                hip_drift=0.0):
    """Plano: escalón (pared) en x = 20 cm del sensor, tubo de pie Ø 11 cm pegado a él en y = tube_y.
    El robot es un círculo de 12 cm de radio y el sensor está 12 cm por delante de su centro."""
    effects = effects or {2: 8.0, 3: -5.0}
    tube, radius = (20.0 - 5.5, tube_y), 5.5
    x, y, th = -12.0, 0.0, 0.0                              # centro del robot; rumbo en grados (+ izquierda)

    def sensor():
        """HC-SR04: cono de unos ±15°; devuelve lo más cercano."""
        found = [d for d in (ray(th + off) for off in range(-15, 16, 3)) if d is not None]
        return min(found) if found else None

    def ray(angle):
        sx, sy = x + 12 * math.cos(math.radians(th)), y + 12 * math.sin(math.radians(th))
        dx, dy = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        hits = []
        if dx > 1e-6:
            hits.append((20.0 - sx) / dx)
        fx, fy = sx - tube[0], sy - tube[1]                  # rayo contra el círculo del tubo
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - radius * radius
        if b * b - c >= 0 and -b - math.sqrt(b * b - c) > 0:
            hits.append(-b - math.sqrt(b * b - c))
        return min(hits) if hits else None

    gait = WheelGait()
    gait.set_mode('esquivar')
    gait.avoid_lateral = lateral_cm
    gait.avoid_side = side
    # Empieza ya en la pose de salida: el modelo 2D contaría la pose (rodillas a su reposo) como pasos.
    angles = {0: gait.STEP_HIP_POSE, 1: gait.STEP_HIP_POSE, 2: gait.STEP_KNEE_POSE, 3: gait.STEP_KNEE_POSE}
    gait.distance = sensor()
    gait.start(angles, 0.0)
    now, rate, min_clear = 0.0, 0.0, 99.0
    while gait.phase is not None and now < limit_s:
        now += .02
        gait.distance = sensor()
        commands = gait.update(angles, rate, now)
        assert sum(bool(v) for c, v in commands.items() if c in KNEES) <= 1   # una sola rodilla cada vez
        if reverse_log is not None:
            reverse_log.update(c for c, v in commands.items()
                               if c in KNEES and v and v * math.copysign(1, MODES['esquivar']['speed']) < 0)
        rate = 0.0
        for c in HIPS:                                             # neutro desviado: la cadera se va sola
            angles[c] += hip_drift * .02 + commands.get(c, 0.0) * 240 * .02
        for c, cmd in commands.items():
            if c in HIPS:
                continue
            step = cmd * 240 * .02                                 # grados de rodilla en este tick
            angles[c] += step
            fraction = step / 360 * math.copysign(1, MODES['esquivar']['speed'])   # + = vuelta hacia delante
            rate += effects[c] * fraction / .02
            th += effects[c] * fraction
            x += step_cm * abs(fraction) * math.copysign(1, fraction) * math.cos(math.radians(th))
            y += step_cm * abs(fraction) * math.copysign(1, fraction) * math.sin(math.radians(th))
        min_clear = min(min_clear, math.hypot(x - tube[0], y - tube[1]) - radius - 12)
    return gait, (x, y, th), sensor(), min_clear


@pytest.mark.parametrize('tube_y, side', [(0.0, None), (6.0, -1), (-6.0, 1)])
def test_avoid_goes_round_the_tube_and_stops_facing_the_step(tube_y, side, monkeypatch):
    # Lado automático: necesita girar en el sitio hacia los dos lados (las dos rodillas hacia atrás).
    monkeypatch.setattr(WheelGait, 'REVERSE_KNEES', (2, 3))
    monkeypatch.setattr(WheelGait, 'AVOID_DEG', 75.0)
    gait, (x, y, th), dist, clear = avoid_scene(tube_y)
    assert gait.done, gait.detail
    assert clear > 0, f'toca el tubo ({clear:.1f} cm)'
    assert dist is not None and dist < gait.STOP_CM + 1 and abs(th) < 12
    if side is not None:
        assert gait.avoid['side'] == side                       # va por el lado más libre


def test_avoid_without_obstacle_just_approaches():
    gait, (x, y, th), dist, clear = avoid_scene(tube_y=60.0)  # tubo fuera del camino
    assert gait.done and gait.avoid['side'] == 0 and dist < gait.STOP_CM + 1


def test_avoid_refuses_without_ultrasound():
    gait = WheelGait()
    gait.set_mode('esquivar')
    angles, now = {c: 0.0 for c in range(4)}, 0.0
    gait.start(angles, 0.0)
    with pytest.raises(ValueError, match='ultrasonido'):
        while now < 120:
            now += .02
            plant(angles, gait.update(angles, 0.0, now), .02)


def test_avoid_goes_left_by_default_and_pca2_never_turns_backwards():
    reverse = set()
    gait, (x, y, th), dist, clear = avoid_scene(0.0, side='izquierda', reverse_log=reverse)
    assert gait.done and clear > 0 and gait.avoid['side'] == 1 and y > 0     # rodeó por la izquierda
    assert reverse <= {3}                                                    # PCA2 solo hacia delante


def test_avoid_holds_the_hips_and_straightens_after_the_lateral_distance():
    """18/12: caderas sujetas (neutro desviado) y enderezar al desplazarse 20 cm de lado (se pasaba a 40)."""
    gait, (x, y, th), dist, clear = avoid_scene(0.0, side='izquierda', hip_drift=3.0, lateral_cm=20.0)
    assert gait.done and gait.avoid['state'] == 'FINAL'
    assert all(abs(((gait.hip_hold[c] - gait.STEP_HIP_POSE) + 180) % 360 - 180) < 1e-9 for c in HIPS)
    assert gait.cm_per_turn == pytest.approx(4.0, abs=1.0)          # medido con el ultrasonido
    assert abs(y) <= 20.0 + 8 and abs(gait.lateral - y) < 8         # no se pasa; la estimación cuadra


def test_giro90_turns_left_advances_turns_back_and_goes_straight():
    from eltronico_common.rueda import PHASE_COLORS
    effects, step_cm = {2: 8.0, 3: -5.0}, 3.0
    gait = WheelGait()
    gait.set_mode('giro90')
    angles = {0: gait.STEP_HIP_POSE, 1: gait.STEP_HIP_POSE, 2: gait.STEP_KNEE_POSE, 3: gait.STEP_KNEE_POSE}
    wall = None                                                  # obstáculo delante a 60 cm al acabar de enderezar
    gait.start(angles, 0.0)
    now, rate, th, x, y, seen, peak, reverse = 0.0, 0.0, 0.0, 0.0, 0.0, [], 0.0, set()
    while gait.phase is not None and now < 2000:
        now += .02
        if gait.avoid and gait.avoid['state'] == 'AVANCE2' and wall is None:
            wall = x + 60.0
        gait.distance = None if wall is None else wall - x
        commands = gait.update(angles, rate, now)
        assert sum(bool(v) for c, v in commands.items() if c in KNEES) <= 1
        key = gait.led_key()
        if key and (not seen or seen[-1] != key):
            seen.append(key)
        rate = 0.0
        for c, cmd in commands.items():
            if c in HIPS:
                continue
            step = cmd * 240 * .02
            angles[c] += step
            fraction = step / 360 * math.copysign(1, MODES['giro90']['speed'])
            if fraction < 0:
                reverse.add(c)
            rate += effects[c] * fraction / .02
            th += effects[c] * fraction
            x += step_cm * fraction * math.cos(math.radians(th))
            y += step_cm * fraction * math.sin(math.radians(th))
        peak = max(peak, th)
    order = [k for k in seen if k in ('GIRO1', 'AVANCE1', 'GIRO2', 'AVANCE2')]
    assert order == ['GIRO1', 'AVANCE1', 'GIRO2', 'AVANCE2'], seen
    assert all(k in PHASE_COLORS for k in seen)                  # cada fase tiene su color
    assert gait.done and 'terminado' in gait.detail
    assert wall - x < gait.STOP_CM + 1 and gait.avoid['count'] > 8      # recto hasta < 8 cm, sin tope de 8 vueltas
    assert peak >= 80 and abs(th) <= 12                          # llegó a ~90° y volvió a ~0°
    assert y > 5 and x > 5                                       # se desplazó a la izquierda y avanzó
    assert reverse <= {3}                                        # PCA2 nunca hacia atrás


def test_leds_show_phase_color_with_turn_back_and_pause_styles(monkeypatch):
    from types import SimpleNamespace
    from eltronico_common import servos_ros2
    from eltronico_common.rueda import PHASE_COLORS
    from eltronico_common.servos_ros2 import DeviceNode
    clock = {'t': 10.0}
    monkeypatch.setattr(servos_ros2.time, 'monotonic', lambda: clock['t'])
    gait = WheelGait()
    gait.set_mode('giro90')
    gait.phase, gait.avoid = 'STEP', {'state': 'GIRO1', 'routine': True}
    calls = []
    zero = SimpleNamespace(button='WHEEL', wheel=gait, blinking=lambda now: False)
    node = SimpleNamespace(walk=object(), leg_zero=zero, leds_phase=None, leds_blink=None,
                           PHASE_LEDS=DeviceNode.PHASE_LEDS, PHASE_BRIGHTNESS=40,
                           extras=SimpleNamespace(set_color=lambda rgb, b, on=True: calls.append((tuple(rgb), b, on))))
    tick = lambda: DeviceNode.update_phase_leds(node)
    gait.turn = {'direction': 1, 'settle': None}
    tick()
    assert calls[-1] == (PHASE_COLORS['GIRO1'], 40, True)                 # vuelta adelante: brillo alto
    gait.turn = {'direction': -1, 'settle': None}
    tick(); clock['t'] += .25; tick()
    assert {c[2] for c in calls[-2:]} == {True, False}                    # vuelta atrás: parpadea
    gait.turn['settle'] = 1.0
    tick()
    assert calls[-1][1] < 40 and calls[-1][2]                             # pausa midiendo: tenue
    zero.button = None
    gait.done = True
    tick()
    assert calls[-1] == (DeviceNode.PHASE_LEDS['DONE'], 40, True)         # terminado: verde


def test_mode_8_walks_straight_until_30cm_then_does_the_mode_7_manoeuvre():
    effects, step_cm, wall = {2: 8.0, 3: -5.0}, 3.0, 60.0
    gait = WheelGait()
    gait.set_mode('aprox_giro90')
    angles = {0: gait.STEP_HIP_POSE, 1: gait.STEP_HIP_POSE, 2: gait.STEP_KNEE_POSE, 3: gait.STEP_KNEE_POSE}
    th = x = y = 0.0

    def sonar():
        c = math.cos(math.radians(th))
        return (wall - x) / c if c > .3 else None                 # pared plana a 60 cm; de lado no hay eco

    gait.distance = sonar()
    gait.start(angles, 0.0)
    now, rate, seen, x_at_turn, max_heading_aprox = 0.0, 0.0, [], None, 0.0
    while gait.phase is not None and now < 3000:
        now += .02
        gait.distance = sonar()
        commands = gait.update(angles, rate, now)
        assert sum(bool(v) for c, v in commands.items() if c in KNEES) <= 1
        state = (gait.avoid or {}).get('state')
        if state and (not seen or seen[-1] != state):
            seen.append(state)
            if state == 'GIRO1':
                x_at_turn = x
        if state == 'APROX':
            max_heading_aprox = max(max_heading_aprox, abs(th))
        rate = 0.0
        for c, cmd in commands.items():
            if c in HIPS:
                continue
            step = cmd * 240 * .02
            angles[c] += step
            fraction = step / 360 * math.copysign(1, MODES['aprox_giro90']['speed'])
            rate += effects[c] * fraction / .02
            th += effects[c] * fraction
            x += step_cm * fraction * math.cos(math.radians(th))
            y += step_cm * fraction * math.sin(math.radians(th))
    assert seen == ['APROX', 'GIRO1', 'AVANCE1', 'GIRO2', 'AVANCE2'], seen
    assert wall - x_at_turn < 30 + 6                                # empezó a girar al ver la pared a < 30 cm
    assert max_heading_aprox < 15                                   # anduvo recto
    assert gait.done and wall - x < gait.STOP_CM + 1 and y > 20     # acabó a < 8 cm, desplazado a la izquierda


def test_avoid_cycles_from_the_app_are_set_saved_and_reloaded(tmp_path):
    """19/12: campo «N ciclos avoid» de la calibración de la app (puente: cal_avoid_N)."""
    import threading
    from types import SimpleNamespace
    from eltronico_common.servos_ros2 import DeviceNode

    def node():
        n = SimpleNamespace(args=SimpleNamespace(config=tmp_path / 'servos.ini', simulate=False),
                            leg_zero=SimpleNamespace(wheel=WheelGait()),
                            ctrl=SimpleNamespace(lock=threading.RLock(), message=''),
                            AVOID_CYCLES=DeviceNode.AVOID_CYCLES,
                            get_logger=lambda: SimpleNamespace(warn=print))
        for name in ('andar_settings_path', 'load_andar_settings', 'save_andar_settings', 'wheel_command'):
            setattr(n, name, getattr(DeviceNode, name).__get__(n))
        return n
    first = node()
    assert first.leg_zero.wheel.routine_advance == WheelGait.ROUTINE_ADVANCE_TURNS
    first.wheel_command({'action': 'advance', 'value': 22}, 0.0)
    assert first.leg_zero.wheel.routine_advance == 22 and 'guardado' in first.ctrl.message
    for bad in (-1, 41, '7', 3.5):
        with pytest.raises(ValueError):
            first.wheel_command({'action': 'advance', 'value': bad}, 0.0)
    second = node()                                       # servidor reiniciado
    second.load_andar_settings()
    assert second.leg_zero.wheel.routine_advance == 22


def test_step_modes_start_at_hips_140_knees_minus_5_one_motor_at_a_time_and_turns_end_at_minus_5():
    """19/12: pose de salida 140/-5 (motor a motor), caderas sujetas y cada vuelta termina en -5°."""
    from eltronico_common.rueda import wrap
    gait = WheelGait()
    gait.set_mode('pasos_adelante')
    angles = {0: 10.0, 1: -20.0, 2: 37.0, 3: -170.0}
    gait.start(angles, 0.0)
    now, order = 0.0, []
    while gait.phase != 'STEP' and now < 60:
        now += .02
        commands = gait.update(angles, 0.0, now)
        assert sum(bool(v) for c, v in commands.items() if c in KNEES) <= 1   # nunca dos rodillas
        movers = [c for c, v in commands.items() if v]
        if movers and (not order or order[-1] != movers[0]):
            order.append(movers[0])
        plant(angles, commands, .02)
    assert gait.phase == 'STEP' and order[:4] == [0, 1, 2, 3]
    assert all(abs(wrap(angles[c] - gait.STEP_HIP_POSE)) <= gait.POSE_TOL_DEG for c in HIPS)
    assert all(abs(wrap(angles[c] - gait.STEP_KNEE_POSE)) <= gait.POSE_TOL_DEG for c in KNEES)
    # Una vuelta que empieza desviada 20° termina igualmente en el reposo.
    angles[2] = angles[2] - 20.0
    gait.turn = None
    gait.queue = [(2, 1)]
    for _ in range(int(20 / .02)):
        now += .02
        commands = gait.update(angles, 0.0, now)
        plant(angles, commands, .02)
        if gait.turns >= 1:
            break
    assert gait.turns >= 1 and abs(wrap(angles[2] - gait.STEP_KNEE_POSE)) <= gait.STEP_TOL_DEG + 1


def test_published_joint_angle_is_wrapped_to_180():
    """19/12: tras una vuelta completa la TUI/app ven -5°, no -365°."""
    from test_cero_ir import _zero_with_reference
    ctrl, zero, feedback = _zero_with_reference()
    zero.track(.02)
    zero.positions[2] = (zero.positions[2][0], zero.reference[2] + 3 * (-365.0), .04)   # -365° de rodilla
    rpm_ok = zero.servo_calibration(2, .04, 0.0)
    assert rpm_ok['angle_relative_deg'] == pytest.approx(-5.0)


def test_walking_waits_for_feedback_during_a_brownout_and_carries_on(tmp_path):
    """19/12 (tarde): «ANDAR detenido: feedback no fiable en PCA2» en plena prueba. Ahora espera hasta 3 s."""
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    zero.wheel = WheelGait()
    zero.wheel.set_mode('pasos_adelante')
    zero.gyro_z = lambda: 0.0
    zero.start_wheel(.02, walk=True)
    now = .02

    def tick(rpm_ok=True):
        nonlocal now
        now += .02
        zero.tick(now, tui_alive=True, walk_alive=True)
        for channel, speed in enumerate(ctrl.speeds):
            sign = ORIENTATIONS[channel][0] * ORIENTATIONS[channel][1]
            feedback[channel].angle = (feedback[channel].angle + speed * sign * 720 * .02) % 360
            feedback[channel].rpm = speed * 120 if (rpm_ok or channel != 2) else None
    while zero.wheel.phase != 'STEP' and now < 60:
        tick()
    for _ in range(25):
        tick()
    turns = zero.wheel.turns
    for _ in range(int(1.5 / .02)):               # 1,5 s con PCA2 sin feedback fiable
        tick(rpm_ok=False)
        assert ctrl.armed, ctrl.message
    assert 'esperando el feedback' in ctrl.message
    for _ in range(int(15 / .02)):                # vuelve: sigue andando
        tick()
    assert ctrl.armed and zero.wheel.turns > turns


def test_walking_forward_stops_by_itself_below_8_cm():
    """19/12 (noche): andar recto (botón 2) frena solo con algo a menos de 8 cm delante."""
    gait = WheelGait()
    gait.set_mode('pasos_adelante')
    angles = {0: gait.STEP_HIP_POSE, 1: gait.STEP_HIP_POSE, 2: gait.STEP_KNEE_POSE, 3: gait.STEP_KNEE_POSE}
    gait.start(angles, 0.0)
    now, wall = 0.0, 40.0
    while not gait.done and now < 300:
        gait.distance = wall
        commands = gait.update(angles, 0.0, now)
        for c, cmd in commands.items():
            angles[c] += cmd * 240 * .02
            if c in KNEES:
                wall -= abs(cmd) * 240 * .02 / 360 * 4.0      # 4 cm por vuelta de rodilla
        now += .02
    assert gait.done and 'obstáculo' in gait.detail
    assert gait.dist < gait.STOP_CM and wall > 3.0


def test_obstacle_mode_turns_the_right_knee_at_60_percent():
    """20/12: en obstáculo (modo 8) la rodilla derecha (PCA2) gira al 60 %; la izquierda sigue al 50 %."""
    seen = {2: 0.0, 3: 0.0}
    gait = WheelGait()
    gait.set_mode('aprox_giro90')
    angles = {0: gait.STEP_HIP_POSE, 1: gait.STEP_HIP_POSE, 2: gait.STEP_KNEE_POSE, 3: gait.STEP_KNEE_POSE}
    gait.start(angles, 0.0)
    gait.distance = 100.0
    now = 0.0
    while now < 120 and not (seen[2] and seen[3]):
        commands = gait.update(angles, 0.0, now)
        for c, cmd in commands.items():
            angles[c] += cmd * 240 * .02
            if c in KNEES:
                seen[c] = max(seen[c], abs(cmd))
        now += .02
    assert seen[2] == pytest.approx(.6) and seen[3] == pytest.approx(.5)
