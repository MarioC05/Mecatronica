import yaml

from eltronico_common.walk_cycle import WalkCycle, wrap
from test_cero_ir import setup


def test_walk_cycle_respects_joint_limits_and_disconnect(tmp_path):
    path = tmp_path / 'posicion.yaml'
    path.write_text(yaml.safe_dump({'eltronico_posicion': {'ros__parameters': {
        'servos': [2, 4, 1, 3], 'gear_ratio': [-3] * 4,
        'lower_limit_deg': [-3, -38, -3, -38], 'upper_limit_deg': [3, 0, 3, 0],
        'max_speed': .1, 'limit_margin_deg': 3,
    }}}))
    cycle = WalkCycle(path, [0, 1, 2, 3])
    ctrl, zero, _ = setup()
    zero.walk = cycle
    zero.orientations = {0: (-1, 1), 1: (1, -1), 2: (-1, 1), 3: (1, -1)}
    zero.keyboard_command('save', .01)
    zero.start_walk(.02)
    moved = False
    for i in range(1, 50):
        zero.tick(.02 + i * .02, tui_alive=True, walk_alive=True)
        moved |= any(ctrl.speeds)
        assert sum(bool(speed) for speed in ctrl.speeds) <= 1
        assert all(abs(speed) <= cycle.speed for speed in ctrl.speeds)
        assert all(-180 < cycle.targets[c] <= 180 for c in cycle.targets)
    assert moved and not cycle.state()['limited']
    zero.tick(1.05, tui_alive=True, walk_alive=False)
    assert not ctrl.armed and ctrl.speeds == [0] * 4


ORIENTATIONS = {0: (-1, 1), 1: (1, -1), 2: (-1, 1), 3: (1, -1)}


def config(tmp_path, low=(-3, -38, -3, -38), high=(3, 0, 3, 0), front=None):
    data = {'eltronico_posicion': {'ros__parameters': {
        'servos': [2, 4, 1, 3], 'gear_ratio': [-3] * 4,
        'lower_limit_deg': list(low), 'upper_limit_deg': list(high),
        'max_speed': .1, 'limit_margin_deg': 3,
    }}}
    if front is not None:
        data['eltronico_lifecycle'] = {'ros__parameters': front}
    path = tmp_path / 'posicion.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


def run(zero, ctrl, feedback, cycle, seconds, start=.02, dt=.02):
    """Simula motores que siguen la velocidad pedida en el convenio de la orientación."""
    now = start
    run.peak = 0.0
    for _ in range(int(seconds / dt)):
        now += dt
        zero.tick(now, tui_alive=True, walk_alive=True)
        pulsing = cycle.pulsing()                 # avance a pulsos: dos motores a la vez, sin tope de marcha
        run.pulsing = getattr(run, 'pulsing', False) or pulsing
        assert pulsing or sum(bool(speed) for speed in ctrl.speeds) <= 1
        for channel, speed in enumerate(ctrl.speeds):
            sign = ORIENTATIONS[channel][0] * ORIENTATIONS[channel][1]
            feedback[channel].angle += speed * sign * 3000 * dt
            feedback[channel].rpm = speed * 120
        assert all(-180 < cycle.targets[c] <= 180 for c in cycle.targets)
        assert pulsing or all(abs(speed) <= cycle.speed_cap() + 1e-9 for speed in ctrl.speeds)
        run.peak = max([run.peak] + [abs(speed) for speed in ctrl.speeds])
        if not ctrl.armed:
            break
    return now


def prepared(path):
    cycle = WalkCycle(path, [0, 1, 2, 3])
    ctrl, zero, feedback = setup()
    zero.walk = cycle
    zero.orientations = dict(ORIENTATIONS)
    zero.keyboard_command('save', .01)
    return cycle, ctrl, zero, feedback


def test_lift_legs_follows_controller_waypoints_and_finishes(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path, (-95, -185, -95, -185), (95, 185, 95, 185)))
    zero.start_walk(.02, 'lift')
    assert len(cycle.waypoints) == 12
    last = cycle.waypoints[-1]
    order = [joint[1] for joint in cycle.joints]  # hip_left, knee_left, hip_right, knee_right
    assert [round(last[c]) for c in order] == [-90, 180, -90, 180]
    run(zero, ctrl, feedback, cycle, 400)
    assert not ctrl.armed and cycle.done
    assert 'completado' in ctrl.message
    assert all(abs(zero.joint_angle(c) - last[c]) <= 1.5 for c in range(4))


def test_yaml_angle_limits_are_ignored_and_lift_reaches_full_travel(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))  # límites ±3° / 0..38° en el YAML
    zero.start_walk(.02, 'lift')
    order = [joint[1] for joint in cycle.joints]
    assert [round(cycle.waypoints[-1][c]) for c in order] == [-90, 180, -90, 180]
    assert not cycle.state()['limited']
    run(zero, ctrl, feedback, cycle, 400)
    assert cycle.done and not ctrl.armed


def test_wrap_takes_the_short_way_round(tmp_path):
    from eltronico_common.walk_cycle import wrap
    assert wrap(190) == -170 and wrap(-190) == 170 and wrap(180) == 180 and wrap(-180) == 180
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.targets = {0: 170.0, 1: 0.0, 2: 0.0, 3: 0.0}
    assert cycle.error(0, -170.0) == -20.0
    cycle.mode, cycle.done, cycle.stall = 'lift', False, None
    move = cycle.next_move({c: cycle.error(c, a) for c, a in {0: -170.0, 1: 0, 2: 0, 3: 0}.items()},
                           {0: -170.0, 1: 0, 2: 0, 3: 0}, 0)
    assert move == (0, -1)


def test_speed_is_adjustable_and_bounded(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    assert cycle.speed == .3 and cycle.state()['speed'] == .3
    assert cycle.set_speed(.35) == .35
    assert cycle.set_speed(5) == 1.0 and cycle.set_speed(0) == .05
    cycle.set_speed(.3)
    zero.start_walk(.02, 'lift')
    run(zero, ctrl, feedback, cycle, 1)
    assert ctrl.armed and .1 < run.peak <= .3


def test_climb_approaches_then_plays_the_recorded_stair_movement(tmp_path):
    from eltronico_common.walk_cycle import wrap
    cycle, ctrl, zero, feedback = prepared(config(tmp_path, (-95, -185, -95, -185), (95, 185, 95, 185)))
    cycle.front = lambda angle: True
    assert cycle.stair and len(cycle.stair) == 6                      # data/subida_escalon.json
    zero.start_walk(.02, 'climb')
    seen = []
    now = .02
    while ctrl.armed and now < 900:
        if cycle.phase() and cycle.phase() not in seen:
            seen.append(cycle.phase())
        now = run(zero, ctrl, feedback, cycle, .2, start=now)
    assert seen == ['APPROACH_STEP', 'STAIR']                         # sin retráctil, sin N, sin plegado
    assert cycle.done and 'completado' in ctrl.message and not cycle.state()['skipped']
    last = cycle.stair[-1]
    assert all(abs(wrap(zero.joint_angle(c) - last[c])) <= 3 for c in range(4))


def test_space_during_climb_stops_everything(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    zero.start_walk(.02, 'climb')
    now = run(zero, ctrl, feedback, cycle, 2)
    assert ctrl.armed and cycle.phase() == 'APPROACH_STEP'
    zero.stop('Parada de emergencia desde la TUI.')
    zero.tick(now + .02, tui_alive=True, walk_alive=True)
    assert not ctrl.armed and ctrl.speeds == [0] * 4 and cycle.phase() is None


def test_front_moves_are_skipped_until_calibrated(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    zero.start_walk(.02, 'retract')
    run(zero, ctrl, feedback, cycle, 1)
    assert cycle.done and not ctrl.armed
    assert 'sin calibrar' in cycle.state()['skipped'][0]


def test_paired_gait_moves_both_sides_alike_and_space_stops_it(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path, (-20, -38, -20, -38), (20, 38, 20, 38)))
    zero.start_walk(.02, 'paired')
    now = run(zero, ctrl, feedback, cycle, 4)
    assert ctrl.armed and not cycle.done
    hip_l, knee_l, hip_r, knee_r = (joint[1] for joint in cycle.joints)
    assert abs(cycle.targets[hip_l] - cycle.targets[hip_r]) < 1e-9
    assert abs(cycle.targets[knee_l] - cycle.targets[knee_r]) < 1e-9
    zero.stop('Parada de emergencia')
    zero.tick(now + .02, tui_alive=True, walk_alive=True)
    assert not ctrl.armed and ctrl.speeds == [0] * 4


def test_unknown_mode_is_rejected(tmp_path):
    import pytest
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    with pytest.raises(ValueError):
        zero.start_walk(.02, 'saltar')
    assert not ctrl.armed


def test_neopixels_follow_the_phase_and_turn_red_on_stop(tmp_path):
    from types import SimpleNamespace
    from eltronico_common.servos_ros2 import DeviceNode
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    colors = []
    node = SimpleNamespace(walk=cycle, leds_phase=None, PHASE_LEDS=DeviceNode.PHASE_LEDS, PHASE_BRIGHTNESS=40,
                           extras=SimpleNamespace(set_color=lambda rgb, b: colors.append(tuple(rgb))))
    tick = lambda: DeviceNode.update_phase_leds(node)
    tick()
    assert colors == []  # sin movimiento no toca los LED del usuario
    zero.start_walk(.02, 'climb')
    tick(); tick()
    assert colors == [DeviceNode.PHASE_LEDS['APPROACH_STEP']]
    zero.stop('Parada de emergencia')
    tick(); tick()
    assert colors[-1] == DeviceNode.PHASE_LEDS['STOP'] and len(colors) == 2


def test_microservo_uses_the_extended_pulse_range():
    from types import SimpleNamespace
    from eltronico_common.servos_tui import MicroServoControl
    hw = SimpleNamespace(simulate=True, args=SimpleNamespace(micro_min_us=500, micro_max_us=2500))
    micro = MicroServoControl(hw)
    assert (micro.min_pulse, micro.max_pulse) == (500, 2500)
    micro.command(200)
    assert micro.angle == 180 and micro.active


def test_isolated_feedback_spike_holds_and_resumes_but_a_long_one_stops(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    zero.start_walk(.02)
    now = run(zero, ctrl, feedback, cycle, 1)
    assert ctrl.armed
    feedback[2].rpm = 900            # pico de una muestra, como el de PCA2 en el robot
    now += .02
    zero.tick(now, tui_alive=True, walk_alive=True)
    assert ctrl.armed and ctrl.speeds == [0] * 4
    feedback[2].rpm = 0
    now = run(zero, ctrl, feedback, cycle, 1, start=now)
    assert ctrl.armed and zero.walk_glitch is None
    feedback[2].rpm = 900
    for _ in range(20):
        now += .02
        zero.tick(now, tui_alive=True, walk_alive=True)
    assert not ctrl.armed and 'PCA2' in ctrl.message


def test_lost_tui_stops_walk_with_its_own_message(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    zero.start_walk(.02)
    now = run(zero, ctrl, feedback, cycle, .5)
    zero.tick(now + .02, tui_alive=True, walk_alive=False)
    assert not ctrl.armed and ctrl.message.startswith('WALK detenido: se perdió la TUI.')
    assert zero.failure['auto_at'] is None and 'C: continuar' in ctrl.message   # sin TUI no se retoma solo


def test_missing_rpm_near_encoder_wrap_does_not_lose_the_zero(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    zero.start_walk(.02)
    now = run(zero, ctrl, feedback, cycle, 1)
    for _ in range(8):               # 160 ms sin rpm pero con ángulo fresco
        feedback[2].rpm = None
        now += .02
        zero.tick(now, tui_alive=True, walk_alive=True)
    assert zero.reference_confirmed and ctrl.armed
    feedback[2].rpm = 0
    now = run(zero, ctrl, feedback, cycle, .5, start=now)
    assert ctrl.armed


def test_clean_lift_is_mode_7_fine_symmetric_and_capped(tmp_path):
    from eltronico_common.walk_cycle import MODE_ORDER
    assert 'lift_clean' not in MODE_ORDER               # quitado de LIFECYCLE el 16/12
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.set_speed(1.0)                                 # aunque el usuario suba la velocidad...
    zero.start_walk(.02, 'lift_clean')
    order = [joint[1] for joint in cycle.joints]         # hip_left, knee_left, hip_right, knee_right
    assert [round(cycle.waypoints[-1][c]) for c in order] == [-90, 180, -90, 180]
    assert len(cycle.waypoints) == 27
    steps = [max(abs(b[c] - a[c]) for c in order) for a, b in zip(cycle.waypoints, cycle.waypoints[1:])]
    assert max(steps) <= 7.5
    worst_gap = peak = 0.0
    now = .02
    for _ in range(40):
        now = run(zero, ctrl, feedback, cycle, 10, start=now)
        peak = max(peak, run.peak)
        if not ctrl.armed:
            break
        left, right = zero.joint_angle(order[0]), zero.joint_angle(order[2])
        worst_gap = max(worst_gap, abs(left - right))
    assert cycle.done and 'completado' in ctrl.message
    assert peak <= .40 + 1e-9                             # ...el mando no pasa de 0,40
    assert worst_gap <= 10
    last = cycle.waypoints[-1]
    assert all(abs(zero.joint_angle(c) - last[c]) <= 3 for c in range(4))


def test_motor_turning_against_the_command_stops_at_once(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    zero.start_walk(.02, 'lift_clean')
    now = .02
    for _ in range(60):
        now += .02
        zero.tick(now, tui_alive=True, walk_alive=True)
        for channel, speed in enumerate(ctrl.speeds):
            sign = ORIENTATIONS[channel][0] * ORIENTATIONS[channel][1]
            flip = -1 if channel == 0 else 1             # PCA0 gira al revés, como en el robot
            feedback[channel].angle += flip * speed * sign * 3000 * .02
            feedback[channel].rpm = flip * speed * 120
        if not ctrl.armed:
            break
    assert not ctrl.armed and 'PCA0: gira al revés' in ctrl.message
    assert now < 1.0


def test_mode_8_folds_knees_the_other_way_after_moving_hips_forward(tmp_path):
    from eltronico_common.walk_cycle import MODE_ORDER
    assert 'lift_clean_knee_rev' not in MODE_ORDER               # quitado de LIFECYCLE el 16/12
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    zero.start_walk(.02, 'lift_clean_knee_rev')
    zero.tick(.04, tui_alive=True, walk_alive=True)                # RETRACT_FRONT -> LIFT_CLEAN
    assert cycle.phase() == 'LIFT_CLEAN'
    order = [joint[1] for joint in cycle.joints]                   # hip_left, knee_left, hip_right, knee_right
    path = [[round(w[c]) for c in order] for w in cycle.waypoints]
    assert path[4] == [25, 0, 25, 0]                               # 1) caderas +25°
    assert path[5] == [25, -5, 25, -5] and [25, -90, 25, -90] in path   # 2) rodillas en negativo
    assert path[-1][0] == -90 and abs(path[-1][1]) == 180          # 3) final igual que el modo 7
    now = .02
    for _ in range(30):
        now = run(zero, ctrl, feedback, cycle, 10, start=now)
        if not ctrl.armed:
            break
    assert cycle.done and 'completado' in ctrl.message


def test_mode_9_imitates_the_recorded_demo_one_motor_at_a_time(tmp_path):
    from eltronico_common.walk_cycle import MODE_ORDER, imitation_waypoints, wrap
    assert 'imitation' not in MODE_ORDER                            # quitado de LIFECYCLE el 16/12
    steps = [{'canal': 1, 'hasta': -15.0}, {'canal': 0, 'hasta': -244.7}, {'canal': 2, 'hasta': 160.5}]
    path = imitation_waypoints({0: 0.0, 1: 0.0, 2: 0.0, 3: 0.0}, steps)
    changed = [[c for c in range(4) if a[c] != b[c]] for a, b in zip([{0: 0, 1: 0, 2: 0, 3: 0}] + path, path)]
    assert all(len(c) == 1 for c in changed)                          # un motor cada vez
    assert max(abs(wrap(a[c] - b[c])) for a, b in zip(path, path[1:]) for c in range(4)) <= 5.0
    assert path[-1][0] == wrap(-244.7) and path[-1][1] == -15.0 and path[-1][3] == 0.0
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    assert cycle.imitation                                            # data/imitacion.json instalado
    cycle.front = lambda angle: True
    zero.start_walk(.02, 'imitation')
    zero.tick(.04, tui_alive=True, walk_alive=True)                   # RETRACT_FRONT -> IMITATE
    assert cycle.phase() == 'IMITATE' and cycle.tolerance() == cycle.CLEAN_TOLERANCE_DEG
    final = cycle.waypoints[-1]
    for item in cycle.imitation:
        assert any(abs(wrap(w[int(item['canal'])] - item['hasta'])) < 1e-6 for w in cycle.waypoints)
    assert {c: round(final[c], 1) for c in range(4)} == {
        c: round(wrap(next(i['hasta'] for i in reversed(cycle.imitation) if int(i['canal']) == c)), 1)
        for c in range(4) if any(int(i['canal']) == c for i in cycle.imitation)}


def test_mode_10_replays_demo_2_relative_to_the_start_pose(tmp_path):
    from eltronico_common.walk_cycle import MODE_ORDER, imitation_waypoints, wrap
    assert 'imitation2' not in MODE_ORDER                            # quitado de LIFECYCLE el 16/12
    steps = [{'canal': 0, 'hasta': -57.8}, {'canal': 0, 'hasta': -219.8}]
    path = imitation_waypoints({0: 30.0, 1: 0.0, 2: 0.0, 3: 0.0}, steps,
                               relative_to={'0': 0.0, '1': 0.0, '2': 0.0, '3': 0.0})
    assert round(path[-1][0], 1) == round(wrap(30.0 - 219.8), 1)     # desplazamiento, no absoluto
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    steps, start = cycle.imitations['imitation2']
    assert start is not None and steps
    cycle.front = lambda angle: True
    zero.start_walk(.02, 'imitation2')
    zero.tick(.04, tui_alive=True, walk_alive=True)
    assert cycle.phase() == 'IMITATE'
    final = cycle.waypoints[-1]
    for c in {int(i['canal']) for i in steps}:
        last = next(i['hasta'] for i in reversed(steps) if int(i['canal']) == c)
        assert abs(wrap(final[c] - (cycle.initial[c] + last - start[str(c)]))) < 1e-6


def test_clean_moves_wait_for_coasting_brake_early_and_nudge_near_the_target(tmp_path):
    import pytest
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.clean = True
    tol = cycle.tolerance()
    # Aún girando hacia el otro lado: neutro, sin invertir (así oscilaba PCA2 a 0,40).
    limit, hold, _ = cycle.clean_drive(10.0, -40.0, 1.0)
    assert limit is None and 'pare' in hold
    # ... pero como mucho COAST_MAX_S: luego se vuelve a mandar y a vigilar el giro al revés.
    limit, hold, _ = cycle.clean_drive(10.0, -40.0, 1.0 + cycle.COAST_MAX_S + .02)
    assert hold is None and limit is not None
    # Llegará a la tolerancia con la velocidad que lleva: soltar antes.
    limit, hold, _ = cycle.clean_drive(tol + 3.0, 40.0, 2.0)
    assert limit is None and 'frenando' in hold
    # Cerca: toques suaves en lazo abierto; lejos: regulado y con el tope de velocidad.
    assert cycle.clean_drive(2 * tol - .1, 0.0, 3.0) == (cycle.NUDGE_SPEED, None, False)
    # Toque que no mueve la articulación (PCA0 con el neutro desplazado): el mando va subiendo.
    cycle.nudge = None
    levels = [cycle.clean_drive(4.0, 0.0, 10.0 + t, 0, -25.2)[0] for t in (0, .3, .55, .8, 2.0)]
    assert levels == pytest.approx([.15, .20, .25, .30, .30])
    # Avanza medio grado: conserva el mando que bastó (no vuelve a empezar desde 0,15).
    assert cycle.clean_drive(3.4, 0.0, 12.1, 0, -24.6)[0] == pytest.approx(.30)
    # Otro motor u otro sentido: vuelve al toque suave.
    assert cycle.clean_drive(-3.4, 0.0, 12.2, 0, -24.6)[0] == pytest.approx(cycle.NUDGE_SPEED)
    assert cycle.clean_drive(cycle.NEAR_DEG - 1, 0.0, 3.0) == (min(cycle.speed_cap(), cycle.NEAR_SPEED), None, True)
    assert cycle.clean_drive(40.0, 0.0, 3.0) == (cycle.speed_cap(), None, True)


def test_a_joint_hunting_around_a_waypoint_stops_with_its_own_message(tmp_path):
    import pytest
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.clean = True
    cycle.hunt = {}
    sign = 1
    with pytest.raises(ValueError, match='PCA2 oscila'):
        for i in range(cycle.HUNT_LIMIT + 2):
            cycle.stall = None
            cycle.next_move({0: 0.0, 1: 0.0, 2: 8.0 * sign, 3: 0.0}, {0: 0, 1: 0, 2: 0, 3: 0}, i * .1)
            sign = -sign
    cycle.hunt = {}                                     # waypoint nuevo: la cuenta empieza de cero
    cycle.next_move({0: 0.0, 1: 0.0, 2: 8.0, 3: 0.0}, {0: 0, 1: 0, 2: 0, 3: 0}, 5.0)
    assert cycle.hunt[2] == (1, 0)


def test_lifecycle_lists_the_stair_movement_and_not_the_removed_modes(tmp_path):
    from eltronico_common.walk_cycle import MODE_ORDER
    assert MODE_ORDER == ('walk', 'paired', 'retract', 'extend', 'climb', 'stair', 'climb_n')   # teclas 1-7
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    assert [key for key, _ in cycle.state()['modes']] == list(MODE_ORDER)
    zero.start_walk(.02, 'stair')
    assert cycle.phase() == 'STAIR' and cycle.tolerance() == cycle.CLEAN_TOLERANCE_DEG
    assert len(cycle.waypoints) > len(cycle.stair)


def wait(zero, now, seconds, dt=.02):
    """Pasa el tiempo con los motores parados (run() se corta al desarmar)."""
    for _ in range(int(seconds / dt)):
        now += dt
        zero.tick(now, tui_alive=True, walk_alive=True)
        if zero.ctrl.armed:
            break
    return now


def test_a_failure_is_logged_blinks_and_is_retried_from_the_same_waypoint(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    log = []
    zero.on_failure = log.append
    zero.start_walk(.02, 'stair')
    now = run(zero, ctrl, feedback, cycle, 6)
    assert ctrl.armed and cycle.waypoint > 2
    # Atasco: un motor deja de responder (el feedback no cambia) -> "sin avance" -> fallo.
    frozen = {c: feedback[c].angle for c in range(4)}
    for _ in range(200):
        now += .02
        for c in range(4):
            feedback[c].angle, feedback[c].rpm = frozen[c], 0.0
        zero.tick(now, tui_alive=True, walk_alive=True)
        if not ctrl.armed:
            break
    assert not ctrl.armed and len(log) == 1
    record = log[0]
    stuck_index = zero.failure['snapshot']['waypoint']
    assert record['modo'] == 'stair' and record['fase'] == 'STAIR' and record['waypoint'] == stuck_index + 1
    assert record['reintento_automatico'] and set(record['angulos_deg']) == {'0', '1', '2', '3'}
    assert zero.blinking(now) and 'Reintento 1/3' in ctrl.message
    # Al cabo de RETRY_DELAY_S retoma solo, en el mismo waypoint, y sigue parpadeando un momento.
    now = wait(zero, now, zero.RETRY_DELAY_S + .1)
    assert ctrl.armed and cycle.phase() == 'STAIR' and cycle.waypoint == stuck_index
    assert zero.failure['resumed'] and zero.failure['retries'] == 1
    while ctrl.armed and now < 400:
        now = run(zero, ctrl, feedback, cycle, .5, start=now)
    assert cycle.done and zero.failure is None and not zero.blinking(now)


def test_space_cancels_the_retry_and_c_resumes_by_hand(tmp_path):
    import pytest
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    zero.start_walk(.02, 'stair')
    now = run(zero, ctrl, feedback, cycle, 4)
    for f in feedback:                        # 20/12: más rápido, a los 4 s puede pillarlo moviéndose
        f.rpm = 0.0
    zero.fail('PCA0: sin avance hacia la consigna.', now)
    point = zero.failure['snapshot']['waypoint']
    zero.stop('Parada de emergencia desde la TUI.')             # Espacio
    assert zero.failure['auto_at'] is None and not zero.blinking(now)
    now = wait(zero, now, zero.RETRY_DELAY_S + 1)
    assert not ctrl.armed                                       # no se retoma solo
    zero.resume_walk(now)                                       # C
    assert ctrl.armed and cycle.phase() == 'STAIR' and cycle.waypoint == point
    zero.stop('x')
    zero.failure = None
    with pytest.raises(ValueError):
        zero.resume_walk(now)


def test_after_three_retries_in_the_same_place_it_waits_for_c(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    zero.start_walk(.02, 'stair')
    now = run(zero, ctrl, feedback, cycle, 4)
    for f in feedback:                        # 20/12: más rápido, a los 4 s puede pillarlo moviéndose
        f.rpm = 0.0
    for attempt in range(zero.MAX_AUTO_RETRIES):
        zero.fail('PCA2 oscila alrededor del waypoint.', now)
        assert zero.failure['auto_at'] is not None
        now = wait(zero, now, zero.RETRY_DELAY_S + .06)
        assert ctrl.armed and zero.failure['retries'] == attempt + 1
    zero.fail('PCA2 oscila alrededor del waypoint.', now)
    assert zero.failure['auto_at'] is None and 'C: continuar' in ctrl.message and zero.blinking(now)


def test_mode_7_retracts_walks_like_the_approach_and_climbs(tmp_path):
    """20/12: aproximación, retráctil, avance = marcha de la aproximación (walk_cycle.json, 2 ciclos) y subida, sin N."""
    import pytest
    from eltronico_common.walk_cycle import MODE_ORDER, MODES, wrap
    assert MODE_ORDER.index('climb_n') == 6                          # tecla 7
    assert MODES['climb_n'][1][0] == ('APPROACH_STEP', 'cycle', 'walk_cycle.json', 2)
    assert MODES['climb_n'][1][2] == ('ADVANCE', 'pulses', None, None)        # 20/12 noche: a pulsos
    assert MODES['climb_n'][1][1] == ('RETRACT_FRONT', 'front', 180.0, None) and MODES['climb_n'][1][3][2] == 'stair'
    cycle, ctrl, zero, feedback = prepared(config(tmp_path, (-95, -185, -95, -185), (95, 185, 95, 185)))
    front = {'angle': 90.0, 'requests': []}

    def move_front(angle):
        front['requests'].append(angle)
        front['angle'] += max(-1, min(1, angle - front['angle']))
        return front['angle'] == angle

    cycle.front = move_front
    zero.start_walk(.02, 'climb_n')
    with pytest.raises(ValueError):
        cycle.next_phase(.03)                                         # no hay N
    seen, now = [], .02
    while ctrl.armed and now < 900:
        if cycle.phase() not in seen:
            seen.append(cycle.phase())
        assert not cycle.state()['waiting_next']
        now = run(zero, ctrl, feedback, cycle, .2, start=now)
    assert seen[:4] == ['APPROACH_STEP', 'RETRACT_FRONT', 'ADVANCE', 'STAIR'] and front['angle'] == 180
    assert cycle.done and 'completado' in ctrl.message
    assert all(abs(wrap(zero.joint_angle(c) - cycle.stair[-1][c])) <= 3 for c in range(4))


def test_a_failure_in_the_last_two_waypoints_counts_as_done_and_turns_green(tmp_path):
    from types import SimpleNamespace
    from eltronico_common.servos_ros2 import DeviceNode
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    log = []
    zero.on_failure = log.append
    zero.start_walk(.02, 'stair')
    total = len(cycle.waypoints)
    now = .02
    early = int(total * cycle.SUCCESS_TAIL_FRACTION) - 2
    while ctrl.armed and cycle.waypoint < early:
        now = run(zero, ctrl, feedback, cycle, .1, start=now)
    zero.fail('PCA0: sin avance hacia la consigna.', now)             # antes del 90 %: aún es fallo
    assert log and zero.failure is not None and not cycle.done
    for f in feedback:
        f.rpm = 0.0                                                   # patas quietas para poder continuar
    zero.resume_walk(now + .02)
    while ctrl.armed and cycle.waypoint < total - 2:
        now = run(zero, ctrl, feedback, cycle, .02, start=now)
    assert cycle.waypoint == total - 2                                # waypoint 68 de 69
    zero.fail('PCA0: gira al revés de la orden.', now)
    assert cycle.done and not ctrl.armed and zero.failure is None and len(log) == 1
    assert 'completado' in ctrl.message and not zero.blinking(now)
    colors = []
    node = SimpleNamespace(walk=cycle, leg_zero=zero, leds_phase='STAIR', leds_blink=None,
                           PHASE_LEDS=DeviceNode.PHASE_LEDS, PHASE_BRIGHTNESS=40,
                           extras=SimpleNamespace(set_color=lambda rgb, b, on=True: colors.append(tuple(rgb))))
    DeviceNode.update_phase_leds(node)
    assert colors == [(0, 255, 0)]                                   # verde


def test_retracted_front_leg_is_released_instead_of_holding(monkeypatch):
    from types import SimpleNamespace
    from eltronico_common import servos_ros2
    from eltronico_common.servos_ros2 import DeviceNode
    clock = {'t': 100.0}
    monkeypatch.setattr(servos_ros2.time, 'monotonic', lambda: clock['t'])
    micro = SimpleNamespace(angle=180.0, active=True)
    node = SimpleNamespace(microservo=micro, microservo_target=None, front_released=None, front_arrived=None,
                           FRONT_RELEASE_DEG=DeviceNode.FRONT_RELEASE_DEG, FRONT_RELEASE_S=DeviceNode.FRONT_RELEASE_S)
    node.stop_microservo = lambda: (setattr(micro, 'active', False), setattr(node, 'microservo_target', None))
    front = lambda angle: DeviceNode.front_to(node, angle)
    assert front(180.0) is False and micro.active                     # recién llegada: espera un poco
    clock['t'] += DeviceNode.FRONT_RELEASE_S + .01
    assert front(180.0) is True and not micro.active                  # señal cortada: no hace fuerza
    assert front(180.0) is True and not micro.active and node.microservo_target is None   # no se reactiva
    micro.angle, micro.active = 0.0, True                             # extendida: se mantiene activa
    assert front(0.0) is True and micro.active


def test_climb_walk_keeps_heading_with_the_imu_and_pushes_harder_in_advance(tmp_path):
    """20/12: en la subida, al andar, el rumbo de la IMU escala la zancada de cada cadera; en ADVANCE
    el mando máximo sube a 0,6. Calibra 1 s quieto al empezar."""
    import pytest
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    imu = {'rate': 0.0}
    zero.gyro_z = lambda: {'gyro': (0.0, 0.0, imu['rate']), 'accel': (0.0, 0.0, 9.8)}
    zero.start_walk(.02, 'climb_n')
    now = run(zero, ctrl, feedback, cycle, .5, start=.02)
    assert cycle.phase() == 'APPROACH_STEP' and 'calibrando la IMU' in cycle.detail and not any(ctrl.speeds)
    now = run(zero, ctrl, feedback, cycle, 1.0, start=now)
    assert cycle.imu_ref is not None
    imu['rate'] = 10.0                                               # gira a la izquierda 10 °/s
    now = run(zero, ctrl, feedback, cycle, 1.0, start=now)
    hips = {name: channel for name, channel, *_ in cycle.joints if name.startswith('hip')}
    assert cycle.heading > 5
    assert cycle.gains[hips['hip_left']][0] > 1 > cycle.gains[hips['hip_right']][0]
    assert 'rumbo' in cycle.detail
    imu['rate'] = 0.0
    while ctrl.armed and cycle.phase() != 'ADVANCE' and now < 300:
        now = run(zero, ctrl, feedback, cycle, .2, start=now)
    assert cycle.phase() == 'ADVANCE' and cycle.pulsing()           # 20/12 noche: avance a pulsos
    peak, pair = 0.0, False
    while ctrl.armed and cycle.phase() == 'ADVANCE' and now < 600:
        now = run(zero, ctrl, feedback, cycle, .02, start=now)
        peak = max(peak, run.peak)
        pair = pair or sum(bool(s) for s in ctrl.speeds) == 2
    assert peak == pytest.approx(.6) and pair                       # pulsos al 60 %, dos motores a la vez


def test_steer_sign_flips_if_correcting_makes_it_worse():
    from eltronico_common.walk_cycle import WalkCycle
    w = WalkCycle.__new__(WalkCycle)
    w.imu_ref, w.steer_flipped, w.steer_sign, w.steer_check = ((0, 0, 0), (0, 0, 1)), False, 1.0, None
    w.steer = WalkCycle.STEER_MAX
    w.heading = 10.0
    w.judge_steer_sign(1)
    w.heading = 16.0
    w.judge_steer_sign(2)
    assert w.steer_sign == -1.0 and w.steer_flipped


def test_advance_pulses_until_the_next_riser_is_20_cm_or_closer(tmp_path):
    """20/12 (noche): ADVANCE de climb_n = pulsos alternos empuje / compensación hasta que el ultrasonido
    marca <= 20 cm (3 lecturas seguidas); entonces la subida grabada, desde la postura en que quedó."""
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    sensor = {'cm': 60.0}
    zero.distance_cm = lambda: sensor['cm']
    zero.start_walk(.02, 'climb_n')
    now = .02
    while ctrl.armed and cycle.phase() != 'ADVANCE' and now < 300:
        now = run(zero, ctrl, feedback, cycle, .2, start=now)
    assert cycle.phase() == 'ADVANCE'
    knees = []
    while ctrl.armed and cycle.pulse_cycles < 3:             # más de los 2 ciclos sin sensor: sigue
        now = run(zero, ctrl, feedback, cycle, .02, start=now)
        knees.append(zero.joint_angle(2))
    assert cycle.phase() == 'ADVANCE' and '60 cm' in cycle.detail
    assert max(knees) > 10 and min(knees) < 0                # compensa (−5°) y empuja (+20° desde ahí)
    sensor['cm'] = 19.4                                      # 19,4 cm justos ya vale (20/12 noche)
    now = run(zero, ctrl, feedback, cycle, .2, start=now)
    assert cycle.phase() == 'STAIR' and zero.failure is None
    assert all(abs(cycle.initial[c] - wrap(zero.joint_angle(c))) < 15 for c in range(4))


def test_advance_without_sensor_does_the_two_cycles(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    zero.distance_cm = lambda: None
    zero.start_walk(.02, 'climb_n')
    seen, now = [], .02
    while ctrl.armed and now < 900:
        if cycle.phase() not in seen:
            seen.append(cycle.phase())
        now = run(zero, ctrl, feedback, cycle, .2, start=now)
    assert seen.index('ADVANCE') < seen.index('STAIR') and cycle.done and zero.failure is None


def test_advance_gives_up_if_the_riser_never_gets_close(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    zero.distance_cm = lambda: 80.0
    zero.start_walk(.02, 'climb_n')
    now = .02
    while ctrl.armed and now < 900 and 'contrahuella' not in str(zero.failure):
        now = run(zero, ctrl, feedback, cycle, .2, start=now)
    assert 'contrahuella' in str(zero.failure)


def test_remo_mode_rows_fast_without_micro_waypoints(tmp_path):
    """20/12: modo «remo» (botón andar de la tablet): 6 movimientos directos al 40 % + 6 empujones al 60 %
    por ronda, y para a < 19,3 cm."""
    from eltronico_common.walk_cycle import MODES, push_round, PUSH_SPEED, PUSH_MOVE_SPEED
    assert MODES['remo'][1] == [('ADVANCE', 'lift', 'pushes', None)]
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    points, speeds = push_round({c: 0.0 for _, c, *_ in cycle.joints}, cycle.joints)
    assert len(points) == 12 and sorted(set(speeds.values())) == [PUSH_MOVE_SPEED, PUSH_SPEED]
    sensor = {'cm': 40.0}
    zero.distance_cm = lambda: sensor['cm']
    zero.start_walk(.02, 'remo')
    now = .02
    while ctrl.armed and cycle.push_rounds < 1 and now < 120:
        now = run(zero, ctrl, feedback, cycle, .02, start=now)
    assert cycle.phase() == 'ADVANCE' and cycle.push_rounds == 1 and cycle.waypoint == 0
    sensor['cm'] = 19.0
    now = run(zero, ctrl, feedback, cycle, .2, start=now)
    assert cycle.done and zero.failure is None


def test_pulse_advance_starts_from_the_symmetric_compensation_pose(tmp_path):
    """20/12 (noche): tras andar, la postura es asimétrica; el avance a pulsos empieza compensando
    (rodillas a −5°, caderas a 0°) y luego empuja, para que el primer empuje sea igual en las dos patas."""
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    zero.distance_cm = lambda: 60.0
    zero.start_walk(.02, 'climb_n')
    now = .02
    while ctrl.armed and cycle.phase() != 'ADVANCE' and now < 300:
        now = run(zero, ctrl, feedback, cycle, .02, start=now)
    assert cycle.phase() == 'ADVANCE'
    names = [step[3] for step in zero.pulse_plan]
    assert names[0] == 'rodillas a -5°' and names[2] == 'caderas a +0°' and names[4] == 'caderas a -8°'
    while ctrl.armed and zero.pulse_stage < 4:                 # compensación hecha
        now = run(zero, ctrl, feedback, cycle, .02, start=now, dt=.002)
    hips = [c for name, c, *_ in cycle.joints if name.startswith('hip')]
    assert abs(zero.joint_angle(hips[0]) - zero.joint_angle(hips[1])) < 8


def test_stair_waypoints_run_faster(tmp_path):
    """20/12 (noche): en STAIR, mando máx. 0,50 (cerca de la consigna 0,40) y 0,05 s de espera por waypoint."""
    cycle, ctrl, zero, feedback = prepared(config(tmp_path, (-185,) * 4, (185,) * 4))
    zero.start_walk(.02, 'stair')
    assert cycle.phase() == 'STAIR' and cycle.speed_cap() == .5
    peak, now = 0.0, .02
    while ctrl.armed and now < 20:
        now = run(zero, ctrl, feedback, cycle, .1, start=now, dt=.005)
        peak = max(peak, run.peak)
    assert peak > .3


def test_pulse_advance_pushes_to_fixed_angles_in_step(tmp_path):
    """20/12 (noche, 2.ª prueba): empuje a ángulos fijos (caderas −8°, rodillas +10°) y compensación (rodillas
    −5°, caderas 0°); las dos caderas van acompasadas y no se pasan mucho de la meta."""
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.front = lambda angle: True
    zero.distance_cm = lambda: 60.0
    zero.start_walk(.02, 'climb_n')
    now = .02
    while ctrl.armed and cycle.phase() != 'ADVANCE' and now < 300:
        now = run(zero, ctrl, feedback, cycle, .02, start=now)
    names = [step[3] for step in zero.pulse_plan]
    assert names == ['rodillas a -5°', 'pausa', 'caderas a +0°', 'pausa entre pulsos',
                     'caderas a -8°', 'pausa', 'rodillas a +10°', 'pausa entre pulsos']
    hips = [c for name, c, *_ in cycle.joints if name.startswith('hip')]
    knees = [c for name, c, *_ in cycle.joints if name.startswith('knee')]
    gap, low = 0.0, 0.0
    while ctrl.armed and zero.pulse_stage < 6:                  # compensación y empuje de caderas
        now = run(zero, ctrl, feedback, cycle, .002, start=now, dt=.002)
        if zero.pulse_stage == 4:
            gap = max(gap, abs(zero.joint_angle(hips[0]) - zero.joint_angle(hips[1])))
            low = min(low, *(zero.joint_angle(c) for c in hips))
    assert gap < 6                                              # acompasadas
    assert low > -8 - 6                                         # no se pasan mucho de −8°
    while ctrl.armed and zero.pulse_stage < 7:
        now = run(zero, ctrl, feedback, cycle, .002, start=now, dt=.002)
    assert all(abs(zero.joint_angle(c) - 10) < 6 for c in knees)
