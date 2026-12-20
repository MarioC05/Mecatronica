import math

from eltronico_sim.nodo_andar import CHANNEL_JOINT, CMD_TO_DEG_S, advance_targets
from eltronico_sim.rueda import MODES, WheelGait


def test_command_scale_matches_robot():
    # Mando 1 = 120 rpm de motor = 40 rpm de articulación (engranaje 3:1).
    assert math.isclose(CMD_TO_DEG_S, 240.0, rel_tol=1e-6)


def test_channels_are_the_robot_ones():
    assert CHANNEL_JOINT == {0: 'hip_right', 1: 'hip_left', 2: 'knee_right', 3: 'knee_left'}


def test_targets_follow_command_and_respect_leash():
    targets = {c: 0.0 for c in range(4)}
    measured = {c: 0.0 for c in range(4)}
    out = advance_targets(targets, measured, {2: 0.5}, 0.02, 15.0)
    assert math.isclose(out[2], 2.4) and out[3] == 0.0
    out = advance_targets(targets, measured, {2: 1.0}, 1.0, 15.0)
    assert out[2] == 15.0


def test_step_mode_moves_one_knee_with_ideal_motor():
    """Motor ideal: en paso a paso sólo hay mando para una rodilla cada vez y nunca para caderas."""
    gait = WheelGait()
    gait.set_mode('pasos_adelante')
    angles = {c: 0.0 for c in range(4)}
    targets = dict(angles)
    t = 0.0
    gait.start(dict(angles), t)
    for _ in range(3000):
        t += 0.02
        cmds = gait.update(dict(angles), {'gyro': (0.0, 0.0, 0.0), 'accel': (0.0, 0.0, 9.81)}, t)
        assert len(cmds) <= 1 and not set(cmds) & {0, 1}
        targets = advance_targets(targets, angles, cmds, 0.02, 15.0)
        angles = dict(targets)
    assert gait.turns >= 2 and 'pasos_adelante' in MODES


def test_turning_alternates_forward_and_reverse():
    from eltronico_sim.nodo_andar import SimWheelGait
    gait = SimWheelGait()
    gait.REVERSE_KNEES = (2, 3)
    gait.imu_ok = True
    gait.effects = {2: -1.1, 3: 1.4}
    gait.heading, gait.target, gait.net = 0.0, 60.0, 0
    first = gait.choose_knee(True)
    gait.net += first[1]
    second = gait.choose_knee(True)
    assert {first, second} == {(3, 1), (2, -1)}


def avoid_gait(dist):
    from eltronico_sim.nodo_andar import SimWheelGait
    gait = SimWheelGait()
    gait.REVERSE_KNEES = (2, 3)
    gait.OBST_CM, gait.avoid_angle = 25.0, 90.0   # como lo pone el nodo
    gait.set_mode('esquivar')
    gait.start({c: 0.0 for c in range(4)}, 0.0)
    gait.avoid['initial'] = gait.dist = dist
    gait.imu_ok = True
    return gait


def glance(gait, dist):
    """Llega al rumbo del vistazo con esa lectura."""
    assert gait.avoid['state'] == 'COMPROBAR'
    gait.heading, gait.dist = gait.target, dist
    return gait.avoid_decide()


def test_detects_while_approaching_and_glance_says_tube():
    gait = avoid_gait(120.0)
    assert gait.avoid_decide() is False and gait.avoid['state'] == 'FINAL'
    gait.dist = 22.0
    assert gait.avoid_decide() is True and gait.avoid['state'] == 'COMPROBAR' and gait.target == 30.0
    glance(gait, 45.0)                    # de lado ve lo de detrás: estrecho = tubo
    assert gait.avoid['state'] == 'GIRAR' and gait.target == 90.0
    assert gait.avoid['check']['result'] == 'tubo'


def test_glance_says_step_and_stops_in_front():
    gait = avoid_gait(120.0)
    gait.avoid_decide()
    gait.dist = 22.0
    gait.avoid_decide()
    glance(gait, 25.5)                    # ≈ 22/cos30: pared
    assert gait.avoid['state'] == 'VOLVER' and gait.target == 0.0 and gait.avoid['wall']
    gait.heading = 0.0
    assert gait.avoid_decide() is False and gait.avoid['state'] == 'FINAL'
    gait.dist = 15.0                      # pared: ya no vuelve a esquivar
    assert gait.avoid_decide() is False
    gait.dist = 7.0
    assert gait.avoid_decide() is None


def test_backs_up_then_glances_before_turning():
    gait = avoid_gait(5.0)
    assert gait.avoid_decide() is True and gait.avoid['state'] == 'RETROCEDER' and gait.target == 0.0
    gait.effects = {2: -1.1, 3: 1.4}
    assert gait.choose_knee(True)[1] == -1
    gait.dist = 21.0
    assert gait.avoid_decide() is True and gait.avoid['state'] == 'COMPROBAR'
    assert gait.avoid['check']['base'] == 21.0
    glance(gait, None)                    # sin eco de lado: estrecho
    assert gait.avoid['state'] == 'GIRAR' and gait.target == 90.0


def test_backup_has_a_turn_limit():
    gait = avoid_gait(5.0)
    gait.BACKUP_MAX_TURNS = 3
    gait.avoid_decide()
    for _ in range(3):
        assert gait.avoid_decide() is True and gait.avoid['state'] == 'RETROCEDER'
    gait.avoid_decide()
    assert gait.avoid['state'] == 'COMPROBAR'


def test_sees_tube_again_after_straightening_and_goes_around_more():
    gait = avoid_gait(120.0)
    gait.avoid_decide()
    gait.dist = 22.0
    gait.avoid_decide()
    glance(gait, 45.0)
    gait.avoid.update(state='FINAL', count=40)
    gait.heading, gait.dist = 0.0, 18.0   # al enderezar: otra vez algo cerca
    assert gait.avoid_decide() is True and gait.avoid['state'] == 'RETROCEDER'
    gait.dist = 21.0
    gait.avoid_decide()
    glance(gait, 50.0)
    assert gait.avoid['state'] == 'GIRAR' and gait.avoid['pass_turns'] == gait.REAVOID_TURNS
    assert gait.avoid['reavoid'] == 1


def test_goes_around_the_side_it_can_spin_in_place():
    # Como en la captura del 19/12: sólo PCA3 va atrás; a la izquierda sólo gira avanzando.
    gait = avoid_gait(120.0)
    gait.REVERSE_KNEES = (3,)
    gait.effects = {2: -1.8, 3: 2.1}
    gait.reverse_effects = {2: None, 3: -2.0}
    assert not gait.spins_in_place(1) and gait.spins_in_place(-1)
    gait.avoid_decide()
    gait.dist = 22.0
    gait.avoid_decide()
    assert gait.target == -30.0             # el vistazo, también hacia donde gira sin avanzar
    glance(gait, 45.0)
    assert gait.avoid['state'] == 'GIRAR' and gait.target == -90.0 and gait.avoid['side_changed']
    gait.heading = -40.0
    for _ in range(4):                    # girando a la derecha: adelante y atrás alternados
        o = gait.choose_knee(True)
        gait.net += o[1]
    assert abs(gait.net) <= 1


def test_keeps_preferred_side_when_it_can_spin():
    gait = avoid_gait(120.0)
    gait.effects = {2: -1.8, 3: 2.1}
    gait.reverse_effects = {2: 1.7, 3: -2.0}
    gait.avoid_decide()
    gait.dist = 22.0
    gait.avoid_decide()
    glance(gait, 45.0)
    assert gait.target == 90.0 and not gait.avoid.get('side_changed')


def test_anomalous_turn_is_not_learned():
    from eltronico_sim.nodo_andar import SimWheelGait
    gait = SimWheelGait()
    gait.set_mode('pasos_adelante')
    angles = {0: 180.0, 1: 180.0, 2: 0.0, 3: 0.0}
    gait.start(angles, 0.0)
    gait.phase, gait.queue, gait.imu_ok = 'STEP', [(3, 1)], True
    gait.effects = {2: -1.5, 3: 1.5}
    gait.step_update(angles, 1.0)                 # empieza la vuelta de PCA3
    gait.heading = 33.0                           # resbalón: giró 33°
    angles[3] = gait.turn['target']
    gait.step_update(angles, 2.0)                 # llega
    gait.step_update(angles, 3.0)                 # tras la pausa: se mide
    assert gait.turns == 1 and gait.effects[3] == 1.5 and 'anómala' in gait.detail


def test_stalled_knee_lets_the_other_turn_then_retries():
    from eltronico_sim.nodo_andar import SimWheelGait
    gait = SimWheelGait()
    gait.set_mode('pasos_adelante')
    angles = {0: 180.0, 1: 180.0, 2: 0.0, 3: 0.0}
    gait.start(angles, 0.0)
    gait.phase, gait.queue = 'STEP', [(3, 1)]
    gait.step_update(angles, 1.0)
    angles[3] = -110.0                     # avanza algo y se queda ahí
    gait.step_update(angles, 2.0)
    assert gait.step_update(angles, 6.0) == {}   # > 3 s sin avanzar: no para
    assert gait.turn is None and gait.queue[:2] == [(2, 1), (3, 1)] and 'ATASCO 1/3' in gait.detail
    gait.stalls = gait.MAX_STALLS
    gait.step_update(angles, 7.0)
    gait.step_update(angles, 8.0)
    import pytest
    with pytest.raises(ValueError, match='atascos seguidos'):
        gait.step_update(angles, 12.0)
