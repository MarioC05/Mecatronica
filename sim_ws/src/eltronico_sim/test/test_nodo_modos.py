from eltronico_sim.nodo_andar import SimWheelGait
from eltronico_sim.nodo_modos import ClimbReplay, ModeMachine, load_checkpoints

ANGLES = {0: 180.0, 1: 180.0, 2: -1440.0, 3: -725.0}


def make_gait(mode):
    gait = SimWheelGait()
    gait.REVERSE_KNEES = (2, 3)
    gait.set_mode(mode)
    return gait


def press(m, button, repeat=False):
    m.button({'boton': button, 'reconocido': True, 'repeticion': repeat})


def machine():
    return ModeMachine(make_gait, load_checkpoints())


def test_mode_buttons_switch_and_play_stops():
    m = machine()
    for button, mode in (('BTN_1', 'TELEOP'), ('BTN_3', 'ANDAR'), ('BTN_9', 'ESQUIVAR')):
        press(m, button)
        assert m.pending == mode
        m.enter(m.pending, ANGLES, 1.0, 40.0)
        m.pending = None
        assert m.gait.phase == 'CAL'
    press(m, 'BTN_PLAY')
    assert m.pending == 'QUIETO'


def test_climb_needs_zero_then_play_while_still():
    m = machine()
    press(m, 'BTN_PLAY')
    assert m.pending is None
    press(m, 'BTN_0')
    press(m, 'BTN_PLAY')
    assert m.pending == 'SUBIDA'
    m.enter('TELEOP', ANGLES, 0.0, 40.0)
    press(m, 'BTN_0')
    assert not m.climb_ready                 # en marcha: primero parar


def test_repeats_are_ignored():
    m = machine()
    press(m, 'BTN_3', repeat=True)
    assert m.pending is None


def test_teleop_orders_queue_single_knee_turns():
    m = machine()
    m.enter('TELEOP', ANGLES, 0.0, 40.0)
    assert m.gait.queue == []
    assert not m.wants_update() or m.gait.phase == 'CAL'
    m.gait.phase = 'STEP'
    assert not m.wants_update()              # sin orden no da vueltas solo
    press(m, 'BTN_2')
    press(m, 'BTN_2')
    press(m, 'BTN_8')
    assert [d for _, d in m.gait.queue] == [1, 1, -1]
    assert m.gait.queue[0][0] != m.gait.queue[1][0]   # adelante: alterna rodillas
    press(m, 'BTN_4')
    assert len(m.gait.queue) == 3            # cola llena
    assert m.wants_update()


def test_teleop_turn_uses_learned_effects():
    m = machine()
    m.enter('TELEOP', ANGLES, 0.0, 40.0)
    m.gait.effects = {2: -3.0, 3: 2.5}       # aprendido al revés que el valor por defecto
    assert m.teleop_move('izquierda') == (3, 1)
    assert m.teleop_move('derecha') == (2, 1)


def test_climb_replay_aligns_turns_and_finishes():
    cps = load_checkpoints()
    climb = ClimbReplay(cps, ANGLES, 0.0, speed_deg_s=40.0)
    for c in (2, 3):
        assert abs(climb.goals[0][c] - ANGLES[c]) <= 180.0   # la vuelta más cercana
    t, angles = 0.0, dict(ANGLES)
    while not climb.done and t < 200.0:
        angles = climb.update(angles, t)     # sigue la consigna perfectamente
        t += 0.02
    assert climb.done and climb.index == len(cps) - 1
