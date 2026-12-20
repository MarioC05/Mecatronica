import pytest

from eltronico_sim.escalon import FRONT, Placer, StepApproach
from eltronico_sim.nodo_modos import ClimbReplay, ModeMachine, load_checkpoints

ZERO = {0: 0.0, 1: 0.0, 2: 0.0, 3: 0.0, FRONT: 0.0}


def replay(cps, angles, now):
    return ClimbReplay(cps, angles, now, 40.0)


def run_cycle(a, angles, t, range_cm, pitch=-1.7):
    """Avanza hasta el siguiente par de pasos (las patas llegan a cada consigna)."""
    start = a.cycles
    while a.cycles == start and a.state == 'ANDAR' and t < 1e4:
        goal = a.update(angles, range_cm, pitch, t)
        angles = {**angles, **goal}
        t += 0.05
    return angles, t


def test_checkpoint_speed_key():
    r = ClimbReplay([dict(ZERO), {**ZERO, 0: -12.0, 'v': 15.0}, {**ZERO, 'v': 100.0}], ZERO, 0.0, 40.0)
    r.update(ZERO, 0.6)            # llega al primero (0,5 s mínimo)
    r.update(ZERO, 1.2)
    assert r.index == 1 and r.duration == pytest.approx(12.0 / 15.0)


def test_approach_steps_until_threshold_then_places():
    a = StepApproach(dict(ZERO), 0.0, 27.5, [], replay)
    angles, t = dict(ZERO), 0.0
    for reading in (34.0, 31.0, 29.0):
        angles, t = run_cycle(a, angles, t, reading)
        assert a.state == 'ANDAR'
    angles, t = run_cycle(a, angles, t, 27.4)
    assert a.state == 'COLOCAR'


def test_approach_stops_when_reading_no_longer_drops():
    a = StepApproach(dict(ZERO), 0.0, 27.5, [], replay)
    angles, t = dict(ZERO), 0.0
    for reading in (30.0, 28.3, 28.2, 28.3, 28.2, 28.3):
        angles, t = run_cycle(a, angles, t, reading)
    assert a.state == 'COLOCAR'


def test_approach_gives_up_far_from_step():
    a = StepApproach(dict(ZERO), 0.0, 27.5, [], replay)
    angles, t = dict(ZERO), 0.0
    with pytest.raises(ValueError):
        for i in range(StepApproach.MAX_CYCLES + 2):
            angles, t = run_cycle(a, angles, t, 80.0 - 2 * i)


def test_placer_raises_feet_backs_off_when_sitting_and_finishes_nose_down():
    p = Placer(ZERO, -1.7, 0.0)
    t = 0.0
    for _ in range(40):            # 2 s quieto: pies a +4°, retráctil a recoger
        t += 0.05
        goal = p.update(-1.7, t)
    assert goal[0] == goal[1] == pytest.approx(4.0, abs=0.2) and goal[FRONT] == pytest.approx(60)
    for _ in range(10):            # se sienta: baja los pies y pone tope
        t += 0.05
        goal = p.update(-8.0, t)
    assert goal[0] < 4.0 and p.ceiling < 4.0
    for _ in range(12):            # morro apoyado 0,6 s
        t += 0.05
        p.update(+2.6, t)
    assert p.done


def test_button_7_enters_escalon():
    m = ModeMachine(lambda mode: None, load_checkpoints(),
                    lambda angles, now: StepApproach(angles, now, 27.5, [], replay))
    m.button({'boton': 'BTN_7', 'reconocido': True, 'repeticion': False})
    assert m.pending == 'ESCALON'
    m.make_gait = lambda mode: type('G', (), {'queue': []})()
    m.enter('ESCALON', dict(ZERO), 0.0, 40.0)
    assert m.step.state == 'ANDAR' and m.step.replay.goals[0] == ZERO


@pytest.mark.parametrize('distance,pitch', [(None, 0), (3, 0), (27, 55), (27, None)])
def test_bad_sensor_or_tilt_stops_before_first_push(distance, pitch):
    a = StepApproach(ZERO, 0, 27.5, [], replay)
    with pytest.raises(ValueError):
        for i in range(100):
            assert a.update(ZERO, distance, pitch, i * .05) == ZERO
    assert a.cycles == 0


def test_push_stops_at_edge_without_return_or_losing_turns():
    angles = {**ZERO, 0: 360, 2: -720}
    a = StepApproach(angles, 0, 27.5, [], replay)
    for i in range(500):
        distance = 34.4 if not a.cycles else 27.4
        goal = a.update(angles, distance, -2, i * .02)
        assert max(abs(goal[c] - angles[c]) for c in angles) <= .60001
        angles = goal
        if a.state == 'COLOCAR':
            break
    assert a.state == 'COLOCAR' and a.cycles == 1
    assert angles[0] == pytest.approx(354) and angles[2] == -720


def test_approach_only_holds_before_climb():
    angles = ZERO.copy()
    a = StepApproach(angles, 0, 27.5, None, replay)
    for i in range(800):
        pitch = 3 if a.state == 'COLOCAR' else -2
        angles = a.update(angles, 27.5, pitch, i * .02)
        if a.state == 'LISTO':
            break
    assert a.state == 'LISTO' and a.cycles == 0
    assert angles[FRONT] == pytest.approx(90)


def test_rise_aborts_on_sustained_pitch():
    angles = {**ZERO, 0: 180, 1: 180, FRONT: 90}
    a = StepApproach(angles, 0, 27.5, None, replay)
    assert a.state == 'LEVANTAR'
    a.update(angles, 4, -22, 0)
    with pytest.raises(ValueError, match='inclinación'):
        a.update(angles, 4, -22, .21)


def test_steps_alternate_before_final_placement():
    a = StepApproach(ZERO, 0, 27.5, None, replay)
    angles = ZERO.copy()
    swings = []
    for i in range(1500):
        angles = a.update(angles, 34.4, -2, i * .02)
        for knee in (2, 3):
            if angles[knee] < -15 and (not swings or swings[-1] != (a.cycles, knee)):
                assert abs(angles[5-knee]) < .01
                swings.append((a.cycles, knee))
        if a.cycles == 3:
            break
    assert swings == [(1, 3), (1, 2), (2, 2), (2, 3)]


def test_margin_prevents_starting_climb():
    a = StepApproach(ZERO, 0, 27.5, [ZERO], replay)
    a.margin = .005
    angles = ZERO.copy()
    with pytest.raises(ValueError, match='borde'):
        for i in range(1000):
            pitch = 3 if a.state == 'COLOCAR' else -2
            angles = a.update(angles, 27.5, pitch, i * .02)
    assert a.state == 'AVANZAR'


def test_approach_has_own_button_and_never_uses_step_factory():
    calls = []
    class Gait:
        queue = []
    machine = ModeMachine(lambda _: Gait(), [],
                          lambda a, t: calls.append('step'),
                          lambda a, t: calls.append('approach'))
    machine.button({'boton': 'BTN_5', 'reconocido': True})
    assert machine.pending == 'APROXIMACION'
    machine.enter(machine.pending, ZERO, 0, 40)
    assert calls == ['approach']
    machine.button({'boton': 'BTN_7', 'reconocido': True})
    machine.enter(machine.pending, ZERO, 0, 40)
    assert calls == ['approach', 'step']


def test_original_starts_standing_and_keeps_historical_speeds():
    from eltronico_sim.escalon import OriginalStepApproach
    a = OriginalStepApproach(ZERO, 0, 27.5, [ZERO], replay)
    assert a.state == 'ANDAR'
    assert a.replay.speeds == [15, 100, 100]
    assert a.replay.goals[0][0] == -12
