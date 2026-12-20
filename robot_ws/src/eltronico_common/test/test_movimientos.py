"""Pestañas GRABAR y REPETIR: checkpoints, mover dos motores juntos y reproducir."""
import json

import pytest

from eltronico_common.movimientos import Movimientos
from eltronico_common.walk_cycle import replay_waypoints, wrap
from test_walk_cycle import ORIENTATIONS, config, prepared, run


def test_checkpoints_are_added_undone_saved_and_loaded(tmp_path):
    mov = Movimientos(tmp_path / 'movimientos')
    assert mov.state()['guardados'] == []
    with pytest.raises(ValueError):
        mov.save()
    mov.add({0: 0.0, 1: 1.0, 2: 2.0, 3: 3.0})
    mov.add({0: -244.71, 1: 1.0, 2: 2.0, 3: 3.0})
    mov.add({0: 9.0, 1: 9.0, 2: 9.0, 3: 9.0})
    mov.undo()
    path = mov.save('prueba')
    data = json.loads(path.read_text())
    assert data['checkpoints'][1]['0'] == -244.71                # sin envolver
    assert mov.state()['guardados'] == ['prueba'] and mov.state()['ultimo_guardado'] == 'prueba'
    assert mov.load('prueba') == [{0: 0.0, 1: 1.0, 2: 2.0, 3: 3.0}, {0: -244.71, 1: 1.0, 2: 2.0, 3: 3.0}]
    assert mov.load() == mov.load('prueba')
    with pytest.raises(ValueError):
        mov.load('../servos')                                    # sin rutas
    with pytest.raises(ValueError):
        mov.add({0: 1.0, 1: None, 2: 0.0, 3: 0.0})
    mov.clear()
    assert mov.state()['checkpoints'] == [] and Movimientos(tmp_path / 'movimientos').saved == ['prueba']


def test_replay_goes_short_to_the_first_checkpoint_then_keeps_the_recorded_direction():
    start = {0: 116.0, 1: 0.0, 2: 0.0, 3: 0.0}
    points = [{0: -244.0, 1: 0.0, 2: 0.0, 3: 0.0},             # = 116 + 360: ya está ahí
              {0: -44.0, 1: -90.0, 2: 0.0, 3: 0.0}]             # +200° grabados, no -160°
    path = replay_waypoints(start, points)
    assert path[0] == {c: wrap(points[0][c]) for c in range(4)}
    steps = [wrap(b[0] - a[0]) for a, b in zip(path, path[1:])]
    assert all(0 < s <= 5.0 for s in steps)                       # siempre hacia +
    assert sum(steps) == pytest.approx(200.0)
    hips = [p[1] for p in path[1:]]
    assert hips == sorted(hips, reverse=True) and hips[-1] == -90.0   # las dos a la vez
    assert max(abs(wrap(b[c] - a[c])) for a, b in zip(path, path[1:]) for c in range(4)) <= 5.0 + 1e-9


def test_keys_5_and_6_move_two_joints_together_in_the_same_joint_direction(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    zero.keyboard_command('jog_group', .1, channel=[2, 3], speed=.2)
    zero.tick(.12, tui_alive=True)
    expected = [0, 0, .2 * ORIENTATIONS[2][0], .2 * ORIENTATIONS[3][0]]
    assert ctrl.speeds == pytest.approx(expected) and ctrl.armed
    zero.keyboard_command('jog_group', .2, channel=[2, 3], speed=.2)   # tecla mantenida
    for now in (.17, .22, .27, .32):
        zero.tick(now, tui_alive=True)
    assert ctrl.speeds == pytest.approx(expected)
    for now in (.37, .42, .47):                                       # tecla soltada
        zero.tick(now, tui_alive=True)
    assert not ctrl.armed and ctrl.speeds == [0, 0, 0, 0] and zero.reference_confirmed
    with pytest.raises(ValueError):
        zero.keyboard_command('jog_group', .7, channel=[2, 2], speed=.2)
    zero.orientations.pop(1)
    zero.keyboard_command('jog_group', .8, channel=[0, 1], speed=.2)
    assert not ctrl.armed and 'PCA1' in ctrl.message


def test_replay_follows_the_checkpoints_and_finishes(tmp_path):
    cycle, ctrl, zero, feedback = prepared(config(tmp_path))
    cycle.replay = [{0: 0.0, 1: 0.0, 2: 30.0, 3: 30.0}, {0: -40.0, 1: -40.0, 2: 30.0, 3: 30.0}]
    zero.start_walk(.02, 'replay')
    assert cycle.phase() == 'REPLAY' and cycle.tolerance() == cycle.CLEAN_TOLERANCE_DEG
    now = .02
    for _ in range(40):
        now = run(zero, ctrl, feedback, cycle, 10, start=now)
        if not ctrl.armed:
            break
    assert cycle.done and 'completado' in ctrl.message
    final = {c: zero.joint_angle(c) for c in range(4)}
    assert all(abs(final[c] - cycle.replay[-1][c]) <= 3 for c in range(4))
