from pathlib import Path

from eltronico_sim.cubo import verificar
from eltronico_sim.geometry import Model
from eltronico_sim.nodo_cubo import CubeTracker

URDF = Path(__file__).resolve().parents[2] / 'eltronico' / 'urdf' / 'eltronico.urdf'
MODEL = Model(URDF)
LYING = {'hip_left': 180.0, 'knee_left': 0.0, 'hip_right': 180.0, 'knee_right': 0.0, 'front_pitch': 90.0}


def test_walk_pose_fits_and_only_evaluates_when_it_moves():
    tracker = CubeTracker(MODEL, step_deg=2.0)
    cur = tracker.evaluate(0.0, LYING, 'ANDAR')
    assert cur['fits'] and cur['size'][1] <= 250.0
    assert not tracker.moved({**LYING, 'knee_left': 1.0})
    assert tracker.moved({**LYING, 'knee_left': 2.5})
    s = tracker.state()
    assert s['fits_always'] and s['by_mode']['ANDAR'] == s['max'] and s['margin_mm'] >= 0


def test_counts_poses_outside_and_keeps_worst():
    tracker = CubeTracker(MODEL, side_mm=200.0)   # cubo más pequeño: el robot no cabe
    tracker.evaluate(1.0, LYING, 'TELEOP')
    s = tracker.state()
    assert s['outside'] == 1 and not s['fits_always']
    assert s['first_out']['mode'] == 'TELEOP' and s['worst']['t'] == 1.0


def test_log_can_be_verified_again(tmp_path):
    from eltronico_sim.cubo import Registro
    reg = Registro(tmp_path / 'cubo.jsonl', URDF, MODEL, origen='test')
    tracker = CubeTracker(MODEL, registro=reg)
    for i in range(5):
        tracker.evaluate(i * 0.1, {**LYING, 'knee_left': -40.0 * i, 'knee_right': 40.0 * i}, 'ANDAR')
    reg.cerrar()
    report = verificar(tmp_path / 'cubo.jsonl', URDF)
    assert report['posturas'] == 5 and report['reproduce_registro'] and report['modelo_igual']
    assert report['cabe_siempre'] == tracker.state()['fits_always']
