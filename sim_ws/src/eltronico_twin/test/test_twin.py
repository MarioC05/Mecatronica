import json
import math
from pathlib import Path

import numpy as np
import pytest

from eltronico_twin.geometry import Model, read_stl
from eltronico_twin.tracking import Calibration, Tracker

PACKAGE = Path(__file__).resolve().parents[1]
URDF = PACKAGE.parent / 'eltronico/urdf/eltronico.urdf'


@pytest.fixture(scope='module')
def model():
    return Model(URDF)


@pytest.fixture()
def calibration(model):
    return Calibration(model, json.loads((PACKAGE / 'config/referencia.json').read_text()))


def test_exporta_cad_y_caja_en_milimetros(model, calibration, tmp_path):
    reference = model.link_transforms(calibration.pose(dict.fromkeys(range(4), 0)))
    pose = calibration.pose({0: 90, 1: 0, 2: -45, 3: 0}, 90)
    transforms = model.link_transforms(pose)
    assert math.degrees(pose['hip_left']) == pytest.approx(30)
    assert model.joint_angle('motor_hip_left_joint', pose) == pytest.approx(math.pi / 2)
    assert not np.allclose(reference['shin_left'], transforms['shin_left'])
    assert np.allclose(reference['shin_right'], transforms['shin_right'])
    current = model.bounds(transforms)
    swept = current.union(model.bounds(reference))
    model.export(tmp_path, transforms, current, swept)
    vertices = read_stl(tmp_path / 'robot.stl').reshape(-1, 3)
    assert len(vertices) > 10000
    np.testing.assert_allclose(vertices.min(axis=0), current.low * 1000, atol=.0001)
    np.testing.assert_allclose(vertices.max(axis=0), current.high * 1000, atol=.0001)
    assert np.all(swept.low <= current.low) and np.all(swept.high >= current.high)


def state(angle, unreliable=None):
    return {'servos': [{'channel': i, 'angle_deg': angle, 'feedback_age_s': .01,
                        'rpm': None if i == unreliable else 0} for i in range(4)],
            'microservo': {'commanded_angle': 90}}


def test_tracking_referencia_wrap_y_perdida(calibration):
    tracker = Tracker(calibration)
    assert tracker.update(state(358, unreliable=2), 1.0) is None
    assert tracker.update({**state(358), 'armed': True}, 1.01) is None
    pose = tracker.update(state(358), 1.05)
    assert pose['hip_left'] == 0
    assert pose['front_pitch'] == pytest.approx(math.pi / 4)
    pose = tracker.update(state(4), 1.1)
    assert math.degrees(pose['hip_left']) == pytest.approx(2)
    pose = tracker.update(state(355), 1.15)
    assert math.degrees(pose['hip_left']) == pytest.approx(-1)
    assert tracker.update(state(355, unreliable=2), 1.2) is None
    assert tracker.update(state(355), 1.3) is None
    assert tracker.lost


def test_salto_imposible_no_se_integra(calibration):
    tracker = Tracker(calibration)
    assert tracker.update(state(0), 1.0) is not None
    assert tracker.update(state(120), 1.05) is None
    assert tracker.lost
