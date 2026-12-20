import math

import pytest

from eltronico_gemelo.gemelo_desplazamiento import ImuDisplacement


@pytest.mark.parametrize('axis', [0, 1, 2])
def test_acceleration_moves_along_each_axis_and_recenters(axis):
    tracker = ImuDisplacement()
    tracker.update((0, 0, 9.81), (0, 0, 0), 0, None)
    for _ in range(10):
        accel = [0, 0, 9.81]
        accel[axis] += 1.2
        tracker.update(accel, (0, 0, 0), 0, .05)
    assert tracker.position[axis] > .1
    assert all(abs(value) < 1e-8 for i, value in enumerate(tracker.position) if i != axis)
    for _ in range(20):
        accel = [0, 0, 9.81]
        accel[axis] -= 1.2
        tracker.update(accel, (0, 0, 0), 0, .05)
    assert tracker.position[axis] < .1
    tracker.reset()
    assert tracker.position == tracker.velocity == (0, 0, 0)


def test_rest_and_pitch_do_not_create_translation():
    tracker = ImuDisplacement()
    tracker.update((0, 0, 9.81), (0, 0, 0), 0, None)
    for i in range(1, 11):
        pitch = math.radians(i * 3)
        accel = (-9.81 * math.sin(pitch), 0, 9.81 * math.cos(pitch))
        tracker.update(accel, (0, 60, 0), 0, .05)
    assert math.hypot(*tracker.position) < .01
    assert math.degrees(tracker.tilt()[1]) == pytest.approx(30, abs=.1)
    for _ in range(20):
        tracker.update(accel, (0, 0, 0), 0, .05)
    assert tracker.velocity == (0, 0, 0)


def test_axis_gain_corrects_a_reversed_direction_and_scale():
    from eltronico_gemelo.gemelo_desplazamiento import displacement_gain

    assert displacement_gain((-.15, 0, 0), (.15, 0, 0), 0, .30) == -2
    assert displacement_gain((0, 0, .3), (0, 0, -.3), 2, .30) == 1
    with pytest.raises(ValueError):
        displacement_gain((.15, 0, 0), (.2, 0, 0), 0, .30)
    with pytest.raises(ValueError):
        displacement_gain((.1, .2, 0), (-.1, 0, 0), 0, .30)


def test_horizontal_mounting_correction_rotates_motion_without_changing_height():
    tracker = ImuDisplacement()
    tracker.axis_yaw = math.pi / 2
    tracker.update((0, 0, 9.81), (0, 0, 0), 0, None)
    for _ in range(10):
        tracker.update((1.2, 0, 10.81), (0, 0, 0), 0, .05)
    x, y, z = tracker.position
    assert x == pytest.approx(0, abs=1e-8)
    assert y > .1 and z > .1
