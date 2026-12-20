import math
import random

import pytest

from eltronico_gemelo.calibrar_imu import imu_vectors, mounting_rotation, stable_capture


def test_vibration_and_spikes_do_not_reject_a_stable_capture():
    rng = random.Random(21)
    samples = [
        ((rng.gauss(0, .7), rng.gauss(0, .5), rng.gauss(9.81, .6)),
         (rng.gauss(-2, 2.4), rng.gauss(0, 6), rng.gauss(0, 1)))
        for _ in range(75)
    ]
    samples[12] = (2, 2, 7), (0, 29, 0)
    samples[41] = (-3, 0, 7), (0, -26, 0)
    accel, bias = stable_capture(samples)
    assert math.dist(accel, (0, 0, 9.81)) < .4
    assert math.dist(bias, (-2, 0, 0)) < 2


def test_sustained_change_in_attitude_is_rejected():
    samples = [((0, 0, 9.81), (0, 0, 0))] * 40 + [((0, 4.9, 8.5), (0, 0, 0))] * 40
    with pytest.raises(ValueError, match='postura cambió'):
        stable_capture(samples)


def test_zero_acceleration_is_rejected_and_zero_gyro_is_valid():
    imu = {'accel_m_s2': dict.fromkeys('xyz', 0), 'gyro_deg_s': dict.fromkeys('xyz', 0)}
    with pytest.raises(ValueError, match='Aceleración'):
        imu_vectors(imu)
    imu['accel_m_s2']['z'] = 9.81
    assert imu_vectors(imu) == ((0, 0, 9.81), (0, 0, 0))


def test_either_raised_side_produces_the_same_rotation():
    level = (0, 9.81, 0)
    assert mounting_rotation(level, (0, 8.5, 4.9), 'left') == mounting_rotation(
        level, (0, 8.5, -4.9), 'right')


def test_pitch_reference_and_yaw_gain():
    from eltronico_gemelo.calibrar_imu import align_pitch, yaw_gain

    axes = mounting_rotation((0, 0, 9.81), (0, 4.9, 8.5), 'left')
    assert align_pitch(axes, (-4.9, 0, 8.5)) == axes
    assert yaw_gain(90, 'left') == yaw_gain(-90, 'right') == 1
    with pytest.raises(ValueError):
        yaw_gain(90, 'right')
    reversed_lateral = mounting_rotation((0, 0, 9.81), (0, -4.9, 8.5), 'left')
    assert align_pitch(reversed_lateral, (-4.9, 0, 8.5)) == axes
    assert align_pitch(axes, (0, 4.9, 8.5))[0] == (0, -1, 0)
    with pytest.raises(ValueError):
        align_pitch(axes, (0, 0, 9.81))
