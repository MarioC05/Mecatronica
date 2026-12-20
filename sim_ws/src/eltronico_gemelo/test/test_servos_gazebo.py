import math

import pytest

from eltronico_common.posicion import Joint, PositionLoop
from eltronico_gemelo.servos_gazebo import SimServer, joint_speed, motor_angle, servo_rpm


def test_rpm_matches_server_simulation():
    assert servo_rpm(0.0) == 0.0
    assert servo_rpm(1.0) == pytest.approx(120.0)
    assert servo_rpm(-0.01) == pytest.approx(-(25 + 1.95) / 220 * 120)


def test_minimum_joint_speed_is_about_27_deg_s():
    # El margen de arranque de 25 µs da ~27°/s de articulación con la reducción 3:1.
    assert abs(math.degrees(joint_speed(0.001, -3.0))) == pytest.approx(27.3, abs=0.2)


def test_feedback_matches_position_node_sign():
    # Con mando positivo el feedback crece (motor_sign=+1) y la articulación va a negativo.
    speed = joint_speed(0.1, -3.0)
    assert speed < 0
    j = Joint('hip_left', gear_ratio=-3.0, motor_sign=1)
    j.measure(motor_angle(0.0, -3.0), 0.0)
    j.set_zero()
    j.measure(motor_angle(speed * 0.1, -3.0), 0.1)
    assert j.position == pytest.approx(speed * 0.1)


def test_arm_heartbeat_and_limit():
    s = SimServer(limit=0.5)
    s.arm(0.0, feedback_ok=False, rpms=[0] * 4)
    assert not s.armed
    s.arm(0.0, feedback_ok=True, rpms=[0, 10, 0, 0])
    assert not s.armed
    s.arm(0.0, feedback_ok=True, rpms=[0] * 4)
    assert s.armed
    assert s.set_command(0, 0.6) is False and s.commands[0] == 0.0
    assert s.set_command(0, 0.3) and s.commands[0] == 0.3
    s.check(0.4)
    assert s.armed
    s.check(0.6)
    assert not s.armed and s.commands == [0.0] * 4


def test_loop_with_gazebo_model_reaches_target():
    j = Joint('knee_left', gear_ratio=-3.0, lower=math.radians(-45), upper=math.radians(190))
    loop = PositionLoop(j)
    pos, t, dt = 0.0, 0.0, 0.05
    j.measure(motor_angle(pos, -3.0), t)
    j.set_zero()
    loop.set_target(math.radians(30))
    for _ in range(100):
        command, fault = loop.step(dt)
        assert fault is None
        pos += joint_speed(command, -3.0) * dt
        t += dt
        j.measure(motor_angle(pos, -3.0), t)
    assert math.degrees(pos) == pytest.approx(30.0, abs=2.5)
