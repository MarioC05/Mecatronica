import math

import pytest

from eltronico_common.posicion import Joint, PositionLoop, unwrap_deg


def test_unwrap_crosses_zero():
    assert unwrap_deg(350, 10) == pytest.approx(20)
    assert unwrap_deg(10, 350) == pytest.approx(-20)


def test_gear_ratio_and_sign():
    j = Joint('knee_left', gear_ratio=-3.0)
    j.measure(100.0, 0.0)
    j.set_zero()
    j.measure(130.0, 0.1)  # +30° de motor -> -10° de articulación
    assert math.degrees(j.position) == pytest.approx(-10.0)
    assert j.to_servo_command(0.2) == pytest.approx(-0.2)


def test_several_motor_turns():
    j = Joint('hip_left', gear_ratio=3.0)
    j.measure(0.0, 0.0)
    j.set_zero()
    t, motor = 0.0, 0.0
    for _ in range(40):            # 40 * 30° = 1200° de motor = 400° de articulación
        motor += 30.0
        t += 0.05
        j.measure(motor % 360, t)
    assert math.degrees(j.position) == pytest.approx(400.0)


def test_target_is_clamped():
    loop = PositionLoop(Joint('hip_left', lower=math.radians(-3), upper=math.radians(3)))
    assert loop.set_target(math.radians(20)) is True
    assert loop.target == pytest.approx(math.radians(3))


def simulate(real_sign, configured_sign, target_deg, seconds=8.0, gear_ratio=-3.0,
             delay=2, limits=(-40.0, 40.0)):
    """Planta como el servidor: velocidad mínima por --deadband-us 25, 120 rpm a mando 1 y
    `delay` ciclos de 50 ms entre mandar y medir. Devuelve (joint, fallo, pico)."""
    j = Joint('knee_left', gear_ratio=gear_ratio, motor_sign=configured_sign,
              lower=math.radians(limits[0]), upper=math.radians(limits[1]))
    loop = PositionLoop(j)
    dt, t, motor, peak = 0.05, 0.0, 200.0, 0.0
    queue = [0.0] * delay
    j.measure(motor, t)
    j.set_zero()
    loop.set_target(math.radians(target_deg))
    for _ in range(int(seconds / dt)):
        command, fault = loop.step(dt)
        if fault:
            return j, fault, peak
        queue.append(command)
        u = queue.pop(0)
        if u:
            motor += real_sign * math.copysign((25 + 195 * abs(u)) / 220 * 720.0, u) * dt
        t += dt
        j.measure(motor % 360, t)
        peak = max(peak, abs(math.degrees(j.position)))
    return j, None, peak


def test_loop_reaches_target():
    for delay in (1, 2):
        j, fault, peak = simulate(1, 1, -20.0, delay=delay)
        assert fault is None
        assert math.degrees(j.position) == pytest.approx(-20.0, abs=2.5)
        assert peak < 24.0


def test_ramp_limits_speed():
    j, fault, _ = simulate(1, 1, -20.0, seconds=1.0, delay=1)   # 10°/s -> ~10° en 1 s
    assert fault is None
    assert -13.0 < math.degrees(j.position) < -7.0


def test_hip_at_its_limit():
    # Con 50 ms de retraso la cadera llega a +3° sin salirse del margen.
    j, fault, peak = simulate(1, 1, 3.0, gear_ratio=3.0, limits=(-3.0, 3.0), delay=1)
    assert fault is None and peak < 4.0
    # Con 100 ms el sobrepaso supera límite + margen (6°) y la vigilancia para el robot.
    j, fault, peak = simulate(1, 1, 3.0, gear_ratio=3.0, limits=(-3.0, 3.0), delay=2)
    assert fault is not None and 'fuera de' in fault and peak < 7.0


def test_reversed_sign_stops():
    _, fault, _ = simulate(-1, 1, -20.0)
    assert fault is not None


def test_measurement_out_of_limits_stops():
    j = Joint('hip_left', gear_ratio=3.0, lower=math.radians(-3), upper=math.radians(3))
    loop = PositionLoop(j)
    j.measure(0.0, 0.0)
    j.set_zero()
    j.measure(30.0, 0.05)       # +10° de articulación > 3° + 3° de margen
    command, fault = loop.step(0.05)
    assert command == 0.0 and 'fuera de' in fault


def test_no_target_holds_posture():
    j = Joint('hip_left')
    loop = PositionLoop(j)
    j.measure(50.0, 0.0)
    j.set_zero()
    command, fault = loop.step(0.05)
    assert fault is None and command == 0.0


def test_saved_reference_gives_absolute_position():
    # Calibrada con el motor en 350°; arranca con el motor en 20° (+30° de motor).
    j = Joint('knee_left', gear_ratio=-3.0)
    j.measure(20.0, 0.0)
    assert j.set_reference(350.0)
    assert math.degrees(j.position) == pytest.approx(-10.0)
    j.measure(50.0, 0.05)
    assert math.degrees(j.position) == pytest.approx(-20.0)


def test_reference_needs_feedback():
    assert not Joint('hip_left').set_reference(10.0)
