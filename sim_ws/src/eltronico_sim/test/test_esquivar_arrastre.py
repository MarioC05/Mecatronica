"""Lógica de esquivar por arrastre con un robot ideal: el giróscopo sigue el giro mandado."""
import math

from eltronico_sim.esquivar_arrastre import DragAvoider, DragParams, step_gait

DT = 0.02
TURNING = ('TURN_AWAY', 'TURN_OTHER_SIDE', 'FACE', 'TURN_SIDE', 'WIDE_OBSTACLE')
DRIVING = ('FORWARD', 'SHIFT', 'UNSTICK')


def simulate(params, obstacle, seconds=200.0, turn_rate_deg_s=15.0):
    """obstacle(heading, t_forward) -> distancia o None. Gira a turn_rate al girar sobre sí mismo."""
    core = DragAvoider(params)
    gyro, t, fwd_time = 0.0, 0.0, 0.0
    for _ in range(int(seconds / DT)):
        t += DT
        if core.state in TURNING:
            before = core.q[1]
            core.step(t, obstacle(core.heading, fwd_time), gyro)
            # Rodilla izq. hacia atrás (q1 baja) = giro positivo con turn_sign = +1.
            gyro += turn_rate_deg_s * DT * (1 if core.q[1] < before else -1)
        else:
            core.step(t, obstacle(core.heading, fwd_time), gyro)
            if core.state in DRIVING:
                fwd_time += DT
        if core.state == 'STOPPED':
            break
    return core


def test_narrow_obstacle_is_bypassed_and_course_recovered():
    def tube(heading, fwd):
        return 0.17 if 5.0 < fwd < 6.0 and abs(heading) < 30 else None
    core = simulate(DragParams(), tube)
    names = [e[0] for e in core.events]
    assert names[:8] == ['SETTLE', 'CALIBRATE', 'FORWARD', 'TURN_AWAY', 'SHIFT', 'FACE', 'LOOK', 'TURN_SIDE']
    assert names[-1] == 'FORWARD'
    assert abs(core.heading) <= DragParams().heading_tol_deg + 1


def test_wide_obstacle_stops_facing_it():
    def wall(heading, fwd):
        return 0.17 if fwd > 5.0 and abs(heading) < 80 else None
    core = simulate(DragParams(), wall)
    names = [e[0] for e in core.events]
    assert 'TURN_OTHER_SIDE' in names and names[-2:] == ['WIDE_OBSTACLE', 'STOPPED']
    assert abs(core.heading) <= DragParams().heading_tol_deg + 1


def test_pose_reaches_drag_pose_from_zero():
    core = DragAvoider(DragParams())
    t = 0.0
    while core.state == 'POSE' and t < 30:
        t += DT
        q = core.step(t, None, 0.0)
    assert core.state == 'SETTLE'
    assert math.isclose(q[4], math.pi / 2, abs_tol=1e-6)
    assert math.isclose(q[0], math.radians(120), abs_tol=1e-6)
    assert math.isclose(math.remainder(q[3] - q[1] - math.pi, 2 * math.pi), 0.0, abs_tol=1e-6)


def test_gyro_bias_is_removed():
    core = DragAvoider(DragParams(avoid=False, kp=0.0, ki=0.0))
    t, bias = 0.0, 0.5
    for _ in range(int(60 / DT)):
        t += DT
        core.step(t, None, bias * t)
    assert core.state == 'FORWARD'
    assert abs(core.heading) < 0.1


def test_step_gait_is_continuous():
    prev = step_gait(0.0, -60, 40, 20)
    for i in range(1, 1001):
        cur = step_gait(i / 1000, -60, 40, 20)
        assert abs(cur[0] - prev[0]) < 1.0 and abs(cur[1] - prev[1]) < 1.0
        prev = cur


def run_plane(tube_x=0.6, tube_y=0.0, speed=0.011, seconds=2000.0):
    """Robot ideal en el plano (sensor en el morro) con un tubo de 11 cm. Devuelve (core, traza)."""
    tube_r = 0.055
    core = DragAvoider(DragParams())
    gyro = t = x = y = 0.0
    trace = []
    for _ in range(int(seconds / DT)):
        t += DT
        a = math.radians(core.heading)
        dx, dy = tube_x - x, tube_y - y
        bearing = math.degrees(math.atan2(dy, dx)) - core.heading
        dist = math.hypot(dx, dy) - tube_r
        rng = dist if abs((bearing + 180) % 360 - 180) < 15 and dist < 2 else None
        before = core.q[1]
        core.step(t, rng, gyro)
        if core.state in TURNING:
            gyro += 15.0 * DT * (1 if core.q[1] < before else -1)
        elif core.state in DRIVING:
            x += speed * DT * math.cos(a)
            y += speed * DT * math.sin(a)
        trace.append((core.state, x, y))
        if x > tube_x + 0.5:
            break
    return core, trace


def test_tube_shift_until_clear_then_straight():
    """Se desplaza a un lado hasta dejar de ver el tubo y sigue recto con el rumbo inicial."""
    robot_half, tube_r = 0.125, 0.055
    core, trace = run_plane()
    names = [e[0] for e in core.events]
    assert 'TURN_AWAY' in names and 'STOPPED' not in names
    assert core.state == 'FORWARD' and abs(core.heading) <= DragParams().heading_tol_deg + 1
    # Al pasar a la altura del tubo, el costado del robot no lo toca.
    # Morro entre el tubo y 25 cm más allá: el costado del cuerpo está a su altura.
    beside = [abs(y) for _, x, y in trace if 0.6 - 0.06 < x < 0.6 + 0.25]
    assert beside and min(beside) > robot_half + tube_r, min(beside)
    # Tras la esquiva va recto: y no cambia en el último tramo.
    ys = [y for state, _, y in trace[-500:] if state == 'FORWARD']
    assert max(ys) - min(ys) < 0.01


def test_short_false_echoes_are_ignored():
    """Ecos de 0,1 m durante 0,4 s cada 1,6 s (balanceo): no esquiva; un obstáculo fijo, sí."""
    def run(obstacle):
        core = DragAvoider(DragParams())
        t = 0.0
        while t < 60:
            t += DT
            core.step(t, obstacle(t), 0.0)
        return [e[0] for e in core.events]
    assert 'TURN_AWAY' not in run(lambda t: 0.1 if t % 1.6 < 0.4 else 1.1)
    assert 'TURN_AWAY' in run(lambda t: 0.17 if t > 30 else 1.1)
    # Pierna parada delante del sensor (< 15 cm): no es un obstáculo.
    assert 'TURN_AWAY' not in run(lambda t: 0.09)


def test_stuck_turn_unsticks_then_retries():
    """Gira sin que el giróscopo cambie (rodillas al aire): avanza para desvararse y reintenta."""
    core = DragAvoider(DragParams())
    t, gyro, stuck_until = 0.0, 0.0, None
    while t < 120:
        t += DT
        before = core.q[1]
        core.step(t, 0.17 if core.state == 'FORWARD' and t < 40 else None, gyro)
        if core.state == 'UNSTICK' and stuck_until is None:
            stuck_until = t
        if core.state in TURNING and stuck_until is not None:
            gyro += 15.0 * DT * (1 if core.q[1] < before else -1)
    names = [e[0] for e in core.events]
    assert 'UNSTICK' in names
    assert names[names.index('UNSTICK') + 1] == 'TURN_AWAY'
    assert 'STOPPED' not in names


def stride_params(**kw):
    base = dict(gait='stride', front_deg=0.0, stride_knee_deg=-25.0, stride_stance=0.5,
                stride_knee_in_stance=True, stride_period_s=2.0)
    base.update(kw)
    return DragParams(**base)


def test_stride_keeps_short_arcs_and_speed_limit():
    """De pie: cadera en -10±12°, rodilla entre -25° y 0°, ≤30°/s, también girando; nunca vueltas."""
    core = DragAvoider(stride_params())
    t, prev = 0.0, None
    seen = set()
    for i in range(int(120 / DT)):
        t += DT
        # Obstáculo a ratos: también recorre los giros.
        q = core.step(t, 0.17 if 40 < t < 45 else None, 0.0)
        seen.add(core.state)
        deg = [math.degrees(v) for v in q]
        if core.state not in ('POSE', 'SETTLE', 'CALIBRATE'):
            assert -22.5 <= deg[0] <= 2.5 and -22.5 <= deg[2] <= 2.5, deg
            assert -25.5 <= deg[1] <= 0.5 and -25.5 <= deg[3] <= 0.5, deg
        if prev is not None:
            assert max(abs(a - b) for a, b in zip(deg[:4], prev[:4])) <= 30.0 * DT + 1e-6
        prev = deg
    assert 'TURN_AWAY' in seen and 'FORWARD' in seen


def test_stride_stalled_motor_blocks_and_stops_pushing():
    """Una cadera que no sigue la orden más de 1 s: BLOCKED y la orden pasa a la posición medida."""
    core = DragAvoider(stride_params())
    t = 0.0
    while t < 60 and core.state != 'BLOCKED':
        t += DT
        measured = list(core.q[:4])
        if core.state == 'FORWARD':
            measured[0] = math.radians(20.0)      # cadera izquierda frenada (fuera de su arco)
        core.step(t, None, 0.0, measured)
    assert core.state == 'BLOCKED'
    q = core.step(t + DT, None, 0.0, measured)
    assert math.isclose(q[0], math.radians(20.0))


def test_slow_motor_waits_instead_of_blocking():
    """Rodilla que va lenta (la mitad de lo mandado) pero avanza: la orden espera y no hay BLOCKED."""
    core = DragAvoider(DragParams(avoid=False))
    t, knee = 0.0, None
    while t < 120:
        t += DT
        measured = list(core.q[:4])
        if core.state == 'FORWARD':
            knee = measured[1] if knee is None else knee + 0.5 * (core.q[1] - knee) * DT
            measured[1] = knee
        core.step(t, None, 0.0, measured)
    assert core.state == 'FORWARD'
    assert abs(core.q[1] - knee) < math.radians(DragParams().stall_deg) + 0.2


def test_wheel_one_motor_moves_one_knee_at_a_time():
    """Rueda de un motor: en cada ciclo cambia como mucho una rodilla y las caderas no se mueven."""
    core = DragAvoider(DragParams(wheel_one_motor=True, knee_offset_deg=0.0, avoid=False, kp=0.0, ki=0.0))
    t, prev, turns = 0.0, None, 0
    while t < 60:
        t += DT
        q = core.step(t, None, 0.0)
        if core.state == 'FORWARD' and prev is not None:
            moved = [i for i in range(4) if abs(q[i] - prev[i]) > 1e-9]
            assert moved in ([], [1], [3]), moved
        prev = list(q)
    assert core.q[1] < -2 * math.pi       # la izquierda ha dado más de una vuelta
    assert abs(core.q[3] - core.q[1]) <= math.radians(DragParams().wheel_step_deg) + 1e-6


def run_one_motor(g_left, g_right, seconds=400.0, kick=0.0):
    """Robot ideal: cada grado de rodilla gira el cuerpo g_left o g_right grados; kick = golpe de rumbo a mitad."""
    core = DragAvoider(DragParams(wheel_one_motor=True, knee_offset_deg=0.0, avoid=False))
    t, gyro, prev = 0.0, 0.0, None
    while t < seconds:
        t += DT
        q = core.step(t, None, gyro)
        if prev is not None and core.state in ('STEP_CAL', 'FORWARD'):
            gyro += g_left * math.degrees(abs(q[1] - prev[1])) + g_right * math.degrees(abs(q[3] - prev[3]))
        if kick and abs(t - seconds / 2) < DT / 2:
            gyro += kick
        prev = list(q)
    return core


def test_step_calibration_measures_each_leg_and_pid_holds_heading():
    core = run_one_motor(0.05, -0.02)          # la izquierda tuerce a +yaw y la derecha a −yaw
    assert core.leg_gain is not None
    assert math.isclose(core.leg_gain[0], 0.05, abs_tol=0.01)
    assert math.isclose(core.leg_gain[1], -0.02, abs_tol=0.01)
    assert core.state == 'FORWARD' and abs(core.heading) < 3.0


def test_pid_recovers_after_heading_kick():
    core = run_one_motor(0.05, -0.02, seconds=600.0, kick=20.0)
    assert abs(core.heading) < 3.0
