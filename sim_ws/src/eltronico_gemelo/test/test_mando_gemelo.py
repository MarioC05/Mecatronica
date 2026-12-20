import math

from sensor_msgs.msg import JointState

from eltronico_gemelo.mando_gemelo import JOINTS, SliderCommand, read_joints

ZERO = {name: 0.0 for name in JOINTS}
MEASURED = {'hip_left': 0.01, 'knee_left': -0.3, 'hip_right': -0.02, 'knee_right': -0.1}


def test_first_reading_is_only_baseline():
    logic = SliderCommand(math.radians(0.2))
    assert logic.update(ZERO, MEASURED) is None
    assert logic.update(ZERO, MEASURED) is None


def test_untouched_joints_keep_measured_position():
    logic = SliderCommand(math.radians(0.2))
    logic.update(ZERO, MEASURED)
    command = logic.update(dict(ZERO, knee_left=-0.5), MEASURED)
    assert command == [0.01, -0.5, -0.02, -0.1]


def test_no_repeat_and_waits_for_measure():
    logic = SliderCommand(math.radians(0.2))
    logic.update(ZERO, {})
    assert logic.update(dict(ZERO, knee_left=-0.5), {}) is None
    assert logic.update(dict(ZERO, knee_left=-0.5), MEASURED) is not None
    assert logic.update(dict(ZERO, knee_left=-0.5), MEASURED) is None


def test_read_joints_filters():
    msg = JointState(name=['knee_left', 'front_pitch', 'hip_left'], position=[-0.2, 1.0, math.nan])
    assert read_joints(msg) == {'knee_left': -0.2}


def test_parse_mode():
    from eltronico_gemelo.modo_gemelo import SIMULATION, TWIN, parse_mode
    assert parse_mode('gemelo') == TWIN
    assert parse_mode(' Simulacion ') == SIMULATION
    assert parse_mode('otro') is None and parse_mode(None) is None
