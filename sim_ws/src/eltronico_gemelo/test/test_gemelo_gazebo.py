import math

from eltronico_gemelo.gemelo_gazebo import OUTPUT_JOINTS, twin_targets, update_joints


def test_targets_order_and_pinions():
    joints = dict(zip(OUTPUT_JOINTS, [0.1, -0.2, 0.3, -0.4, 0.5]))
    targets = twin_targets(joints)
    assert targets[:5] == [0.1, -0.2, 0.3, -0.4, 0.5]
    assert [round(v, 9) for v in targets[5:]] == [0.3, -0.6, 0.9, -1.2]


def test_update_ignores_unknown_and_nan():
    joints = {name: 0.0 for name in OUTPUT_JOINTS}
    assert update_joints(joints, ['knee_left', 'other'], [-0.35, 1.0])
    assert not update_joints(joints, ['hip_left'], [math.nan])
    assert joints['knee_left'] == -0.35 and joints['hip_left'] == 0.0 and 'other' not in joints


def test_swap_sides_moves_real_left_to_urdf_right():
    joints = dict(zip(OUTPUT_JOINTS, [0.1, -0.2, 0.3, -0.4, 0.5]))
    targets = twin_targets(joints, swap_sides=True)
    assert targets[:5] == [0.3, -0.4, 0.1, -0.2, 0.5]
    assert [round(v, 9) for v in targets[5:]] == [0.9, -1.2, 0.3, -0.6]


def test_twin_copies_positions_visible_in_tui_before_zero_confirmation():
    from eltronico_gemelo.gemelo_gazebo import calibrated_joints

    state = {
        'cero_ir': {'configured': False, 'preview_zero': True},
        'servos': [
            {'servo': 1, 'angle_relative_deg': 30, 'orientation_calibrated': True,
             'feedback_age_s': 0.01},
            {'servo': 2, 'angle_relative_deg': 90, 'orientation_calibrated': False,
             'feedback_age_s': 0.01},
        ],
    }
    assert calibrated_joints(state, [2, 4, 1, 3]) == {'hip_right': math.radians(30)}
    state['cero_ir']['preview_zero'] = False
    assert calibrated_joints(state, [2, 4, 1, 3]) == {}
