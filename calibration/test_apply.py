import copy
import os
import sys
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import apply  # noqa: E402

V, MISSING = apply.load()


def changed(**kw):
    v = copy.deepcopy(V)
    v.update({k.replace('__', '.'): x for k, x in kw.items()})
    return v


def test_generated_files_are_up_to_date():
    for path, text in apply.build()[0].items():
        assert open(path, encoding='utf-8').read() == text, 'python3 calibration/apply.py 를 실행하세요'


def test_steering_stays_locked_until_measured():
    assert 'STEER_CALIBRATED = false' in apply.header(V, ['steering.angle_to_pot'])
    assert 'STEER_CALIBRATED = true' in apply.header(V, [])


def test_steering_table_uses_all_points_and_any_direction():
    v = changed(steering__angle_to_pot=[[-25, 800], [-10, 640], [0, 520], [20, 250]])
    assert apply.steering_table(v) == [(-100, 800), (-40, 640), (0, 520), (100, 250)]


@pytest.mark.parametrize('bad', [[[-30, 300], [30, 700]], [[-30, 300], [0, 200], [30, 700]], [[-30, 0], [0, 512], [30, 700]]])
def test_bad_steering_values_are_rejected(bad):
    with pytest.raises(apply.CalibrationError):
        apply.steering_table(changed(steering__angle_to_pot=bad))


def test_speed_line_and_size_rule():
    k, db = apply.speed_line([[60, 0.08], [80, 0.16], [100, 0.24]])
    assert k == pytest.approx(0.004) and db == 40
    with pytest.raises(apply.CalibrationError):
        apply.ros_params(changed(body__width=0.65), [])


def test_lidar_position_is_converted_to_bumper_frame():
    v = changed(sensors__lidar={'x': 0.95, 'y': 0.1, 'z': 0.1, 'yaw_deg': 180.0})
    p = apply.ros_params(v, [])['obstacle_detector_node']['ros__parameters']
    assert (p['mount_x'], p['mount_y'], p['mount_yaw_deg']) == (-0.1, -0.05, 180.0)
