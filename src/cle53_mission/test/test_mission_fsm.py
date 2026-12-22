import pytest
from cle53_mission.core.mission_fsm import GREEN, Inputs, MissionFSM, RED, UNKNOWN

LANE = (10, 90, 90)


def test_tournament_passes_lane_command():
    f = MissionFSM('tournament')
    assert f.step(Inputs(lane_cmd=LANE, light=RED, stop_line=0.5), 0.05) == LANE


def test_mission2_uses_parking_command():
    assert MissionFSM('mission2').step(Inputs(lane_cmd=LANE, parking_cmd=(-100, -75, -75)), 0.05) == (-100, -75, -75)


@pytest.mark.parametrize('light', [GREEN, UNKNOWN])
def test_passes_when_not_red(light):
    f = MissionFSM('mission1')
    assert f.step(Inputs(lane_cmd=LANE, light=light, stop_line=0.5), 0.05) == LANE


def drive_to_wait(f):
    line = 1.5
    for _ in range(2000):
        cmd = f.step(Inputs(lane_cmd=LANE, light=RED, stop_line=line if line > 0.4 else None), 0.05)
        if f.state == 'WAIT':
            return line
        line -= 0.10 * 0.05 if cmd[1] else 0
    raise AssertionError('서지 않음')


def test_stops_in_zone_even_after_line_leaves_view():
    assert 0.10 < drive_to_wait(MissionFSM('mission1')) < 0.25


def test_starts_on_green_even_if_lane_follower_gave_up():
    f = MissionFSM('mission1')
    drive_to_wait(f)
    for _ in range(200):          # 10초 대기
        assert f.step(Inputs(lane_cmd=(10, 0, 0), light=RED), 0.05)[1:] == (0, 0)
    steer, left, right = f.step(Inputs(lane_cmd=(10, 0, 0), light=GREEN), 0.05)
    assert left == right > 0


def test_does_not_stop_again_right_after_crossing():
    f = MissionFSM('mission1')
    drive_to_wait(f)
    for _ in range(80):
        f.step(Inputs(lane_cmd=LANE, light=GREEN), 0.05)
    assert f.state == 'DRIVE'
    f.step(Inputs(lane_cmd=LANE, light=RED, stop_line=0.5), 0.05)
    assert f.state == 'DRIVE'


def test_speed_scale_never_stalls_motor():
    f = MissionFSM('mission1')
    assert f.step(Inputs(lane_cmd=(0, 90, 90), speed_scale=0.8), 0.05) == (0, 72, 72)
    assert f.step(Inputs(lane_cmd=(0, 70, 70), speed_scale=0.7), 0.05) == (0, 60, 60)
    assert f.step(Inputs(lane_cmd=(0, 0, 0), speed_scale=0.7), 0.05) == (0, 0, 0)


def test_emergency_stop_and_bad_mode():
    assert MissionFSM('mission1').step(Inputs(lane_cmd=LANE, front_obstacle=0.1), 0.05) == (10, 0, 0)
    with pytest.raises(ValueError):
        MissionFSM('abc')


def test_estop_follows_the_turning_path():
    from cle53_mission.core.mission_fsm import nearest_in_path as near
    args = (0.30, 1.40, 1.00)
    assert near([(0.29, 0.15)], 0, *args) == 0.15            # 직진이면 닿음
    assert near([(0.29, 0.15)], -40, *args) is None          # 왼쪽으로 도는 중이면 오른쪽 모서리는 지나침
    assert near([(0.0, 0.15)], -40, *args) == 0.15           # 정면은 돌아도 닿음
    assert near([(-0.32, 0.2)], -40, *args) == 0.2           # 도는 안쪽에 있으면 닿음
    assert near([(0.0, -0.1)], 0, *args) is None
