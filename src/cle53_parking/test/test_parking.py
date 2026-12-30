import math
import pytest
from cle53_parking.core.evaluate import trial
from cle53_parking.core.gap import GapDetector
from cle53_parking.core.geometry import CarGeometry, min_gap_length, s_curve
from cle53_parking.core.odometry import DeadReckoning, relative_pose
from cle53_parking.core.parking_fsm import ParkingFSM
from cle53_parking.core.simulator import ParkingSim, SimConfig, run_fsm


def test_s_curve_reaches_lateral():
    theta, back = s_curve(0.95, 1.4)
    assert 2 * 1.4 * (1 - math.cos(theta)) == pytest.approx(0.95)
    assert back > 0


def test_smaller_radius_needs_smaller_gap():
    assert min_gap_length(CarGeometry(min_turn_radius=1.2)) < min_gap_length(CarGeometry(min_turn_radius=1.8))


def test_gap_ignores_open_space_before_first_car():
    g = GapDetector()
    for i in range(700):
        s = i * 0.01
        near = 1.5 < s < 2.5 or s > 4.4
        g.update(s, 0.55 if near else None)
    assert g.gap == pytest.approx((2.5, 4.4), abs=0.05)
    assert g.side_distance == pytest.approx(0.55)


def test_gap_ignores_single_spike():
    g = GapDetector()
    for i in range(300):
        g.update(i * 0.01, 0.5 if i in (100, 101) else None)
    assert g.on_car is None or g.on_car is False
    assert g.gap is None


@pytest.mark.parametrize('slot', [0, 1])
@pytest.mark.parametrize('side_gap', [0.25, 0.40, 0.55])
def test_full_mission_without_errors(slot, side_gap):
    r = run_fsm(ParkingSim(SimConfig(first_car_slot=slot, side_gap=side_gap)), ParkingFSM())
    assert r['ok'], (r['why'], r['state'])
    assert r['t'] < 240            # 제한 시간 4분


def test_small_errors_mostly_succeed():
    ok = sum(trial((i, 1.2, 'all_small', False)) == 'ok' for i in range(20))
    assert ok >= 14


def test_no_gap_fails_safely():
    fsm = ParkingFSM()
    for _ in range(3000):
        steer, pwm = fsm.step([None] * 6, 0.05)
    assert fsm.state == 'FAILED' and pwm == 0


def test_relative_pose_and_lidar_correction():
    assert relative_pose((1.0, 2.0, math.pi / 2), (1.0, 3.0, math.pi / 2)) == pytest.approx((1.0, 0.0, 0.0))
    o = DeadReckoning(1.4)
    o.correct(0.5, 0.0, 0.0)
    o.correct(0.2, 0.0, 0.0)          # 후진하면 이동량이 줄어야 함
    assert o.travel == pytest.approx(0.2)
