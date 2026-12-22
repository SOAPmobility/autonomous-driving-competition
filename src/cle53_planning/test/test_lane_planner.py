from types import SimpleNamespace as NS
import pytest
from cle53_planning.core.lane_planner import LanePlanner, PlannerParams

STRAIGHT = (0.0, 0.0, 0.0)


def obs(x, y, w=0.55):
    return NS(x_min=x - w / 2, x_max=x + w / 2, y_min=y, y_max=y + 0.3)


def run(p, obstacles, n=60, poly=STRAIGHT, **kw):
    for _ in range(n):
        out = p.update(poly, obstacles, 0.05, **kw)
    return out


def test_moves_to_lane1_when_lane2_blocked():
    p = LanePlanner()
    assert run(p, [obs(0.0, 1.5)])[0] == pytest.approx(-0.9)


def test_ignores_obstacle_in_other_lane_and_off_road():
    p = LanePlanner()
    assert run(p, [obs(-0.9, 1.5), obs(1.2, 1.0)]) == (0.0, 1.0)


def test_alternating_layout_goes_1_2_1():
    p = LanePlanner()
    run(p, [obs(0.0, 1.5)])
    assert p.target == 1
    run(p, [obs(-0.9, 1.5)])
    assert p.target == 2
    run(p, [obs(0.0, 1.5)])
    assert p.target == 1


def test_waits_while_side_is_occupied():
    p = LanePlanner()
    run(p, [obs(0.0, 1.5)], side_left=0.3)
    assert p.target == 2
    run(p, [obs(0.0, 1.5)], side_left=1.0)
    assert p.target == 1


def test_detector_switching_lane_does_not_double_shift():
    p = LanePlanner()
    run(p, [obs(0.0, 1.5)])
    # 1차로로 옮긴 뒤: 2차로 중심은 오른쪽 0.9m 에 보임 -> 인식기가 1차로(0m)로 갈아탐
    for c in (0.3, 0.6, 0.9):
        p.update((0, 0, c), [], 0.05)
    shift, _ = p.update((0, 0, 0.0), [], 0.05)
    assert p.ref_lane == 1 and shift == pytest.approx(0.0)


def test_tournament_never_changes_lane():
    p = LanePlanner(PlannerParams(avoid=False))
    assert run(p, [obs(0.0, 0.5)])[0] == 0.0
