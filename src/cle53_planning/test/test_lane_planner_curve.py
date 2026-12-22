import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from cle53_planning.core.lane_planner import LanePlanner, lane_path

R = 2.7                                       # 2차로 중심 반경(m), 왼쪽 곡선
ys = np.linspace(0.4, 2.2, 30)
CURVE = tuple(np.polyfit(ys, np.sqrt(R ** 2 - ys ** 2) - R, 2))


def car(lane, dist, w=0.55, length=1.3):
    """곡선 위에 놓인 차에서 라이다에 보이는 뒷면과 안쪽 옆면의 점."""
    r, a = R - (0.9 if lane == 1 else 0.0), dist / R
    pts = []
    for k in np.linspace(-w / 2, w / 2, 8):
        pts.append(((r + k) * math.cos(a) - R, (r + k) * math.sin(a)))
    for k in np.linspace(0, length, 8):
        b = a + k / r
        pts.append(((r - w / 2) * math.cos(b) - R, (r - w / 2) * math.sin(b)))
    x, y = zip(*pts)
    return NS(x_min=min(x), x_max=max(x), y_min=min(y), y_max=max(y), xs=x, ys=y)


@pytest.mark.parametrize('dist', [1.0, 1.8, 2.5])
@pytest.mark.parametrize('lane', [1, 2])
def test_car_on_curve_blocks_only_its_own_lane(lane, dist):
    near = LanePlanner()._nearest(CURVE, [car(lane, dist)])
    assert near[3 - lane] is None
    assert near[lane] == pytest.approx(dist * (1.0 if lane == 2 else 1.0), abs=0.25)


def test_changes_lane_on_curve():
    p = LanePlanner()
    shift, _ = p.update(CURVE, [car(2, 2.4)])
    assert p.target == 1 and shift == pytest.approx(-0.33, abs=0.05)


def test_path_length_and_direction():
    pts, d, s = lane_path((0.0, 0.0, 0.1))
    assert s[-1] == pytest.approx(4.0, abs=0.1)
    assert np.allclose(pts[:, 0], 0.1) and np.allclose(d, [0.0, 1.0])
