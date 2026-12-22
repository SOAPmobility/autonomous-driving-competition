import math
import os

import cv2
import numpy as np
import pytest

from cle53_sim.core.referee import Referee
from cle53_sim.core.world import FRONT, LAYOUTS, SCALE, START, Track

EDU = os.path.expanduser(os.environ.get('EDU_REPO', '~/2027-Gyeonggi-AutoDriving-Competition'))
TEXTURE = os.path.join(EDU, 'src/simulation_pkg/models/race_track/materials/textures/track.png')
needs_edu = pytest.mark.skipif(not os.path.exists(TEXTURE), reason='EDU_REPO 에 교육용 레포 경로가 필요')


@pytest.fixture(scope='module')
def track():
    return Track(cv2.imread(TEXTURE))


@needs_edu
def test_start_is_center_of_lane2(track):
    x, y, _ = track.lane_pose(*START['T1'])
    o, i = track.lateral(x, y)
    assert o / (o + i) == pytest.approx(0.25, abs=0.03)
    assert (o + i) / SCALE == pytest.approx(1.8, abs=0.25)      # 차로 2개 폭


@needs_edu
def test_staying_in_lane_is_running_and_leaving_is_out(track):
    x, y, yaw = track.lane_pose(*START['T1'])
    ref = Referee(track)
    assert ref.update(0.0, x, y, yaw, 1.0, 0.03) is None
    assert ref.cross == 0
    # 오른쪽(바깥)으로 실제 0.5m 밀면 바퀴가 실선을 넘음
    ox, oy = x + math.sin(yaw) * 0.5 * SCALE, y - math.cos(yaw) * 0.5 * SCALE
    assert ref.update(0.1, ox, oy, yaw, 1.0, 0.03) == 'OUT'


@needs_edu
def test_center_line_is_penalty_only_when_not_avoiding(track):
    x, y, yaw = track.lane_pose(*START['T1'])
    lx, ly = x - math.sin(yaw) * 0.45 * SCALE, y + math.cos(yaw) * 0.45 * SCALE
    for allow, count in ((False, 1), (True, 0)):
        ref = Referee(track, allow_center=allow)
        ref.update(0.0, x, y, yaw, 1.0, 0.03)
        ref.update(0.1, lx, ly, yaw, 1.0, 0.03)
        ref.update(0.2, lx, ly, yaw, 1.0, 0.03)                 # 계속 밟고 있으면 한 번으로 셈
        assert ref.cross == count and ref.result is None


@needs_edu
def test_collision_and_five_second_stop(track):
    x, y, yaw = track.lane_pose(*START['T1'])
    ahead = (x + math.cos(yaw) * (FRONT + 1.0), y + math.sin(yaw) * (FRONT + 1.0), yaw)
    assert Referee(track).update(0.0, x, y, yaw, 1.0, 0.03, [ahead]) == 'COLLISION'
    ref = Referee(track)
    ref.update(0.0, x, y, yaw, 1.0, 0.1)
    out = [ref.update(0.1 * k, x, y, yaw, 0.0, 0.1) for k in range(1, 60)]
    assert out[40] is None and out[-1] == 'STOPPED'


@needs_edu
def test_obstacles_leave_a_free_lane(track):
    for name in ('A', 'B'):
        poses = [track.lane_pose(*o) for o in LAYOUTS[name]]
        assert len(poses) >= 1
        for x, y, _ in poses:
            o, i = track.lateral(x, y)
            assert min(abs(o / (o + i) - 0.25), abs(o / (o + i) - 0.75)) < 0.05
        for a, b in zip(poses, poses[1:]):
            assert np.hypot(a[0] - b[0], a[1] - b[1]) / SCALE > 2.0
