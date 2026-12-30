"""가상 트랙 폐루프 시험: 합성 카메라 영상 + 가상 라이다 -> 실제 인지·판단 코드 -> 차량 이동.

  cd ros2_ws && source install/setup.bash && python3 -m pytest -q src/planning/test
속도·차폭·점선 규격은 가정값이므로 통과해도 실차 저속 시험은 따로 해야 한다.
"""
import math
import os

import cv2
import numpy as np
import pytest

from perception.core.config import build_birdeye, build_dataclass, load_yaml_params
from perception.core.lane import LINE_DASHED, LINE_SOLID, LaneDetector, LaneParams
from perception.core.obstacles import ObstacleParams, process_scan
from planning.core.avoid import AVOID, BLOCKED, Avoider, Obstacles
from planning.core.config import avoid_defaults, build_avoid_params, build_control_params, control_defaults
from planning.core.control import LaneTarget, PurePursuit

cv2.setNumThreads(1)     # 병렬로 돌릴 때 서로 느려지지 않게
PARAMS = os.path.join(os.path.dirname(__file__), '../../bringup/config/params.yaml')
TOP = 0         # 영상에서 바닥을 그리기 시작하는 줄 (실측 카메라는 지평선이 화면 밖 위쪽이라 맨 윗줄부터 바닥)
CAR_HALF_W, REAR_OVERHANG = 0.28, 0.20
SOLID, DASHED = 'solid', 'dashed'


class World:
    """직선(radius=None) 또는 왼쪽으로 굽은 트랙. 좌표 (s, d): s = 진행 거리, d = 오른쪽(+)."""

    def __init__(self, lines, boxes=(), dash=(0.5, 0.5), radius=None):
        self.lines, self.boxes, self.dash, self.radius = lines, list(boxes), dash, radius

    def to_track(self, x, y):
        if self.radius is None:
            return y, x
        rx, ry = x + self.radius, y
        return np.arctan2(ry, rx) * self.radius, np.hypot(rx, ry) - self.radius

    def paint(self, x, y):
        s, d = self.to_track(x, y)
        img = np.full(np.shape(x), 70, np.uint8)
        for ld, kind in self.lines:
            on = np.abs(d - ld) <= 0.025
            if kind == DASHED:
                on &= np.mod(s, sum(self.dash)) < self.dash[0]
            img[on] = 230
        return img


def ray_box(ox, oy, dx, dy, box):
    """원점에서 (dx, dy) 방향 광선이 축 정렬 상자 (x0, x1, y0, y1)에 닿는 거리(없으면 inf)."""
    with np.errstate(divide='ignore', invalid='ignore'):
        tx = np.stack([(box[0] - ox) / dx, (box[1] - ox) / dx])
        ty = np.stack([(box[2] - oy) / dy, (box[3] - oy) / dy])
    t0 = np.maximum(tx.min(0), ty.min(0))
    t1 = np.minimum(tx.max(0), ty.max(0))
    return np.where((t1 >= t0) & (t1 > 0), np.maximum(t0, 0), np.inf)


class Sim:
    def __init__(self, world, x=0.0, y=0.0):
        prm = {**control_defaults(), **avoid_defaults(), **load_yaml_params(PARAMS)}
        get = prm.__getitem__
        self.w = world
        self.be = build_birdeye(get)
        self.det = LaneDetector(self.be, build_dataclass(LaneParams, 'lane', get))
        self.ctrl = PurePursuit(build_control_params(get))
        self.av = Avoider(build_avoid_params(get))
        self.op = build_obstacle_params(prm)
        self.x, self.y, self.th = x, y, 0.0      # 앞범퍼 위치는 뒷바퀴 축에서 앞으로 L
        self.L = self.ctrl.p.bumper_to_rear_axle
        v, u = np.mgrid[TOP:480, 0:640]
        g = self.be.image_to_ground(np.stack([u.ravel(), v.ravel()], 1).astype(float))
        # 인식에 쓰이는 바닥 범위의 픽셀만 그린다
        use = (np.abs(g[:, 0]) < 1.6) & (g[:, 1] < 2.6)
        self.pix = (v.ravel()[use], u.ravel()[use])
        self.gx, self.gy = g[use].T.astype(np.float32)
        self.rng = np.random.default_rng(0)
        self.noise = self.rng.normal(0, 4, len(self.gx) + 5000).astype(np.float32)
        self.path = None
        self.obs = None
        self.log = []
        self.min_gap = np.inf

    def world_xy(self, x, y):
        """앞범퍼 기준 좌표 -> 세계 좌표."""
        y = np.asarray(y) + self.L
        c, s = math.cos(self.th), math.sin(self.th)
        return self.x + x * c + y * s, self.y - x * s + y * c

    def camera(self):
        wx, wy = self.world_xy(self.gx, self.gy)
        px = self.w.paint(wx, wy).astype(np.float32)
        ox, oy = self.world_xy(0.0, 0.0)
        for box in self.w.boxes:
            px[ray_box(ox, oy, wx - ox, wy - oy, box) < 1.0] = 140      # 상자와 그 뒤는 가려짐
        k = self.rng.integers(5000)
        px += self.noise[k:k + len(px)]
        img = np.zeros((480, 640), np.uint8)
        img[self.pix] = np.clip(px, 0, 255)
        return np.repeat(img[:, :, None], 3, 2)

    def lidar(self):
        ang = np.linspace(-math.pi, math.pi, 720)
        ox, oy = self.world_xy(0.0, 0.0)
        h = self.th - ang       # +각도 = 왼쪽
        r = np.full(720, np.inf)
        for box in self.w.boxes:
            r = np.minimum(r, ray_box(ox, oy, np.sin(h), np.cos(h), box))
        r = r + self.rng.normal(0, 0.005, 720)
        r[r > 12] = np.inf
        return process_scan(r, -math.pi, ang[1] - ang[0], 0.05, 12.0, self.op, self.path)

    def body(self):
        a = np.linspace(-CAR_HALF_W, CAR_HALF_W, 7)
        b = np.linspace(-self.L - REAR_OVERHANG, 0, 15)
        gx, gy = np.meshgrid(a, b)
        return self.world_xy(gx.ravel(), gy.ravel())

    def step(self, i):
        est = self.det.detect_from_lines(self.camera())
        if i % 3 == 0:
            self.obs = self.lidar()
        lane = LaneTarget(ok=est.ok, confidence=est.confidence, center_poly=est.center_poly,
                          y_lo=est.y_lo, y_hi=est.y_hi)
        o = self.obs
        stop = o.emergency
        steer = pwm = 0
        if not stop:
            target = self.av.update(lane, Obstacles(o.path, o.left_blocked, o.right_blocked),
                                    est.left_type, est.right_type)
            if target is not None and target.ok:
                self.path = list(target.center_poly)
            if self.av.state != BLOCKED:
                avoiding = self.av.state == AVOID
                steer, pwm, _ = self.ctrl.update(target, 0.05, self.av.p.lookahead if avoiding else None)
                if avoiding:
                    pwm = min(pwm, self.ctrl.p.min_pwm)
        dist = pwm / 90 * 0.75 * 0.05
        self.th += dist * math.tan(steer / 100 * self.ctrl.max_steer_rad) / self.ctrl.p.wheelbase
        self.x += dist * math.sin(self.th)
        self.y += dist * math.cos(self.th)

        bx, by = self.body()
        for x0, x1, y0, y1 in self.w.boxes:
            gap = np.hypot(np.maximum(np.maximum(x0 - bx, bx - x1), 0),
                           np.maximum(np.maximum(y0 - by, by - y1), 0)).min()
            self.min_gap = min(self.min_gap, gap)
        _, d = self.w.to_track(bx, by)
        crossed = [ld for ld, k in self.w.lines if k == SOLID and d.min() < ld < d.max()]
        self.log.append((self.av.state, self.av.dir, est.left_type, est.right_type, o.emergency, bool(crossed)))

    def run(self, seconds):
        for i in range(int(seconds * 20)):
            self.step(i)
        return self

    @property
    def dirs(self):
        out = []
        for st, d, *_ in self.log:
            if st == AVOID and (not out or out[-1] != d or prev != AVOID):
                out.append(d)
            prev = st
        return out

    def assert_safe(self):
        assert not any(row[5] for row in self.log), '실선을 넘음'
        assert not any(row[4] for row in self.log), '긴급정지 발생'
        assert self.min_gap > 0.03, f'장애물과 간격 {self.min_gap:.2f} m'


def build_obstacle_params(prm):
    names = ObstacleParams.__dataclass_fields__
    return ObstacleParams(**{k: prm[k] for k in names if k in prm})


def box(cx, y, w=0.4, length=0.4):
    return (cx - w / 2, cx + w / 2, y, y + length)


RIGHT_LANE = [(-1.35, SOLID), (-0.45, DASHED), (0.45, SOLID)]     # 내가 오른쪽 차로
LEFT_LANE = [(-0.45, SOLID), (0.45, DASHED), (1.35, SOLID)]       # 내가 왼쪽 차로
MIDDLE = [(-1.35, SOLID), (-0.45, DASHED), (0.45, DASHED), (1.35, SOLID)]
ONE_LANE = [(-0.45, SOLID), (0.45, SOLID)]
DASHES = [(0.3, 0.3), (0.5, 0.5), (0.8, 0.5), (1.0, 1.0)]


@pytest.mark.parametrize('dash', DASHES)
def test_right_when_right_is_dashed(dash):
    s = Sim(World(LEFT_LANE, [box(0, 6)], dash)).run(16)
    assert s.dirs == [1]
    s.assert_safe()
    assert abs(s.x - 0.9) < 0.12 and s.y > 7


@pytest.mark.parametrize('dash', DASHES)
def test_left_when_right_is_solid(dash):
    s = Sim(World(RIGHT_LANE, [box(0, 6)], dash)).run(16)
    assert s.dirs == [-1]
    s.assert_safe()
    assert abs(s.x + 0.9) < 0.12 and s.y > 7


def test_prefers_right_when_both_dashed():
    s = Sim(World(MIDDLE, [box(0, 6)])).run(16)
    assert s.dirs == [1]
    s.assert_safe()


def test_left_when_right_lane_occupied():
    s = Sim(World(MIDDLE, [box(0, 6), box(0.9, 6)])).run(16)
    assert s.dirs == [-1]
    s.assert_safe()


@pytest.mark.parametrize('lines,boxes', [
    (ONE_LANE, [box(0, 6)]),
    (LEFT_LANE, [box(0, 6), box(0.9, 6)]),
    (RIGHT_LANE, [box(0, 6), box(-0.9, 6)]),
])
def test_stops_when_nowhere_to_go(lines, boxes):
    s = Sim(World(lines, boxes)).run(12)
    assert s.dirs == [] and s.log[-1][0] == BLOCKED
    s.assert_safe()
    assert s.min_gap > 1.0


def test_two_obstacles_in_a_row():
    s = Sim(World(RIGHT_LANE, [box(0, 6), box(-0.9, 12)])).run(28)
    assert s.dirs == [-1, 1]
    s.assert_safe()
    assert abs(s.x) < 0.12 and s.y > 13


@pytest.mark.parametrize('cx,w', [(0.30, 0.4), (-0.30, 0.4), (0.0, 0.7)])
def test_obstacle_hiding_a_line_never_makes_solid_dashed(cx, w):
    s = Sim(World(ONE_LANE, [box(cx, 6, w)])).run(12)
    assert all(row[2] != LINE_DASHED and row[3] != LINE_DASHED for row in s.log)
    assert s.dirs == []


def test_wall_outside_curve_is_not_an_obstacle():
    r = 4.0
    walls = []
    for a in np.arange(0.0, 1.5, 0.05):
        x, y = (r + 1.0) * math.cos(a) - r, (r + 1.0) * math.sin(a)
        walls.append((x - 0.05, x + 0.05, y - 0.05, y + 0.05))
    s = Sim(World(ONE_LANE, walls, radius=r)).run(7)
    assert all(row[0] == 'FOLLOW' for row in s.log[5:])
    assert not any(row[5] for row in s.log)


def test_line_types_on_clear_road():
    s = Sim(World(RIGHT_LANE)).run(5)
    left = [row[2] for row in s.log[20:]]
    right = [row[3] for row in s.log[20:]]
    assert set(right) == {LINE_SOLID}
    assert LINE_SOLID not in left and left.count(LINE_DASHED) > 0.9 * len(left)
