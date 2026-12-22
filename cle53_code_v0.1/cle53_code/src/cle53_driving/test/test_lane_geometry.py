import numpy as np
import pytest
from cle53_driving.core.birdeye import BirdEye
from cle53_driving.core.lane import LaneDetector, offset_poly


def detector():
    pts = [0, 0, 100, 0, 100, 100, 0, 100]
    return LaneDetector(BirdEye(pts, [0, 0, 1, 0, 1, 1, 0, 1], y_min=0.4))


def test_offset_is_perpendicular_on_curve():
    # 반경 3.15m 바깥 선(왼쪽으로 휨) -> 중심선은 반경 2.70m
    ys = np.linspace(0.4, 2.0, 30)
    outer = np.polyfit(ys, np.sqrt(3.15 ** 2 - ys ** 2) - 2.70, 2)
    center = offset_poly(outer, -0.45, 0.4, 2.0)
    for y in (0.6, 1.2, 1.7):
        assert np.polyval(center, y) == pytest.approx(np.sqrt(2.70 ** 2 - y ** 2) - 2.70, abs=0.04)


def test_offset_on_straight_is_simple_shift():
    assert offset_poly([0, 0, 0.45], -0.45, 0.4, 2.5) == pytest.approx([0, 0, 0], abs=1e-9)


def test_crosswalk_needs_regular_long_stripes():
    d = detector()
    img = np.zeros((210, 300), np.uint8)
    for u in range(60, 240, 25):
        img[60:160, u:u + 10] = 255
    assert d._is_crosswalk(img)
    img[:] = 0
    for u, v in [(200, 30), (214, 90), (230, 60), (245, 150), (262, 120)]:      # 트랙 밖 나무 무늬
        img[v:v + 15, u:u + 8] = 255
    assert not d._is_crosswalk(img)
    img[:] = 0
    img[:, 103:107] = img[:, 193:197] = 255                                     # 차선 2개
    assert not d._is_crosswalk(img)


@pytest.mark.parametrize('radius', [2.7, 3.5, 1000.0])
def test_tracks_outer_line_through_tight_left_curve(radius):
    """점선이 안 보이고 바깥 실선만 보여도 급한 왼쪽 곡선의 중심을 1.4m 앞까지 맞춘다."""
    d = detector()
    img = np.zeros((210, 300), np.uint8)
    v, u = np.mgrid[0:210, 0:300]
    x, y = d.be.bev_to_ground(u, v)
    img[np.abs(np.hypot(x + radius, y + 1.0) - (radius + 0.45)) < 0.025] = 255
    d.white_mask = lambda bgr: (img, img)
    d.be.valid_mask = lambda shape: np.full(img.shape, 255, np.uint8)
    est = d.detect_from_lines(np.zeros((480, 640, 3), np.uint8))
    est = d.detect_from_lines(np.zeros((480, 640, 3), np.uint8))
    assert est.ok
    for yy in (0.6, 1.0, 1.4):
        assert est.center_x(yy) == pytest.approx(np.sqrt(radius ** 2 - (yy + 1.0) ** 2) - radius, abs=0.05)


def draw_road(d, shift, lines):
    """직선 도로의 선을 그린 가짜 BEV. shift = 차가 2차로 중심에서 벗어난 거리(+ = 오른쪽)."""
    img = np.zeros((210, 300), np.uint8)
    v, u = np.mgrid[0:210, 0:300]
    x, _ = d.be.bev_to_ground(u, v)
    for s in lines:
        img[np.abs(x + shift - s) < 0.025] = 255
    d.white_mask = lambda bgr: (img, img)
    return d.detect_from_lines(np.zeros((480, 640, 3), np.uint8))


def test_keeps_lane2_while_moving_to_lane1():
    """1차로로 옮겨 가며 바깥 실선, 점선이 차례로 안 보여도 2차로 중심을 계속 가리킨다."""
    d = detector()
    for shift in np.arange(0.0, -0.91, -0.03):
        lines = [-1.35] if shift < -0.6 else [-1.35, -0.45] if shift < -0.3 else [-1.35, -0.45, 0.45]
        est = draw_road(d, shift, lines)
        assert est.ok and est.center_x(0.8) == pytest.approx(-shift, abs=0.03)


def test_offroad_pattern_does_not_pull_the_curve():
    d = detector()
    draw_road(d, 0.0, [-0.45, 0.45])
    img = np.zeros((210, 300), np.uint8)
    img[:, 193:197] = 255                                                       # 바깥 실선만 보임
    for u, v in [(112, 20), (118, 34), (108, 48)]:                              # 점선 근처에 흩어진 무늬
        img[v:v + 7, u:u + 7] = 255
    d.white_mask = lambda bgr: (img, img)
    for _ in range(20):
        est = d.detect_from_lines(np.zeros((480, 640, 3), np.uint8))
    assert est.ok and est.center_x(0.8) == pytest.approx(0.0, abs=0.03) and est.center_x(2.0) == pytest.approx(0.0, abs=0.08)
