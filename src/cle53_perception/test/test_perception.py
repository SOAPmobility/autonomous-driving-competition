import math
import cv2
import numpy as np
import pytest
from cle53_perception.core.obstacles import LidarParams, cluster, scan_to_points
from cle53_perception.core.stop_line import find_stop_line
from cle53_perception.core.traffic_light import GREEN, RED, UNKNOWN, StableState, classify


def scan_with_box(x0, x1, y, zero_to_360):
    angs = np.radians(np.arange(0, 360) if zero_to_360 else np.arange(-180, 180))
    r = np.full(len(angs), np.inf)
    for i, a in enumerate(angs):
        a = math.atan2(math.sin(a), math.cos(a))
        if abs(a) < 1.4:
            x = -y * math.tan(a)
            if x0 <= x <= x1:
                r[i] = y / math.cos(a)
    return r, angs[0], angs[1] - angs[0]


@pytest.mark.parametrize('zero_to_360', [True, False])
def test_box_in_front_is_one_cluster(zero_to_360):
    p = LidarParams()
    c = cluster(scan_to_points(*scan_with_box(-0.3, 0.3, 1.5, zero_to_360), p), p)
    assert len(c) == 1
    assert c[0].y_min == pytest.approx(1.5, abs=0.02)
    assert c[0].x_min == pytest.approx(-0.3, abs=0.05)


def test_right_side_is_positive_x():
    p = LidarParams()
    c = cluster(scan_to_points(*scan_with_box(0.6, 1.2, 1.5, True), p), p)
    assert c[0].x_min > 0.5


def test_empty_scan():
    p = LidarParams()
    assert cluster(scan_to_points([math.inf] * 360, 0.0, math.radians(1), p), p) == []


def lamp(color):
    img = np.full((240, 320, 3), 30, np.uint8)
    cv2.circle(img, (160, 100), 15, color, -1)
    return img


def test_traffic_light_colors():
    assert classify(lamp((0, 0, 255))) == RED
    assert classify(lamp((60, 255, 60))) == GREEN
    assert classify(np.full((240, 320, 3), 30, np.uint8)) == UNKNOWN


def test_stable_state_ignores_flicker():
    s = StableState(3)
    for c in (GREEN, GREEN, GREEN, RED, GREEN):
        s.update(c)
    assert s.state == GREEN


def bev():
    return np.full((210, 300), 60, np.uint8), np.full((210, 300), 255, np.uint8)


def test_stop_line_distance():
    img, valid = bev()
    img[100:110, 60:240] = 230          # y = 2.5 - 1.10 = 1.40m
    assert find_stop_line(img, valid, -1.5, 2.5, 0.01) == pytest.approx(1.40, abs=0.02)


def test_crosswalk_stripes_are_not_stop_line():
    img, valid = bev()
    for u in range(60, 240, 20):
        img[60:160, u:u + 10] = 230
    assert find_stop_line(img, valid, -1.5, 2.5, 0.01) is None
