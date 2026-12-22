"""신호등 색 판정: HSV 로 켜진 불을 찾고, 여러 프레임이 같을 때만 인정.

YOLO 로 신호등 상자를 찾게 되면 그 상자를 잘라 classify() 에 넣으면 된다.
"""
import cv2
import numpy as np

UNKNOWN, RED, YELLOW, GREEN = 0, 1, 2, 3
RANGES = {
    RED: [((0, 120, 150), (10, 255, 255)), ((170, 120, 150), (180, 255, 255))],
    YELLOW: [((18, 120, 150), (34, 255, 255))],
    GREEN: [((45, 80, 130), (95, 255, 255))],
}


def classify(bgr, min_area=60, min_circularity=0.6):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    best, best_area = UNKNOWN, 0.0
    for color, ranges in RANGES.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        found, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in found:
            area, length = cv2.contourArea(c), cv2.arcLength(c, True)
            if area < min_area or length == 0:
                continue
            if 4 * np.pi * area / length ** 2 >= min_circularity and area > best_area:
                best, best_area = color, area
    return best


class StableState:
    """같은 색이 need 번 이어질 때만 상태를 바꾼다."""

    def __init__(self, need=4):
        self.need, self.state, self.cand, self.n = need, UNKNOWN, UNKNOWN, 0

    def update(self, color):
        self.n = self.n + 1 if color == self.cand else 1
        self.cand = color
        if self.n >= self.need:
            self.state = color
        return self.state
