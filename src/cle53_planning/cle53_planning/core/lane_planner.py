"""주행 계획: 어느 차로로 달릴지 고르고, 차로 중심선을 옆으로 밀어 준다.

입력  차로 중심선(x = a*y^2 + b*y + c), 라이다 물체, 측면 초음파
출력  밀어 준 중심선(v0.1 lane_follower 가 그대로 따라감), 속도 배율(0~1)

차로 번호는 규정집과 같다: 1 = 안쪽(왼쪽), 2 = 바깥쪽(오른쪽). 반시계 주행.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class PlannerParams:
    lane_spacing: float = 0.90     # 두 차로 중심 사이(m) = 85cm + 선 5cm
    start_lane: int = 2            # 모든 주행 경기는 2차선 출발
    avoid: bool = True             # 토너먼트에서는 False (점선 침범 = 10초 벌점)
    half_width: float = 0.38       # 차 절반 폭 + 여유(m)
    trigger_dist: float = 3.3      # 이 거리 안에 막혀 있으면 차로 변경 판단(m)
    clear_margin: float = 0.6      # 옆 차로가 이만큼은 더 멀리 비어 있어야 옮김(m)
    max_side_step: float = 0.4     # 차로를 옮길 때 지금 차 위치에서 최대 이만큼 옆을 목표로 줌(m). 크면 급하게 꺾음
    slow_scale: float = 0.85       # 회피 중 속도 배율
    side_clear: float = 0.45       # 옮겨 갈 쪽 측면 초음파가 이보다 가까우면 대기(m)
    jump_tol: float = 0.35         # 인식한 중심이 차로 하나만큼 튀었는지 볼 때의 허용 오차


def lane_path(poly, y_fit=2.2, length=4.0, step=0.05):
    """중심선을 5cm 간격 점들로. 인식 범위(y_fit) 너머는 같은 곡률의 원으로 잇는다.

    반환 (점 Nx2, 진행 방향 단위벡터 Nx2, 거리 N)
    """
    a, b, c = poly
    ys = np.arange(0.0, y_fit, step)
    pts = [(a * y * y + b * y + c, y) for y in ys]
    slope = 2 * a * y_fit + b
    kappa = 2 * a / (1 + (a * y_fit + b) ** 2) ** 1.5       # 인식 구간 가운데의 곡률(+ = 오른쪽)
    x, y, ang = a * y_fit ** 2 + b * y_fit + c, y_fit, np.arctan(slope)
    total = float(np.sum(np.hypot(*np.diff(np.array(pts), axis=0).T)))
    while total < length:
        pts.append((x, y))
        x, y, ang, total = x + step * np.sin(ang), y + step * np.cos(ang), ang + kappa * step, total + step
    pts = np.array(pts)
    d = np.gradient(pts, axis=0)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))))
    return pts, d, s


class LanePlanner:
    def __init__(self, params=None):
        self.p = params or PlannerParams()
        self.reset()

    def reset(self):
        self.ref_lane = self.p.start_lane     # 인식기가 지금 보고 있는 차로
        self.target = self.p.start_lane
        self.shift = 0.0                      # 지금 중심선을 옆으로 민 양(m)
        self.moving = False                   # 차로를 옮기는 중인지
        self.prev_c = None
        self.blocked = {1: None, 2: None}

    def _track_ref(self, center):
        """차로 변경 중 인식기가 옆 차로로 갈아타면 중심이 90cm 튄다. 그때 차로 번호를 고친다."""
        c = center(0.6)
        if self.prev_c is not None:
            jump = c - self.prev_c
            s, tol = self.p.lane_spacing, self.p.jump_tol
            if abs(jump - s) < tol and self.ref_lane == 1:
                self.ref_lane = 2
            elif abs(jump + s) < tol and self.ref_lane == 2:
                self.ref_lane = 1
        self.prev_c = c

    def _lane_shift(self, lane):
        return (lane - self.ref_lane) * self.p.lane_spacing

    def _nearest(self, poly, obstacles):
        """차로별로 가장 가까운 물체까지 거리. 도로 밖 물체(심판, 벽)는 어느 차로에도 안 걸린다."""
        out = {1: None, 2: None}
        if not obstacles:
            return out
        pts, d, s = lane_path(poly)
        for o in obstacles:
            xs, ys = getattr(o, 'xs', ()), getattr(o, 'ys', ())
            if len(xs) == 0:                                  # 점이 없으면 네모의 앞면
                xs, ys = (o.x_min, (o.x_min + o.x_max) / 2, o.x_max), (o.y_min,) * 3
            q = np.stack([np.asarray(xs, float), np.asarray(ys, float)], axis=1)
            i = np.argmin(np.linalg.norm(q[:, None] - pts[None], axis=2), axis=1)
            rel = q - pts[i]
            along = np.sum(rel * d[i], axis=1)
            side = rel[:, 0] * d[i, 1] - rel[:, 1] * d[i, 0]     # 중심선에서 수직 거리(+ = 오른쪽)
            on_path = np.abs(along) < 0.1                        # 경로 끝보다 먼 점은 판단하지 않음
            for lane in (1, 2):
                hit = on_path & (np.abs(side - self._lane_shift(lane)) < self.p.half_width)
                if hit.any():
                    y = float(s[i[hit]].min())
                    if out[lane] is None or y < out[lane]:
                        out[lane] = y
        return out

    def update(self, poly, obstacles, side_left=None, side_right=None):
        """poly: (a, b, c) 또는 None(차선 놓침). 반환 (옆으로 밀 양 m, 속도 배율)."""
        p = self.p
        if poly is not None:
            a, b, c = poly

            def center(y):
                return a * y * y + b * y + c
            self._track_ref(center)
            if p.avoid:
                self.blocked = self._nearest(poly, obstacles)
                self._choose(side_left, side_right)
            # 시간이 아니라 차의 실제 위치를 기준으로 조금씩 옮긴다. 차가 느려져도 목표가 앞서가지 않는다.
            here = -c / (1 + b * b) ** 0.5                    # 인식한 차로 중심에서 차가 벗어난 거리(+ = 오른쪽)
            want = self._lane_shift(self.target)
            self.shift = max(here - p.max_side_step, min(here + p.max_side_step, want))
            self.moving = abs(want - here) > 0.2
        near = self.blocked[self.target]
        busy = self.moving or (near is not None and near < p.trigger_dist)
        return self.shift, p.slow_scale if busy else 1.0

    def _choose(self, side_left, side_right):
        p = self.p
        here = self.blocked[self.target]
        if here is None or here > p.trigger_dist:
            return
        other = 3 - self.target
        there = self.blocked[other]
        if there is not None and there < here + p.clear_margin:
            return
        side = side_left if other == 1 else side_right
        if side is not None and side < p.side_clear:      # 옆을 지나는 장애물이 아직 있음
            return
        self.target = other
