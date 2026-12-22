"""주행 계획: 어느 차로로 달릴지 고르고, 차로 중심선을 옆으로 밀어 준다.

입력  차로 중심선(x = a*y^2 + b*y + c), 라이다 물체, 측면 초음파
출력  밀어 준 중심선(v0.1 lane_follower 가 그대로 따라감), 속도 배율(0~1)

차로 번호는 규정집과 같다: 1 = 안쪽(왼쪽), 2 = 바깥쪽(오른쪽). 반시계 주행.
"""
from dataclasses import dataclass


@dataclass
class PlannerParams:
    lane_spacing: float = 0.90     # 두 차로 중심 사이(m) = 85cm + 선 5cm
    start_lane: int = 2            # 모든 주행 경기는 2차선 출발
    avoid: bool = True             # 토너먼트에서는 False (점선 침범 = 10초 벌점)
    half_width: float = 0.38       # 차 절반 폭 + 여유(m)
    trigger_dist: float = 2.2      # 이 거리 안에 막혀 있으면 차로 변경 판단(m)
    clear_margin: float = 0.6      # 옆 차로가 이만큼은 더 멀리 비어 있어야 옮김(m)
    offset_rate: float = 0.7       # 옆으로 옮겨 가는 속도(m/s)
    slow_scale: float = 0.7        # 회피 중 속도 배율
    side_clear: float = 0.45       # 옮겨 갈 쪽 측면 초음파가 이보다 가까우면 대기(m)
    jump_tol: float = 0.35         # 인식한 중심이 차로 하나만큼 튀었는지 볼 때의 허용 오차


class LanePlanner:
    def __init__(self, params=None):
        self.p = params or PlannerParams()
        self.reset()

    def reset(self):
        self.ref_lane = self.p.start_lane     # 인식기가 지금 보고 있는 차로
        self.target = self.p.start_lane
        self.pos = float(self.p.start_lane)   # 부드럽게 움직이는 목표(1.0 ~ 2.0)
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

    def _nearest(self, center, obstacles):
        """차로별로 가장 가까운 물체까지 거리. 도로 밖 물체(심판, 벽)는 어느 차로에도 안 걸린다."""
        out = {1: None, 2: None}
        for o in obstacles:
            y = max(0.0, o.y_min)
            for lane in (1, 2):
                mid = center(y) + self._lane_shift(lane)
                if o.x_max > mid - self.p.half_width and o.x_min < mid + self.p.half_width:
                    if out[lane] is None or y < out[lane]:
                        out[lane] = y
        return out

    def update(self, poly, obstacles, dt, side_left=None, side_right=None):
        """poly: (a, b, c) 또는 None(차선 놓침). 반환 (옆으로 밀 양 m, 속도 배율)."""
        p = self.p
        if poly is not None:
            a, b, c = poly

            def center(y):
                return a * y * y + b * y + c
            self._track_ref(center)
            if p.avoid:
                self.blocked = self._nearest(center, obstacles)
                self._choose(side_left, side_right)
        step = p.offset_rate * dt / p.lane_spacing
        self.pos += max(-step, min(step, self.target - self.pos))
        near = self.blocked[self.target]
        busy = abs(self.pos - self.target) > 0.05 or (near is not None and near < p.trigger_dist)
        return self._lane_shift(self.pos), p.slow_scale if busy else 1.0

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
