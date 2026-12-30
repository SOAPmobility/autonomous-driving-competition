"""장애물 회피 판단: 어느 옆 차로로 갈지 정하고, 그 차로 중심을 목표로 준다.

규칙
1) 내 차로 앞 avoid_dist 안에 장애물이 있으면 오른쪽을 먼저 본다.
2) 그쪽 선이 '점선'이고 옆 차로가 비어 있을 때만 넘어간다. 오른쪽이 안 되면 왼쪽을 본다.
3) 실선이거나 종류를 모르면 넘지 않는다. 양쪽 다 안 되면 정지하고 기다린다.
4) 넘어간 뒤에는 그 차로를 계속 달린다. 방향은 차로 변경이 끝날 때까지 바꾸지 않는다.
"""
from dataclasses import dataclass, replace
import numpy as np

LINE_UNKNOWN, LINE_SOLID, LINE_DASHED = 0, 1, 2
FOLLOW, AVOID, BLOCKED = 'FOLLOW', 'AVOID', 'BLOCKED'
LEFT, RIGHT = -1, 1


@dataclass
class AvoidParams:
    avoid_dist: float = 2.0       # 내 차로 앞 장애물이 이 안에 들어오면 차로 변경(m)
    lane_width: float = 0.90      # 차로 간격(m)
    lookahead: float = 0.7        # 차로 변경 중 목표점 거리(m, 짧을수록 급하게 꺾음)
    done_offset: float = 0.12     # 새 차로 중심과 이만큼 가까워지면 완료(m)
    done_ticks: int = 5


@dataclass
class Obstacles:
    path: float                   # 내 차로 앞 장애물까지 거리(m)
    left_blocked: bool
    right_blocked: bool


class Avoider:
    def __init__(self, params=None):
        self.p = params or AvoidParams()
        self.reset()

    def reset(self):
        self.state = FOLLOW
        self.dir = 0
        self.ref = None           # 목표 차로 중심의 현재 위치(m, 차 기준)
        self.ticks = 0
        self.types = (LINE_UNKNOWN, LINE_UNKNOWN)

    def choose(self, obs, types):
        left_type, right_type = types
        if right_type == LINE_DASHED and not obs.right_blocked:
            return RIGHT
        if left_type == LINE_DASHED and not obs.left_blocked:
            return LEFT
        return 0

    def update(self, lane, obs, left_type=LINE_UNKNOWN, right_type=LINE_UNKNOWN):
        """lane: LaneTarget 또는 None, obs: Obstacles 또는 None(라이다 미사용).

        반환: 목표 차로 LaneTarget (차선을 놓쳤으면 lane 그대로). 상태는 self.state / self.dir
        """
        p = self.p
        if lane is None or not lane.ok:
            # 차선이 안 보이면 새로 넘어가지 않는다. 이미 넘는 중이면 상태를 유지
            self.types = (LINE_UNKNOWN, LINE_UNKNOWN)
            if self.state != AVOID:
                self.ref = None
                self.state = BLOCKED if obs is not None and obs.path <= p.avoid_dist else FOLLOW
            return lane

        # 인식 노드가 추적하는 차로가 도중에 바뀌어도 같은 차로를 계속 목표로 삼는다
        y0 = lane.y_lo + 0.05
        c = lane.center_x(y0)
        k = 0 if self.ref is None else int(round((self.ref - c) / p.lane_width))
        # 선 종류는 인식 노드가 추적하는 차로 기준이므로 내 목표 차로 기준으로 옮긴다
        self.types = {
            0: (left_type, right_type),
            1: (right_type, LINE_UNKNOWN),
            -1: (LINE_UNKNOWN, left_type),
        }.get(k, (LINE_UNKNOWN, LINE_UNKNOWN))
        self.ref = c + k * p.lane_width

        if self.state == AVOID:
            self.ticks = self.ticks + 1 if abs(self.ref) <= p.done_offset else 0
            if self.ticks >= p.done_ticks:
                self.state, self.dir = FOLLOW, 0
        elif obs is not None and obs.path <= p.avoid_dist:
            self.dir = self.choose(obs, self.types)
            self.state = AVOID if self.dir else BLOCKED
            if self.dir:
                k += self.dir
                self.ref = c + k * p.lane_width
                self.ticks = 0
        else:
            self.state, self.dir = FOLLOW, 0

        poly = np.array(lane.center_poly, float) + np.array([0.0, 0.0, k * p.lane_width])
        return replace(lane, center_poly=poly)
