"""차로 중심선 -> 조향·속도 명령 (퓨어 퍼슈트).

명령 약속(아두이노 cle53_drive.ino 와 동일)
- steer: -100(왼쪽 끝) ~ +100(오른쪽 끝)
- left/right: -255(후진) ~ +255(전진)
"""
from dataclasses import dataclass, field
import math
import numpy as np


@dataclass
class LaneTarget:
    ok: bool = False
    confidence: float = 0.0
    center_poly: np.ndarray = field(default_factory=lambda: np.zeros(3))
    y_lo: float = 0.0
    y_hi: float = 0.0
    crosswalk: bool = False

    def center_x(self, y):
        return float(np.polyval(self.center_poly, y))


@dataclass
class ControlParams:
    wheelbase: float = 0.80            # 앞바퀴 축 ~ 뒷바퀴 축(m) - 실측
    bumper_to_rear_axle: float = 1.00  # 앞범퍼 ~ 뒷바퀴 축(m) - 실측
    min_turn_radius: float = 1.40      # 조향 끝까지 꺾고 돈 원의 반경(m) - 실측
    lookahead: float = 1.2             # 목표점 거리(앞범퍼 기준, m)
    lookahead_per_pwm: float = 0.0     # 속도가 빠를수록 멀리 보기(m / pwm)
    lane_bias: float = -0.03           # 목표점을 옆으로 미는 양(m)
    steer_gain: float = 1.0            # 조향 게인
    steer_lpf: float = 0.5             # 조향 평활(0~1)
    steer_rate: float = 25.0           # 한 주기에 바꿀 수 있는 최대 조향 변화
    base_pwm: int = 90                 # 직선 속도
    min_pwm: int = 60                  # 곡선·차선 놓침 시 최저 속도
    curve_slowdown: float = 0.8        # 곡률 감속 계수
    min_confidence: float = 0.5        # 이보다 낮으면 '차선 놓침'
    lost_stop_s: float = 4.0           # 이 시간 넘게 못 찾으면 정지


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class PurePursuit:
    def __init__(self, params=None):
        self.p = params or ControlParams()
        self.steer = 0.0
        self.lost_time = 0.0
        self.last_debug = {}

    @property
    def max_steer_rad(self):
        return math.atan(self.p.wheelbase / self.p.min_turn_radius)

    def steer_from_point(self, x, y_from_bumper):
        """목표점(앞범퍼 기준 바닥 좌표) -> 조향 명령(-100~100, 평활 전)."""
        y = y_from_bumper + self.p.bumper_to_rear_axle
        ld2 = x * x + y * y
        if ld2 < 1e-6:
            return 0.0, 0.0
        k = 2.0 * x / ld2
        delta = math.atan(self.p.wheelbase * k)
        cmd = delta / self.max_steer_rad * 100.0 * self.p.steer_gain
        return clamp(cmd, -100.0, 100.0), k

    def update(self, lane, dt, lookahead=None):
        """lane: LaneTarget 또는 None. lookahead: 주면 목표점 거리를 이 값으로 고정. 반환: (steer, left_pwm, right_pwm)."""
        p = self.p
        ok = lane is not None and lane.ok and lane.confidence >= p.min_confidence
        if ok:
            self.lost_time = 0.0
            la = lookahead or p.lookahead + p.lookahead_per_pwm * p.base_pwm
            la = clamp(la, lane.y_lo, max(lane.y_lo, lane.y_hi))
            x = lane.center_x(la) + p.lane_bias
            raw, k = self.steer_from_point(x, la)
            pwm = p.base_pwm * clamp(1.0 - p.curve_slowdown * abs(k), 0.0, 1.0)
            pwm = clamp(pwm, p.min_pwm, p.base_pwm)
            self.last_debug = {'x': x, 'la': la, 'k': k, 'raw': raw}
        else:
            self.lost_time += dt
            raw = self.steer
            pwm = p.min_pwm if self.lost_time <= p.lost_stop_s else 0
            self.last_debug = {'lost': self.lost_time}

        target = p.steer_lpf * raw + (1 - p.steer_lpf) * self.steer
        self.steer += clamp(target - self.steer, -p.steer_rate, p.steer_rate)
        s = int(round(clamp(self.steer, -100, 100)))
        v = int(round(pwm))
        return s, v, v

    def reset(self):
        self.steer = 0.0
        self.lost_time = 0.0
