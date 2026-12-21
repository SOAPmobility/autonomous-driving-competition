"""차로 중심선 -> 조향·속도 명령 (퓨어 퍼슈트).

퓨어 퍼슈트 한 줄 요약: "앞쪽 Ld 거리의 목표점을 지나는 원을 그리고, 그 원을 따라가도록 바퀴를 꺾는다."
- 목표점이 오른쪽으로 x(m), 뒷바퀴 축에서 앞으로 y(m)에 있으면
  곡률 k = 2x / (x^2 + y^2),  조향각 = atan(축간거리 * k)

명령 약속(아두이노와 동일)
- steer: -100(왼쪽 끝) ~ +100(오른쪽 끝)
- left/right: -255(후진) ~ +255(전진)
"""
from dataclasses import dataclass
import math


@dataclass
class ControlParams:
    wheelbase: float = 0.80            # 앞바퀴 축 ~ 뒷바퀴 축(m) - 실측
    bumper_to_rear_axle: float = 1.00  # 앞범퍼 ~ 뒷바퀴 축(m) - 실측
    min_turn_radius: float = 1.40      # 조향 끝까지 꺾고 돈 원의 반경(m, 뒷바퀴 축 중심 기준) - 실측
    lookahead: float = 1.2             # 목표점 거리(앞범퍼 기준, m)
    lookahead_per_pwm: float = 0.0     # 속도가 빠를수록 멀리 보기(m / pwm)
    lane_bias: float = -0.03           # 목표점을 옆으로 미는 양(m). 2차선 반시계: 점선(왼쪽) 쪽으로 = 음수
    steer_gain: float = 1.0            # 계산한 조향에 곱하는 값(1.0부터 시작)
    steer_lpf: float = 0.5             # 조향 평활(0~1, 클수록 새 값을 많이 반영)
    steer_rate: float = 25.0           # 한 주기에 바꿀 수 있는 최대 조향(명령 단위)
    base_pwm: int = 90                 # 직선 속도
    min_pwm: int = 60                  # 곡선·차선 놓침 때 최저 속도
    curve_slowdown: float = 0.8        # 곡률(1/m) 1당 속도를 몇 %(0~1) 줄일지
    min_confidence: float = 0.5        # 이보다 낮으면 '차선 놓침'
    lost_stop_s: float = 4.0           # 이 시간 넘게 못 찾으면 정지(연습용 안전장치, 5초 정지 = 실패에 유의)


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

    def update(self, lane, dt):
        """lane: LaneEstimate 또는 None. 반환: (steer, left_pwm, right_pwm)."""
        p = self.p
        ok = lane is not None and lane.ok and lane.confidence >= p.min_confidence
        if ok:
            self.lost_time = 0.0
            la = p.lookahead + p.lookahead_per_pwm * p.base_pwm
            la = clamp(la, lane.y_lo, max(lane.y_lo, lane.y_hi))
            x = lane.center_x(la) + p.lane_bias
            raw, k = self.steer_from_point(x, la)
            pwm = p.base_pwm * clamp(1.0 - p.curve_slowdown * abs(k), 0.0, 1.0)
            pwm = clamp(pwm, p.min_pwm, p.base_pwm)
            self.last_debug = {'x': x, 'la': la, 'k': k, 'raw': raw}
        else:
            self.lost_time += dt
            # 직전 조향 유지. 곡선에서 놓쳤을 때 핸들을 풀면 바깥 실선(이탈=실패) 쪽으로 나가므로 풀지 않음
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
