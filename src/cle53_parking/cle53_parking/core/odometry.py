"""바퀴 엔코더가 없어서 'PWM -> 속도표 + 조향값'으로 위치를 추정한다.

배터리 전압과 바닥에 따라 틀어지므로, 주차처럼 몇 m 이내의 짧은 움직임에만 쓴다.
라이다 오도메트리(rf2o 등)가 준비되면 이 클래스만 바꾸면 된다.
"""
import math


class DeadReckoning:
    def __init__(self, min_turn_radius, speed_per_pwm=0.004, pwm_deadband=40):
        self.kappa_max = 1.0 / min_turn_radius
        self.k, self.db = speed_per_pwm, pwm_deadband
        self.x = self.y = self.yaw = 0.0
        self.travel = 0.0

    def speed(self, pwm):
        """실측한 직선식. pwm_deadband 이하면 바퀴가 돌지 않는다고 봄."""
        m = abs(pwm) - self.db
        return 0.0 if m <= 0 else math.copysign(m * self.k, pwm)

    def update(self, pwm, steer_right, dt):
        """steer_right: -100(왼쪽 끝) ~ +100(오른쪽 끝). 아두이노 명령과 같은 부호."""
        v = self.speed(pwm)
        kappa = -steer_right / 100.0 * self.kappa_max
        mid = self.yaw + v * kappa * dt / 2
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw += v * kappa * dt
        self.travel += v * dt
