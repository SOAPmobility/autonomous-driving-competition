"""주차 중 위치 추정.

기본은 라이다 오도메트리(rf2o)가 준 위치(correct)를 쓰고, 라이다가 끊긴 동안만
'PWM -> 속도표 + 조향값' 추정(update)으로 이어 간다. 속도표는 배터리와 바닥에 따라 틀어진다.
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

    def correct(self, x, y, yaw):
        """라이다가 잰 위치로 바꾼다. 좌표는 출발 위치 기준(X 앞, Y 왼쪽, yaw 반시계)."""
        self.travel += (x - self.x) * math.cos(self.yaw) + (y - self.y) * math.sin(self.yaw)
        self.x, self.y, self.yaw = x, y, yaw


def relative_pose(origin, pose):
    """origin 에서 본 pose. 둘 다 (x, y, yaw)."""
    dx, dy, c, s = pose[0] - origin[0], pose[1] - origin[1], math.cos(origin[2]), math.sin(origin[2])
    a = pose[2] - origin[2]
    return c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(a), math.cos(a))
