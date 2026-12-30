"""평행주차 상태기계 (ROS 없이 동작).

SEARCH -> ALIGN -> REVERSE_IN -> REVERSE_OUT -> (SHUTTLE_FWD <-> SHUTTLE_REV) -> CENTER
       -> HOLD(5초 이상 정차) -> EXIT_BACK -> EXIT_TURN -> EXIT_COUNTER -> LEAVE -> DONE

규칙 반영
- 좌우 바퀴 PWM 은 항상 같다 (4.5.3 차동 회전 주차 금지)
- 방향이나 조향이 크게 바뀔 때는 멈춘 채로 바퀴부터 돌린다
- 정차는 hold_s 만큼(기본 7초) 유지한다 (4.5.4 5초 이상)
"""
from dataclasses import dataclass
import math

from .gap import GapDetector, GapParams
from .geometry import CarGeometry, s_curve
from .odometry import DeadReckoning

RDL, RDR, LEFT, RIGHT, RL, RR = range(6)   # 초음파 순서 S1~S6


@dataclass
class ParkingParams:
    search_pwm: int = 80
    move_pwm: int = 75
    speed_per_pwm: float = 0.004     # ★ 실측: (m/s) / (pwm - deadband)
    pwm_deadband: int = 40           # ★ 실측: 바퀴가 돌기 시작하는 PWM
    steer_settle_s: float = 0.8      # ★ 조향이 끝에서 끝까지 가는 시간
    neighbor_width: float = 0.55     # 기준 차량 폭
    stop_range: float = 0.12         # 앞뒤 초음파가 이보다 가까우면 멈춤(m)
    rear_clearance: float = 0.12     # 후진이 끝났을 때 뒤차와의 목표 간격(m)
    max_shuttles: int = 4
    yaw_tol: float = 0.05            # 약 3도
    hold_s: float = 7.0
    exit_yaw: float = 0.75           # 나올 때 꺾는 각도(rad)
    leave_dist: float = 4.5          # ★ 빠져나온 뒤 OUT 선까지 직진 거리
    search_max_dist: float = 7.0     # 이만큼 가도 빈칸이 없으면 실패 처리


class ParkingFSM:
    def __init__(self, car=None, params=None, gap_params=None):
        self.car = car or CarGeometry()
        self.p = params or ParkingParams()
        self.gap_params = gap_params
        self.reset()

    def reset(self):
        self.odom = DeadReckoning(self.car.min_turn_radius, self.p.speed_per_pwm, self.p.pwm_deadband)
        self.gap = GapDetector(self.gap_params)
        self.state = 'SEARCH'
        self.t_state = 0.0
        self.x0 = 0.0
        self.settle = 0.0
        self.last_steer = 0
        self.shuttles = 0
        self.plan = None
        self.reason = ''

    # 도우미 ---------------------------------------------------------------
    def _go(self, state):
        self.state, self.t_state, self.x0 = state, 0.0, self.odom.travel

    def _moved(self):
        return abs(self.odom.travel - self.x0)

    @staticmethod
    def _near(us, idx, limit):
        return any(us[i] is not None and us[i] < limit for i in idx)

    def _make_plan(self):
        g0, g1 = self.gap.gap
        lateral = self.gap.side_distance + self.car.width / 2 + self.p.neighbor_width / 2
        theta, back = s_curve(lateral, self.car.min_turn_radius)
        slack = max(0.0, (g1 - g0) - self.car.length)
        # 뒤차 쪽으로 붙여 넣는다: 들어갈 때 앞쪽 모서리가 앞차를 피할 공간이 생김. 가운데 맞춤은 CENTER 에서.
        rear_final = g0 + min(self.p.rear_clearance, slack / 2) + self.car.rear_overhang
        self.plan = {'theta': theta, 'start_x': rear_final + back, 'lateral': lateral,
                     'center_x': g0 + slack / 2 + self.car.rear_overhang}

    # 한 주기 --------------------------------------------------------------
    def step(self, us, dt, pose=None, front_m=None):
        """us: 초음파 6개(m, 반사 없음 = None). pose: 라이다 위치 (x, y, yaw), 없으면 속도표로 추정.

        반환 (steer -100~100, pwm).
        """
        self.t_state += dt
        if pose is not None:
            self.odom.correct(*pose)
        steer, pwm = self._decide(us, front_m)
        if abs(steer - self.last_steer) > 20:
            self.settle = self.p.steer_settle_s * abs(steer - self.last_steer) / 200.0
        self.last_steer = steer
        if self.settle > 0:           # 바퀴를 돌리는 동안은 정지
            self.settle -= dt
            pwm = 0
        self.odom.update(pwm, steer, dt)
        return int(round(steer)), int(pwm)

    def _decide(self, us, front_m):
        p, o = self.p, self.odom
        rear_hit = self._near(us, (RDL, RDR, RL, RR), p.stop_range)
        front_hit = front_m is None or not math.isfinite(front_m) or front_m < p.stop_range
        st = self.state

        if st == 'SEARCH':
            if self.gap.update(o.x + self.car.side_sensor_x, us[LEFT]):
                self._make_plan()
                self._go('ALIGN')
                return 0, 0
            if o.x > p.search_max_dist:
                self.reason = 'no_gap'
                self._go('FAILED')
                return 0, 0
            hold = max(-30.0, min(30.0, 150.0 * o.yaw + 60.0 * o.y))   # 출발 방향을 유지하며 직진
            return hold, p.search_pwm

        if st == 'ALIGN':
            err = self.plan['start_x'] - o.x
            if abs(err) < 0.02:
                self._go('REVERSE_IN')
                return -100, 0
            return 0, p.move_pwm if err > 0 else -p.move_pwm

        if st == 'REVERSE_IN':        # 왼쪽 끝까지 꺾고 후진: 꽁무니가 칸으로 들어감
            if o.yaw <= -self.plan['theta']:
                self._go('REVERSE_OUT')
                return 100, 0
            if rear_hit:
                self._go('SHUTTLE_FWD')
                return -100, 0
            return -100, -p.move_pwm

        if st == 'REVERSE_OUT':       # 오른쪽 끝까지 꺾고 후진: 차를 나란히 폄
            if o.yaw >= -p.yaw_tol:
                self._go('CENTER')
                return 0, 0
            if rear_hit:
                self._go('SHUTTLE_FWD')
                return -100, 0
            return 100, -p.move_pwm

        if st in ('SHUTTLE_FWD', 'SHUTTLE_REV'):   # 좁아서 한 번에 안 될 때 앞뒤로 나눠 폄
            if o.yaw >= -p.yaw_tol:
                self._go('CENTER')
                return 0, 0
            fwd = st == 'SHUTTLE_FWD'
            if (front_hit if fwd else rear_hit) or self._moved() > 0.5:
                self.shuttles += 1
                if self.shuttles > p.max_shuttles:
                    self._go('CENTER')
                    return 0, 0
                self._go('SHUTTLE_REV' if fwd else 'SHUTTLE_FWD')
                return 100 if fwd else -100, 0
            return (-100, p.move_pwm) if fwd else (100, -p.move_pwm)

        if st == 'CENTER':
            err = self.plan['center_x'] - o.x
            blocked = front_hit if err > 0 else rear_hit
            if abs(err) < 0.03 or blocked or self._moved() > 0.4:
                self._go('HOLD')
                return 0, 0
            return 0, p.move_pwm if err > 0 else -p.move_pwm

        if st == 'HOLD':
            if self.t_state >= p.hold_s:
                self._go('EXIT_BACK')
            return 0, 0

        if st == 'EXIT_BACK':         # 뒤로 붙여서 나갈 공간 확보
            if rear_hit or self._moved() > 0.35:
                self._go('EXIT_TURN')
                return 100, 0
            return 0, -p.move_pwm

        if st == 'EXIT_TURN':
            if front_hit and o.yaw > -p.exit_yaw * 0.7:
                self._go('EXIT_BACK_TURN')
                return -100, 0
            if o.yaw <= -p.exit_yaw:
                self._go('EXIT_COUNTER')
                return -100, 0
            return 100, p.move_pwm

        if st == 'EXIT_BACK_TURN':    # 앞이 막히면 반대로 꺾고 조금 후진한 뒤 다시 시도
            if rear_hit or self._moved() > 0.3:
                self._go('EXIT_TURN')
                return 100, 0
            return -100, -p.move_pwm

        if st == 'EXIT_COUNTER':
            if o.yaw >= -p.yaw_tol:
                self._go('LEAVE')
                return 0, 0
            return -100, p.move_pwm

        if st == 'LEAVE':
            if self._moved() >= p.leave_dist:
                self._go('DONE')
                return 0, 0
            return max(-30.0, min(30.0, 150.0 * o.yaw)), p.search_pwm

        return 0, 0                   # DONE, FAILED
