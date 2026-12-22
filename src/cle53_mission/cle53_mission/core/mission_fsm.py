"""경기 모드별 상태기계: 어떤 모듈의 명령을 모터로 보낼지 정한다 (ROS 없이 동작).

모드
  tournament      2차선만 따라 2바퀴. 정지는 사람이 키로 함(3.1.4)
  mission1        장애물 회피 + 신호등
  mission1_signal 신호등만(장애물 실패 뒤 단독 진행, 4.4.1)
  mission2        평행주차

신호등 단계: DRIVE -> APPROACH(빨간불 + 정지선 보임) -> WAIT -> CROSSING -> DRIVE
빨간불이 '확실할 때만' 선다. 신호를 못 읽었다고 서면 5초 정지로 미션 전체가 실패(c6)하지만,
못 서고 지나가면 벌점 50점(d4)이라 덜 위험하기 때문이다.
"""
import math
from dataclasses import dataclass

UNKNOWN, RED, YELLOW, GREEN = 0, 1, 2, 3
MODES = ('tournament', 'mission1', 'mission1_signal', 'mission2')


def nearest_in_path(points, steer, half, min_turn_radius, bumper_to_rear):
    """지금 조향으로 계속 갈 때 차 앞부분이 닿을 물체까지의 거리(m). 없으면 None.

    points: (x 오른쪽+, y 앞범퍼에서 앞+) 목록, steer: -100~100, half: 차 절반 폭 + 여유.
    직진 네모로 보면 곡선에서 옆을 지나칠 물체에도 서 버리므로, 회전 원을 따라 쓸고 가는 폭으로 본다.
    """
    k = steer / 100.0 / min_turn_radius            # 곡률(+ = 오른쪽)
    best = None
    for x, y in points:
        if y <= 0:
            continue
        if abs(k) < 0.02:
            hit = abs(x) < half
        else:
            r, inner = 1 / abs(k), x if k > 0 else -x           # inner: 도는 안쪽이 +
            dist = math.hypot(r - inner, y + bumper_to_rear)     # 회전 중심에서 물체까지
            hit = r - half < dist < math.hypot(r + half, bumper_to_rear)
        if hit and (best is None or y < best):
            best = y
    return best


@dataclass
class MissionParams:
    approach_dist: float = 1.6     # 정지선이 이 안에 들어오면 서행(m)
    stop_gap: float = 0.18         # 앞범퍼 ~ 정지선 목표 간격(m). 정차구역이 짧아 여유가 작음
    creep_pwm: int = 65            # 서행 PWM
    creep_mps: float = 0.10        # ★ 실측: creep_pwm 일 때 속도(m/s). 정지선이 화면 밖으로 나간 뒤 거리 계산용
    min_pwm: int = 60              # 속도 배율을 곱해도 이 밑으로는 안 내림(바퀴가 멈춰 5초 정지 실패가 되는 것 방지)
    cross_pwm: int = 80            # 초록불에 출발할 때 최소 PWM
    cross_s: float = 3.0           # 횡단보도를 지나는 동안 CROSSING 유지 시간
    ignore_s: float = 10.0         # 통과 뒤 같은 신호등을 다시 보지 않는 시간
    estop_dist: float = 0.25       # 바로 앞 물체가 이보다 가까우면 정지(m)


@dataclass
class Inputs:
    lane_cmd: tuple = (0, 0, 0)
    parking_cmd: tuple = (0, 0, 0)
    speed_scale: float = 1.0
    light: int = UNKNOWN
    stop_line: float = None        # m, 안 보이면 None
    front_obstacle: float = None   # 진행 경로 바로 앞 물체까지 m


class MissionFSM:
    def __init__(self, mode, params=None):
        if mode not in MODES:
            raise ValueError(f'mode 는 {MODES} 중 하나여야 합니다: {mode}')
        self.mode, self.p = mode, params or MissionParams()
        self.reset()

    def reset(self):
        self.state = 'PARKING' if self.mode == 'mission2' else 'DRIVE'
        self.t = 0.0
        self.ignore = 0.0
        self.dist = None           # 정지선까지 남은 거리 추정
        self.steer = 0

    def _go(self, s):
        self.state, self.t = s, 0.0

    def _scaled(self, pwm, scale):
        return max(min(pwm, self.p.min_pwm), int(pwm * scale))

    def step(self, i, dt):
        """반환 (steer, left, right)."""
        p = self.p
        self.t += dt
        self.ignore = max(0.0, self.ignore - dt)
        if self.mode == 'mission2':
            return tuple(i.parking_cmd)
        steer, left, right = i.lane_cmd
        if self.mode == 'tournament':
            return steer, left, right

        if self.state == 'DRIVE':
            if self.ignore == 0 and i.light == RED and i.stop_line is not None and i.stop_line < p.approach_dist:
                self.dist = i.stop_line
                self._go('APPROACH')
            else:
                if i.front_obstacle is not None and i.front_obstacle < p.estop_dist:
                    return steer, 0, 0
                return steer, self._scaled(left, i.speed_scale), self._scaled(right, i.speed_scale)

        if self.state == 'APPROACH':
            self.steer = steer
            if i.light == GREEN:
                self._go('CROSSING')
            else:
                self.dist = i.stop_line if i.stop_line is not None else self.dist - p.creep_mps * dt
                if self.dist <= p.stop_gap:
                    self._go('WAIT')
                    return steer, 0, 0
                return steer, p.creep_pwm, p.creep_pwm

        if self.state == 'WAIT':
            if i.light != GREEN:
                return self.steer, 0, 0
            self._go('CROSSING')

        # CROSSING: 오래 서 있으면 lane_follower 가 '차선 놓침 정지'로 PWM 0 을 내므로 최소 속도를 보장
        if self.t >= p.cross_s:
            self.ignore = p.ignore_s
            self._go('DRIVE')
        return steer, max(left, p.cross_pwm), max(right, p.cross_pwm)
