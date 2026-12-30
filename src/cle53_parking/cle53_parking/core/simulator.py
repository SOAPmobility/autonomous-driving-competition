"""평행주차 2D 시뮬레이터: 상태기계 검증과 강화학습 환경이 함께 쓴다.

자전거 모델 + 직사각형 충돌 + 초음파 광선. 실제 차와의 차이는 SimConfig 의 오차 값으로 흉내 낸다.
"""
from dataclasses import dataclass, field
import math
import random

from .geometry import CarGeometry

SLOT_LEN, SLOT_DEPTH, LINE_W = 1.50, 0.85, 0.05   # 규정집 2.1


@dataclass
class SimConfig:
    car: CarGeometry = field(default_factory=CarGeometry)   # '진짜' 차
    neighbor_len: float = 1.05
    neighbor_width: float = 0.55
    first_car_slot: int = 0      # 0 또는 1: 입구 쪽부터 센 첫 번째 기준 차량의 칸 번호
    side_gap: float = 0.40       # 출발 때 차 왼쪽 면과 주차열 선 사이 거리(그림에서 추정 0.25~0.58)
    speed_per_pwm: float = 0.004
    pwm_deadband: float = 40.0
    steer_bias: float = 0.0      # 조향 중립 오차(-100~100 단위)
    steer_time: float = 0.8      # 끝에서 끝까지 걸리는 시간
    us_noise: float = 0.01
    us_max: float = 2.0
    lidar_odom: bool = False     # True 면 라이다 오도메트리를 흉내 내 위치를 준다
    lidar_xy_noise: float = 0.01     # 아래 세 값은 가정. 실제 라이다로 재서 바꿀 것
    lidar_yaw_noise: float = 0.01
    lidar_scale_err: float = 0.02
    seed: int = 0


def corners(x, y, yaw, back, front, half_w):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b)
            for a, b in ((-back, -half_w), (front, -half_w), (front, half_w), (-back, half_w))]


def overlap(p, q):
    """볼록 다각형 두 개가 겹치는지(분리축 정리)."""
    for poly in (p, q):
        for i in range(len(poly)):
            ax, ay = poly[i]
            bx, by = poly[(i + 1) % len(poly)]
            nx, ny = by - ay, ax - bx
            a = [nx * u + ny * v for u, v in p]
            b = [nx * u + ny * v for u, v in q]
            if max(a) <= min(b) or max(b) <= min(a):
                return False
    return True


def ray(ox, oy, ang, polys, limit):
    dx, dy = math.cos(ang), math.sin(ang)
    best = limit
    for poly in polys:
        for i in range(len(poly)):
            ax, ay = poly[i]
            bx, by = poly[(i + 1) % len(poly)]
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            t = ((ax - ox) * ey - (ay - oy) * ex) / den
            u = ((ax - ox) * dy - (ay - oy) * dx) / den
            if 0 <= t < best and 0 <= u <= 1:
                best = t
    return best


class ParkingSim:
    def __init__(self, cfg=None):
        self.cfg = c = cfg or SimConfig()
        self.rng = random.Random(c.seed)
        car = c.car
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.steer = 0.0
        self.t = 0.0
        self.v = 0.0
        self.row_y = car.width / 2 + c.side_gap                       # 주차열 선의 Y
        self.row_x = car.wheelbase + car.front_overhang + 0.95        # 첫 칸 시작 X (IN 선에서 약 0.95m)
        self.out_x = self.row_x + 4 * SLOT_LEN + 1.0                  # OUT 선(그림에서 추정)
        self.cars = []
        for slot in (c.first_car_slot, c.first_car_slot + 2):
            cx = self.row_x + (slot + 0.5) * SLOT_LEN
            cy = self.row_y + SLOT_DEPTH / 2
            self.cars.append(corners(cx, cy, 0.0, c.neighbor_len / 2, c.neighbor_len / 2, c.neighbor_width / 2))
        self.target_slot = c.first_car_slot + 1

    # 차 상태 --------------------------------------------------------------
    def body(self):
        k = self.cfg.car
        return corners(self.x, self.y, self.yaw, k.rear_overhang, k.wheelbase + k.front_overhang, k.width / 2)

    def wheels(self):
        k = self.cfg.car
        return corners(self.x, self.y, self.yaw, 0.0, k.wheelbase, k.width / 2 - 0.03)

    def collided(self):
        b = self.body()
        return any(overlap(b, c) for c in self.cars)

    def wheels_in_slot(self, tol=0.0):
        """네 바퀴가 목표 칸 주차선의 바깥 가장자리 안에 있는지(4.5.4)."""
        x0 = self.row_x + self.target_slot * SLOT_LEN - LINE_W / 2 - tol
        x1 = x0 + SLOT_LEN + LINE_W + 2 * tol
        y0 = self.row_y - LINE_W / 2 - tol
        y1 = y0 + SLOT_DEPTH + LINE_W + 2 * tol
        return all(x0 <= a <= x1 and y0 <= b <= y1 for a, b in self.wheels())

    def ultrasonic(self):
        """S1~S6 (m). 반사가 없으면 None. 원뿔을 광선 3개의 최솟값으로 근사."""
        k, c, s = self.cfg.car, math.cos(self.yaw), math.sin(self.yaw)
        f, r, w = k.wheelbase + k.front_overhang, -k.rear_overhang, k.width / 2
        mounts = [(r, w * 0.8, 3*math.pi/4), (r, -w * 0.8, -3*math.pi/4), (k.side_sensor_x, w, math.pi / 2),
                  (k.side_sensor_x, -w, -math.pi / 2), (r, w * 0.8, math.pi), (r, -w * 0.8, math.pi)]
        out = []
        for a, b, ang in mounts:
            ox, oy = self.x + c * a - s * b, self.y + s * a + c * b
            d = min(ray(ox, oy, self.yaw + ang + e, self.cars, self.cfg.us_max) for e in (-0.12, 0.0, 0.12))
            if d >= self.cfg.us_max:
                out.append(None)
            else:
                out.append(max(0.02, d + self.rng.gauss(0, self.cfg.us_noise)))
        return out

    def front_range(self):
        k = self.cfg.car
        f = k.wheelbase + k.front_overhang
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ox, oy = self.x + c*f, self.y + s*f
        return min(ray(ox, oy, self.yaw + e, self.cars, 6.0)
                   for e in (-0.5, -0.25, 0.0, 0.25, 0.5))

    def lidar_pose(self):
        c, g = self.cfg, self.rng
        if not c.lidar_odom:
            return None
        k = 1.0 + c.lidar_scale_err
        return (self.x * k + g.gauss(0, c.lidar_xy_noise), self.y * k + g.gauss(0, c.lidar_xy_noise),
                self.yaw + g.gauss(0, c.lidar_yaw_noise))

    def step(self, steer_cmd, pwm, dt):
        c = self.cfg
        target = max(-100.0, min(100.0, steer_cmd + c.steer_bias))
        lim = 200.0 / c.steer_time * dt
        self.steer += max(-lim, min(lim, target - self.steer))
        m = abs(pwm) - c.pwm_deadband
        self.v = 0.0 if m <= 0 else math.copysign(m * c.speed_per_pwm, pwm)
        kappa = -self.steer / 100.0 / c.car.min_turn_radius
        mid = self.yaw + self.v * kappa * dt / 2
        self.x += self.v * math.cos(mid) * dt
        self.y += self.v * math.sin(mid) * dt
        self.yaw += self.v * kappa * dt
        self.t += dt


def run_fsm(sim, fsm, dt=0.05, t_max=240.0):
    """상태기계를 시뮬레이터에서 끝까지 돌리고 결과를 요약한다."""
    parked_t = 0.0
    parked = False
    trace = []
    while sim.t < t_max:
        steer, pwm = fsm.step(sim.ultrasonic(), dt, sim.lidar_pose(), sim.front_range())
        sim.step(steer, pwm, dt)
        trace.append((sim.t, fsm.state, sim.x, sim.y, sim.yaw))
        if sim.collided():
            return {'ok': False, 'why': 'collision', 'state': fsm.state, 'parked': parked, 't': sim.t, 'trace': trace}
        parked_t = parked_t + dt if (sim.v == 0 and sim.wheels_in_slot()) else 0.0
        parked = parked or parked_t >= 5.0
        if fsm.state in ('DONE', 'FAILED'):
            break
    out = sim.x + sim.cfg.car.wheelbase >= sim.out_x
    ok = parked and out and fsm.state == 'DONE'
    why = '' if ok else ('not_parked' if not parked else 'not_out')
    return {'ok': ok, 'why': why, 'state': fsm.state, 'parked': parked, 't': sim.t, 'trace': trace}
