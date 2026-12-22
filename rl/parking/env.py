"""평행주차 강화학습 환경 (Gymnasium).

기하 상태기계(parking_fsm)를 버리지 않고, 그 명령에 작은 보정을 더하는 '잔차 강화학습'이다.
- 행동 2개(-1~1): 조향 보정(±40), 속도 배율(0.4~1.0)
- 관측 16개: 초음파 6개, 추정 위치·각도, 조향, 직전 명령, 단계
- 매 판마다 속도·회전 반경·조향 중립 오차를 무작위로 바꿔(도메인 랜덤화) 실차 차이에 버티게 한다
"""
import math
import os
import random
import sys

import gymnasium as gym
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'cle53_parking'))
from cle53_parking.core.evaluate import random_config  # noqa: E402
from cle53_parking.core.geometry import CarGeometry  # noqa: E402
from cle53_parking.core.parking_fsm import ParkingFSM  # noqa: E402
from cle53_parking.core.simulator import SLOT_DEPTH, SLOT_LEN, ParkingSim  # noqa: E402

LEARN_STATES = ('ALIGN', 'REVERSE_IN', 'REVERSE_OUT', 'SHUTTLE_FWD', 'SHUTTLE_REV', 'CENTER')
DT = 0.05


class ParallelParkingEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, condition='all_large', radius=1.4, max_steps=1500):
        self.condition, self.radius, self.max_steps = condition, radius, max_steps
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)
        self.observation_space = gym.spaces.Box(-5.0, 5.0, (16,), np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        case = int(self.np_random.integers(1 << 30))
        self.sim = ParkingSim(random_config(case, self.radius, self.condition, lidar=True))
        self.fsm = ParkingFSM(CarGeometry(min_turn_radius=self.radius))
        self.us = self.sim.ultrasonic()
        self.n, self.last = 0, (0.0, 0.0)
        while self.fsm.state == 'SEARCH':          # 빈칸 찾기까지는 기하 로직에 맡김
            self._advance(0.0, 1.0)
            if self.sim.collided():                # 드물게 탐색 중 충돌한 판은 다시 뽑음
                return self.reset(seed=None)
        if self.fsm.state != 'ALIGN':
            return self.reset(seed=None)
        self.cost = self._cost()
        return self._obs(), {}

    def _advance(self, d_steer, speed):
        steer, pwm = self.fsm.step(self.us, DT, self.sim.lidar_pose())
        steer = max(-100.0, min(100.0, steer + d_steer))
        db = self.fsm.p.pwm_deadband
        if pwm:
            pwm = math.copysign(db + (abs(pwm) - db) * speed, pwm)
        self.sim.step(steer, pwm, DT)
        self.us = self.sim.ultrasonic()
        self.last = (steer / 100.0, pwm / 100.0)

    def _cost(self):
        """목표 자세(칸 가운데, 나란함)에서 얼마나 벗어났는지."""
        s, k = self.sim, self.sim.cfg.car
        mid = k.wheelbase / 2 + (k.front_overhang - k.rear_overhang) / 2
        cx, cy = s.x + mid * math.cos(s.yaw), s.y + mid * math.sin(s.yaw)
        tx = s.row_x + (s.target_slot + 0.5) * SLOT_LEN
        ty = s.row_y + SLOT_DEPTH / 2
        return math.hypot(cx - tx, cy - ty) + 0.5 * abs(s.yaw)

    def _obs(self):
        o, plan = self.fsm.odom, self.fsm.plan
        us = [2.0 if v is None else v for v in self.us]
        stage = LEARN_STATES.index(self.fsm.state) if self.fsm.state in LEARN_STATES else len(LEARN_STATES)
        v = us + [o.x - plan['start_x'], o.x - plan['center_x'], o.y - plan['lateral'], math.sin(o.yaw),
                  math.cos(o.yaw), plan['theta'], self.sim.steer / 100.0, *self.last, stage / len(LEARN_STATES)]
        return np.clip(np.array(v, np.float32), -5.0, 5.0)

    def step(self, action):
        a = np.clip(action, -1.0, 1.0)
        self._advance(40.0 * float(a[0]), 0.7 + 0.3 * float(a[1]))
        self.n += 1
        cost = self._cost()
        reward = 5.0 * (self.cost - cost) - 0.005 - 0.002 * abs(float(a[0]))
        self.cost = cost
        info = {'success': False}
        if self.sim.collided():
            return self._obs(), reward - 10.0, True, False, info
        if self.fsm.state not in LEARN_STATES:     # 정차 단계까지 옴 -> 네 바퀴가 칸 안인지로 채점
            info['success'] = self.sim.wheels_in_slot()
            return self._obs(), reward + (10.0 if info['success'] else -5.0), True, False, info
        return self._obs(), reward, False, self.n >= self.max_steps, info


def success_rate(policy, episodes, condition, radius=1.4, seed=10000):
    """policy(obs) -> action. 같은 seed 면 같은 문제들로 비교된다."""
    env, ok = ParallelParkingEnv(condition, radius), 0
    for i in range(episodes):
        obs, _ = env.reset(seed=seed + i)
        done = False
        while not done:
            obs, _, term, trunc, info = env.step(policy(obs))
            done = term or trunc
        ok += info['success']
    return ok / episodes


# 보정을 하지 않는 정책 = 기하 로직 그대로(기준선)
def baseline(_obs):
    return np.array([0.0, 1.0], np.float32)


if __name__ == '__main__':
    random.seed(0)
    for c in ('ideal', 'all_small', 'all_large'):
        print(f'{c:10s} 기준선 성공률 {success_rate(baseline, 60, c):.0%}')
