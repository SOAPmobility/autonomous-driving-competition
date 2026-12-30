"""상태기계의 주차 성공률을 오차 조건별로 잰다 (기준선). 강화학습 정책은 이 숫자를 넘어야 채택한다.

실행: python3 -m cle53_parking.core.evaluate --trials 60
"""
import argparse
from collections import Counter
from multiprocessing import Pool
import random

from .geometry import CarGeometry
from .parking_fsm import ParkingFSM
from .simulator import ParkingSim, SimConfig, run_fsm

# 이름: (회전 반경 오차, 속도 오차, 조향 중립 오차[명령 단위])
CONDITIONS = {
    'ideal': (0.0, 0.0, 0.0),
    'speed_5pct': (0.0, 0.05, 0.0),
    'speed_10pct': (0.0, 0.10, 0.0),
    'radius_5pct': (0.05, 0.0, 0.0),
    'radius_10pct': (0.10, 0.0, 0.0),
    'steer_bias_1': (0.0, 0.0, 1.0),
    'steer_bias_3': (0.0, 0.0, 3.0),
    'all_small': (0.03, 0.03, 1.0),
    'all_large': (0.10, 0.10, 3.0),
}


def random_config(seed, radius, cond, lidar=False):
    g = random.Random(seed)
    er, es, eb = CONDITIONS[cond]
    return SimConfig(car=CarGeometry(min_turn_radius=radius * (1 + er * g.uniform(-1, 1))),
                     first_car_slot=seed % 2, side_gap=g.uniform(0.25, 0.58),
                     speed_per_pwm=0.004 * (1 + es * g.uniform(-1, 1)),
                     steer_bias=eb * g.uniform(-1, 1), lidar_odom=lidar,
                     lidar_scale_err=0.02 * g.uniform(-1, 1), seed=seed)


def trial(args):
    seed, radius, cond, lidar = args
    r = run_fsm(ParkingSim(random_config(seed, radius, cond, lidar)), ParkingFSM(CarGeometry(min_turn_radius=radius)))
    return 'ok' if r['ok'] else f"{r['why']}@{r['state']}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trials', type=int, default=60)
    ap.add_argument('--radius', type=float, nargs='+', default=[1.4])
    ap.add_argument('--lidar', action='store_true', help='라이다 오도메트리 사용')
    a = ap.parse_args()
    with Pool() as pool:
        for radius in a.radius:
            for cond in CONDITIONS:
                c = Counter(pool.map(trial, [(i, radius, cond, a.lidar) for i in range(a.trials)]))
                fails = ', '.join(f'{k} {v}' for k, v in c.most_common() if k != 'ok')
                print(f"R={radius:.2f} {cond:13s} 성공 {c['ok']}/{a.trials}  {fails}", flush=True)


if __name__ == '__main__':
    main()
