"""규정집 4.6.1 기준 자동 채점: 이탈, 충돌, 점선 침범, 5초 정지, 랩타임."""
import math

from cle53_parking.core.simulator import corners, overlap

from .world import FRONT, HALF_WIDTH, REAR, SCALE, wheels

LINE = 0.05 * SCALE / 2          # 선 절반 폭
OBSTACLE_LEN, OBSTACLE_HALF = 2.15, 0.90   # 장애물 차 절반 길이와 절반 폭(시뮬레이터 m)
TIRE = 0.10                      # 바퀴 접지면 절반 폭(시뮬레이터 m)


class Referee:
    def __init__(self, track, laps=2, allow_center=False, time_limit=240.0):
        self.track, self.laps, self.allow_center, self.limit = track, laps, allow_center, time_limit
        self.cross = 0             # 점선 침범 횟수
        self.on_line = False
        self.lap_times = []
        self.t_line = None         # 마지막으로 랩타이머(T1)를 지난 시각
        self.prev_front = None
        self.still = 0.0
        self.t_start = None
        self.result = None
        self.path = []
        self.lane2_err = []        # 2차로 중심에서 벗어난 거리(실제 m)
        self.pen = []

    def update(self, t, x, y, yaw, speed, dt, obstacles=()):
        """시뮬레이션 시각, 차 위치, 앞쪽 방향, 속도. 끝났으면 결과 문자열을 돌려준다."""
        if self.result:
            return self.result
        if self.t_start is None:
            if speed < 0.05:
                return None
            self.t_start = t
        self.path.append((t, x, y, yaw))
        lat = [self.track.lateral(*w) for w in wheels(x, y, yaw)]
        if any(o <= TIRE or i <= TIRE for o, i in lat):
            self.result = 'OUT'
            return self.result
        body = corners(x, y, yaw, REAR, FRONT, HALF_WIDTH)
        if any(overlap(body, corners(a, b, h, OBSTACLE_LEN, OBSTACLE_LEN, OBSTACLE_HALF)) for a, b, h in obstacles):
            self.result = 'COLLISION'
            return self.result
        half = [(o + i) / 2 for o, i in lat]
        # 바퀴가 도로 가운데(점선)보다 안쪽으로 넘어가거나 점선에 닿으면 침범. 점선 빈칸도 선으로 보아 엄격하게 셈
        touching = any(o > h - LINE - TIRE for (o, _), h in zip(lat, half))
        if touching and not self.on_line and not self.allow_center:
            self.cross += 1
            self.pen.append((t - self.t_start, x, y))
        self.on_line = touching
        o, i = self.track.lateral(x, y)
        self.lane2_err.append((o - (o + i) / 4) / SCALE)
        # 랩타이머 = T1 선(x = 0 근처, 그림 왼쪽 직선). 차의 가장 앞부분 기준
        fx, fy = x + math.cos(yaw) * FRONT, y + math.sin(yaw) * FRONT
        if self.prev_front is not None and self.prev_front[0] < 0.0 <= fx and fy < -18:
            if self.t_line is not None:
                self.lap_times.append(t - self.t_line)
            self.t_line = t
        self.prev_front = (fx, fy)
        self.still = self.still + dt if speed < 0.02 else 0.0
        if self.still > 5.0:
            self.result = 'STOPPED'
        elif len(self.lap_times) >= self.laps:
            self.result = 'FINISHED'
        elif t - self.t_start > self.limit:
            self.result = 'TIMEOUT'
        return self.result

    def summary(self):
        e = sorted(abs(v) for v in self.lane2_err) or [0.0]
        return {'result': self.result or 'RUNNING', 'laps': [round(v, 1) for v in self.lap_times],
                'center_line_touches': self.cross, 'penalty_s': 10 * self.cross,
                'lane2_error_m': {'median': round(e[len(e) // 2], 3), 'p95': round(e[int(len(e) * 0.95)], 3),
                                  'max': round(e[-1], 3)}}
