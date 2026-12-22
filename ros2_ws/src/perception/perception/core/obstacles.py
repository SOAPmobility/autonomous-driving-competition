"""라이다 스캔 -> 전방/좌/우 거리, 내 차로 앞 장애물, 옆 차로 막힘 여부.

좌표: x = 오른쪽(+), y = 앞쪽(+), 원점 = 앞범퍼 가운데 (차로 중심선과 같은 좌표).
차로 중심선(path_poly)을 주면 그 곡선을 따라 검사하므로, 굽은 길에서 트랙 밖 벽을
내 차로 장애물로 오인하는 일이 줄어든다. 없으면 직진으로 본다.
"""
from dataclasses import dataclass, field
import numpy as np


@dataclass
class ObstacleParams:
    angle_offset_deg: float = 0.0
    min_range_m: float = 0.05
    max_range_m: float = 6.0
    front_half_angle_deg: float = 25.0
    side_max_angle_deg: float = 90.0
    stop_dist_m: float = 0.65
    blind_angles_deg: list = field(default_factory=lambda: [135.0, 180.0, -180.0, -135.0])
    lidar_y_m: float = 0.0          # 앞범퍼 기준 라이다 위치(m, 뒤에 달렸으면 음수)
    lane_width_m: float = 0.90      # 차로 간격(선 중심 사이)
    path_half_width_m: float = 0.40  # 내 차로에서 장애물로 볼 좌우 폭
    side_back_m: float = 1.0        # 옆 차로를 앞범퍼 뒤로 얼마나 볼지
    side_ahead_m: float = 3.0       # 옆 차로를 앞으로 얼마나 볼지
    min_points: int = 3             # 이보다 적은 점은 잡음으로 무시


@dataclass
class ObstacleResult:
    front: float
    left: float
    right: float
    emergency: bool
    path: float             # 내 차로 위 가장 가까운 장애물의 앞쪽 거리(앞범퍼 기준)
    left_blocked: bool      # 왼쪽 옆 차로에 물체 있음
    right_blocked: bool
    xy: np.ndarray          # 화면 표시용 점 좌표
    zone: np.ndarray        # 점마다 구역 번호(아래 Z_*)


Z_IGNORED, Z_OTHER, Z_PATH, Z_LEFT, Z_RIGHT = range(5)


def process_scan(ranges, angle_min, angle_increment, range_min, range_max, p, path_poly=None):
    r = np.asarray(ranges, dtype=float)
    deg = np.degrees(angle_min + np.arange(len(r)) * angle_increment) + p.angle_offset_deg
    deg = (deg + 180.0) % 360.0 - 180.0
    seen = np.isfinite(r) & (r > 0)
    r, deg = r[seen], deg[seen]

    ok = (r >= max(p.min_range_m, range_min)) & (r <= min(p.max_range_m, range_max))
    for lo, hi in zip(p.blind_angles_deg[0::2], p.blind_angles_deg[1::2]):
        ok &= ~((deg >= lo) & (deg <= hi))

    x = -r * np.sin(np.radians(deg))
    y = r * np.cos(np.radians(deg)) + p.lidar_y_m

    def nearest(values):
        """잡음 점 하나에 반응하지 않도록 min_points 번째로 가까운 값."""
        if len(values) < p.min_points:
            return float(p.max_range_m)
        return float(np.partition(values, p.min_points - 1)[p.min_points - 1])

    fh, sm = p.front_half_angle_deg, p.side_max_angle_deg
    front = nearest(r[ok & (np.abs(deg) <= fh)])
    left = nearest(r[ok & (deg > fh) & (deg <= sm)])
    right = nearest(r[ok & (deg < -fh) & (deg >= -sm)])

    center = np.zeros_like(y)
    if path_poly is not None:
        center = np.polyval(path_poly, np.clip(y, 0.0, p.side_ahead_m))
    lat = x - center
    half = p.lane_width_m / 2
    on_path = ok & (y > 0) & (np.abs(lat) <= p.path_half_width_m)
    beside = ok & (y >= -p.side_back_m) & (y <= p.side_ahead_m)
    # 차선 바로 위(±5cm)는 양쪽 어디에도 넣지 않음
    in_right = beside & (lat > half + 0.05) & (lat < 3 * half - 0.05)
    in_left = beside & (lat < -half - 0.05) & (lat > -3 * half + 0.05)

    zone = np.where(ok, Z_OTHER, Z_IGNORED)
    zone[on_path], zone[in_left], zone[in_right] = Z_PATH, Z_LEFT, Z_RIGHT
    return ObstacleResult(
        front=front, left=left, right=right,
        emergency=front <= p.stop_dist_m,
        path=nearest(y[on_path]),
        left_blocked=int(in_left.sum()) >= p.min_points,
        right_blocked=int(in_right.sum()) >= p.min_points,
        xy=np.stack([x, y], 1), zone=zone,
    )
