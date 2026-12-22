"""라이다 한 바퀴(LaserScan) -> 물체 묶음.

좌표: x = 오른쪽(+), y = 앞범퍼에서 앞쪽(+), m (v0.1 의 바닥 좌표와 같음)
"""
from dataclasses import dataclass, field
import math
import numpy as np

MAX_PTS = 20


@dataclass
class LidarParams:
    mount_x: float = 0.0          # ★ 라이다 위치: 차 가운데에서 오른쪽(+)
    mount_y: float = 0.0          # ★ 앞범퍼 끝에서 앞쪽(+)
    mount_yaw_deg: float = 0.0    # ★ 라이다 0도가 차 앞에서 왼쪽(반시계)으로 돌아간 각도
    fov_deg: float = 180.0        # 앞쪽 이 각도만 사용(차체에 가리는 뒤쪽 제거)
    max_range: float = 4.0
    cluster_gap: float = 0.15     # 이웃 점 사이가 이보다 벌어지면 다른 물체
    min_points: int = 4


@dataclass
class Cluster:
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    points: int
    xs: list = field(default_factory=list)      # 표면 점(최대 MAX_PTS 개)
    ys: list = field(default_factory=list)


def scan_to_points(ranges, angle_min, angle_inc, p, range_min=0.05):
    r = np.asarray(ranges, float)
    ang = angle_min + np.arange(len(r)) * angle_inc + math.radians(p.mount_yaw_deg)   # 0 = 앞, 반시계 +
    ang = np.arctan2(np.sin(ang), np.cos(ang))
    ok = np.isfinite(r) & (r > range_min) & (r < p.max_range) & (np.abs(ang) <= math.radians(p.fov_deg) / 2)
    r, ang = r[ok], ang[ok]
    order = np.argsort(ang)          # 라이다가 0~360도로 줘도 앞쪽이 이어지게 정렬
    r, ang = r[order], ang[order]
    return np.stack([-r * np.sin(ang) + p.mount_x, r * np.cos(ang) + p.mount_y], axis=1)


def cluster(points, p):
    if len(points) == 0:
        return []
    cut = np.where(np.linalg.norm(np.diff(points, axis=0), axis=1) > p.cluster_gap)[0] + 1
    out = []
    for g in np.split(points, cut):
        if len(g) >= p.min_points:
            few = g[np.unique(np.linspace(0, len(g) - 1, MAX_PTS).astype(int))]
            out.append(Cluster(float(g[:, 0].min()), float(g[:, 0].max()),
                               float(g[:, 1].min()), float(g[:, 1].max()), len(g),
                               few[:, 0].tolist(), few[:, 1].tolist()))
    return out
