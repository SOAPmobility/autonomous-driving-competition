"""좌측면 초음파로 '차 -> 빈칸 -> 차'를 찾는다.

목표 칸은 추첨으로 2곳 중 하나지만, 두 배치 모두 '처음 만난 차 다음에 나오는 빈칸'이 목표라서
어느 쪽이 뽑혔는지 입력할 필요가 없다 (규정집 4.5.2 그림 기준).
"""
from dataclasses import dataclass


@dataclass
class GapParams:
    car_max_range: float = 0.90   # 이보다 가까우면 옆에 차가 있다고 봄(m)
    confirm_dist: float = 0.06    # 이 거리만큼 같은 판정이 이어져야 인정(튀는 값 제거)
    min_gap: float = 1.30
    max_gap: float = 2.60


class GapDetector:
    """update() 에 '센서가 지나온 거리'와 '측면 거리'를 계속 넣는다."""

    def __init__(self, params=None):
        self.p = params or GapParams()
        self.on_car = None        # None = 아직 차를 못 봄
        self.cand_from = None     # 반대 판정이 시작된 위치
        self.gap_start = None
        self.gap = None           # (시작, 끝)
        self.side = []            # 차 옆면까지 거리 기록

    def update(self, s, side_range):
        """side_range: m. 반사가 없으면 None."""
        near = side_range is not None and side_range < self.p.car_max_range
        if near and self.gap is None:
            self.side.append(side_range)
        state = bool(self.on_car)
        if near == state:
            self.cand_from = None
            return self.gap
        if self.cand_from is None:
            self.cand_from = s
        if s - self.cand_from < self.p.confirm_dist:
            return self.gap
        edge, self.cand_from = self.cand_from, None
        self.on_car = near
        if not near:
            self.gap_start = edge
        elif self.gap_start is not None and self.gap is None:
            if self.p.min_gap <= edge - self.gap_start <= self.p.max_gap:
                self.gap = (self.gap_start, edge)
        return self.gap

    @property
    def side_distance(self):
        """차 옆면까지 거리의 중앙값."""
        v = sorted(self.side)
        return v[len(v) // 2] if v else None
