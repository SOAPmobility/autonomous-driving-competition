"""차로 중심선 추정.

두 가지 방식이 같은 결과(LaneEstimate)를 냅니다.
- detect_from_lines : OpenCV로 흰 선(실선·점선)을 찾음. 학습 모델 없이 바로 사용 가능
- detect_from_region: YOLO 분할 결과의 '차로 영역'(예: lane2 클래스)으로 중심을 찾음

결과는 모두 바닥 좌표(m)로 나옵니다: x = 오른쪽(+), y = 앞쪽(+), 원점 = 앞범퍼 아래.
"""
from collections import deque
from dataclasses import dataclass, field
import numpy as np
import cv2


@dataclass
class LaneParams:
    line_spacing: float = 0.90      # 두 선 중심 사이 거리(m) = 차로 85cm + 선 폭 5cm
    line_width: float = 0.05        # 선 폭(m)
    tophat_width: float = 0.21      # 이 폭보다 넓은 밝은 덩어리(반사·회색 바닥)는 지움(m)
    min_contrast: int = 35          # 선으로 볼 최소 밝기 차이(0~255)
    n_windows: int = 10             # 슬라이딩 윈도 개수
    window_margin: float = 0.15     # 윈도 좌우 탐색 폭(m)
    min_pix: int = 25               # 윈도 안에 이만큼 흰 픽셀이 있어야 선으로 인정
    base_search: float = 0.30       # 시작 위치를 찾을 때 기대 위치에서 좌우로 볼 범위(m)
    base_min: int = 10              # 시작 위치 봉우리로 인정할 최소 픽셀 수
    min_span: float = 0.35          # 선으로 인정할 최소 길이(앞뒤 방향, m)
    width_tol: float = 0.25         # 두 선 간격이 line_spacing ± 이 값을 벗어나면 한쪽만 믿음(m)
    region_half: float = 0.425      # 영역 방식: 차로 절반 폭(m)
    dash_min_gap: float = 0.20      # 선이 이만큼 끊겼다 다시 이어지면 점선(m) - 트랙 점선 간격보다 작게
    solid_max_gap: float = 0.10     # 끊긴 곳이 모두 이보다 짧으면 실선(m)
    type_min_view: float = 0.80     # 선을 이만큼은 봐야 종류를 판단(m)
    gap_tol: float = 40.0           # 끊긴 곳 밝기가 옆 바닥과 이보다 다르면 물체가 가린 것으로 봄
    type_votes: int = 10            # 종류를 알아낸 최근 이 장수로 다수결
    type_memory: int = 60           # 이 장수 동안 새 근거가 없으면 '모름'으로 되돌림


LINE_UNKNOWN, LINE_SOLID, LINE_DASHED = 0, 1, 2


@dataclass
class LaneEstimate:
    ok: bool = False
    confidence: float = 0.0
    center_poly: np.ndarray = field(default_factory=lambda: np.zeros(3))  # x = a*y^2 + b*y + c
    y_lo: float = 0.0
    y_hi: float = 0.0
    left_poly: object = None
    right_poly: object = None
    source: str = ''
    left_type: int = LINE_UNKNOWN
    right_type: int = LINE_UNKNOWN

    def center_x(self, y):
        return float(np.polyval(self.center_poly, y))

    def heading_deg(self, y=None):
        """차로가 차 진행 방향에 비해 몇 도 틀어져 있는지(+ = 오른쪽으로 휨)."""
        if y is None:
            y = self.y_lo
        a, b, _ = self.center_poly
        return float(np.degrees(np.arctan(2 * a * y + b)))

    def sample(self, ys):
        return [(float(y), self.center_x(y)) for y in ys]


def _fit(ys, xs, w=None):
    """x = f(y) 2차식. 점 범위가 짧으면 1차식으로 낮춰 과적합을 막음."""
    ys = np.asarray(ys, float)
    xs = np.asarray(xs, float)
    if len(ys) < 3:
        return None
    span = ys.max() - ys.min()
    deg = 2 if span > 0.8 else 1
    p = np.polyfit(ys, xs, deg, w=w)
    if deg == 1:
        p = np.array([0.0, p[0], p[1]])
    return p


class LaneDetector:
    def __init__(self, birdeye, params=None):
        self.be = birdeye
        self.p = params or LaneParams()
        self.prev_left = None
        self.prev_right = None
        self.debug = None
        self.crosswalk = False
        self._votes = {s: deque(maxlen=max(1, int(self.p.type_votes))) for s in 'LR'}
        self._line_x = {'L': None, 'R': None}
        self._vote_age = {'L': 0, 'R': 0}

    def white_mask(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        bev = self.be.warp(gray)
        valid = self.be.valid_mask(gray.shape)
        k = max(3, int(round(self.p.tophat_width / self.be.res)) | 1)
        tophat = cv2.morphologyEx(bev, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (k, 1)))
        vals = tophat[valid > 0]
        th = self.p.min_contrast
        if vals.size:
            th = max(th, int(np.percentile(vals, 98) * 0.5))
        binary = ((tophat >= th) & (valid > 0)).astype(np.uint8) * 255
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        return bev, binary

    def line_type(self, bev, binary, valid, poly):
        """한 장에서 선 하나의 종류. 확실하지 않으면 LINE_UNKNOWN."""
        be, p = self.be, self.p
        v = np.arange(binary.shape[0] - 1, -1, -1)      # 가까운 곳 -> 먼 곳
        _, y = be.bev_to_ground(0, v)
        u = np.round((np.polyval(poly, y) - be.x_min) / be.res).astype(int)
        half = max(2, int(round(0.04 / be.res)))
        side = int(round(0.15 / be.res))
        inside = (u - side - 2 >= 0) & (u + side + 3 <= binary.shape[1])
        v, u = v[inside], u[inside]
        seen = valid[v, u] > 0
        v, u = v[seen], u[seen]
        if len(v) * be.res < p.type_min_view:
            return LINE_UNKNOWN
        band = np.arange(-half, half + 1)
        paint = (binary[v[:, None], u[:, None] + band] > 0).sum(1) >= 2
        on = np.flatnonzero(paint)
        if len(on) == 0:
            return LINE_UNKNOWN
        # 양쪽 끝이 모두 칠로 막힌 빈 구간만 센다 (시야 끝에서 끊긴 것은 근거가 못 됨)
        jumps = np.flatnonzero(np.diff(on) > 1)
        gaps = [(on[j] + 1, on[j + 1]) for j in jumps]
        longest = max(((b - a) * be.res for a, b in gaps), default=0.0)
        if longest <= p.solid_max_gap:
            # 보이는 범위를 끝까지 채워야 실선. 아니면 긴 점선 토막 하나만 본 것일 수 있다
            missing = (on[0] + len(v) - 1 - on[-1]) * be.res
            return LINE_SOLID if missing <= p.dash_min_gap else LINE_UNKNOWN
        road_px = np.concatenate([bev[v, u - side], bev[v, u + side]]).astype(float)
        n = len(v)
        dashed = False
        for a, b in gaps:
            if (b - a) * be.res < p.dash_min_gap:
                continue
            gap = bev[v[a:b, None], u[a:b, None] + band].astype(float)
            road = np.concatenate([road_px[a:b], road_px[n + a:n + b]])
            if abs(np.median(gap) - np.median(road)) > p.gap_tol or np.std(gap) > p.gap_tol:
                return LINE_UNKNOWN     # 바닥이 아니라 물체가 선을 가린 모양
            dashed = True
        return LINE_DASHED if dashed else LINE_UNKNOWN

    def _vote(self, side, poly, y0, now_type):
        """여러 장 다수결. 추적하는 선이 바뀌면(차로 변경) 처음부터 다시 모은다."""
        votes = self._votes[side]
        x = float(np.polyval(poly, y0)) if poly is not None else None
        last = self._line_x[side]
        if x is not None:
            if last is not None and abs(x - last) > 0.25:
                votes.clear()
            self._line_x[side] = x
        # '모름'은 표로 치지 않는다: 점선은 끊긴 곳이 시야에 다 들어온 장에서만 알 수 있다
        if now_type != LINE_UNKNOWN:
            votes.append(now_type)
            self._vote_age[side] = 0
        else:
            self._vote_age[side] += 1
            if self._vote_age[side] > self.p.type_memory:
                votes.clear()
        need = max(1, int(np.ceil(votes.maxlen * 0.6)))
        for t in (LINE_SOLID, LINE_DASHED):
            if sum(k == t for k in votes) >= need:
                return t
        return LINE_UNKNOWN

    def _base(self, hist, expect_x, search=None):
        be = self.be
        u0 = int(round((expect_x - be.x_min) / be.res))
        r = int(round((search or self.p.base_search) / be.res))
        lo, hi = max(0, u0 - r), min(len(hist), u0 + r)
        if hi <= lo:
            return None
        seg = hist[lo:hi]
        if seg.max() < self.p.base_min:
            return None
        return lo + int(np.argmax(seg))

    def _track(self, binary, u_start):
        be, p = self.be, self.p
        h, _ = binary.shape
        win_h = h // p.n_windows
        margin = int(round(p.window_margin / be.res))
        nz_v, nz_u = binary.nonzero()
        u = u_start
        keep = []
        misses = 0
        for i in range(p.n_windows):
            v_hi = h - i * win_h
            v_lo = v_hi - win_h
            sel = ((nz_v >= v_lo) & (nz_v < v_hi) & (nz_u >= u - margin) & (nz_u < u + margin)).nonzero()[0]
            if len(sel) >= p.min_pix:
                keep.append(sel)
                u = int(np.mean(nz_u[sel]))
                misses = 0
            else:
                misses += 1
                if misses > 3:
                    break
        if not keep:
            return None, 0
        idx = np.concatenate(keep)
        xs, ys = be.bev_to_ground(nz_u[idx], nz_v[idx])
        if ys.max() - ys.min() < p.min_span:
            return None, len(idx)
        return _fit(ys, xs), len(idx)

    def _peaks(self, hist):
        sep = max(1, int(round(0.15 / self.be.res)))
        sm = np.convolve(hist, np.ones(5) / 5, mode='same')
        peaks = []
        for u in np.argsort(sm)[::-1]:
            if sm[u] < self.p.base_min:
                break
            if all(abs(u - q) >= sep for q in peaks):
                peaks.append(int(u))
            if len(peaks) >= 12:
                break
        return sorted(peaks)

    def _fallback_bases(self, peaks):
        res, x0, p = self.be.res, self.be.x_min, self.p
        xs = [q * res + x0 for q in peaks]
        best, best_cost = (None, None), 1e9
        for i in range(len(xs)):
            for j in range(i + 1, len(xs)):
                gap = xs[j] - xs[i]
                if abs(gap - p.line_spacing) < p.width_tol:
                    cost = abs((xs[i] + xs[j]) / 2)
                    if cost < best_cost:
                        best, best_cost = (peaks[i], peaks[j]), cost
        if best[0] is None and peaks:
            q = max(peaks, key=lambda u: self._hist_cache[u])
            x = q * res + x0
            if abs(x) < 1.0:
                best = (None, q) if x > 0 else (q, None)
        return best

    def detect_from_lines(self, bgr):
        p = self.p
        bev, binary = self.white_mask(bgr)
        h = binary.shape[0]
        hist = np.sum(binary[h * 2 // 3:, :] > 0, axis=0)
        half = p.line_spacing / 2

        peaks_low = self._peaks(np.sum(binary[h // 2:, :] > 0, axis=0))
        if len(peaks_low) >= 5:
            xs = np.diff(peaks_low) * self.be.res
            if np.sum(xs < 0.45) >= 3:
                est = LaneEstimate(source='crosswalk', y_lo=self.be.y_min, y_hi=self.be.y_max)
                self.crosswalk = True
                self.debug = self._draw(bev, binary, est)
                return est
        self.crosswalk = False

        exp_l = self.prev_left if self.prev_left is not None else -half
        exp_r = self.prev_right if self.prev_right is not None else half
        ul, ur = self._base(hist, exp_l), self._base(hist, exp_r)
        res, x0 = self.be.res, self.be.x_min
        if ul is not None and ur is None:
            ur = self._base(hist, ul * res + x0 + p.line_spacing, p.width_tol)
        elif ur is not None and ul is None:
            ul = self._base(hist, ur * res + x0 - p.line_spacing, p.width_tol)
        if ul is None and ur is None:
            self._hist_cache = hist
            ul, ur = self._fallback_bases(self._peaks(hist))
        if ul is not None and ur is not None and abs(ul - ur) * self.be.res < p.line_spacing * 0.5:
            x_found = (ul + ur) / 2 * self.be.res + self.be.x_min
            if abs(x_found - exp_l) <= abs(x_found - exp_r):
                ur = None
            else:
                ul = None
        lp, nl = self._track(binary, ul) if ul is not None else (None, 0)
        rp, nr = self._track(binary, ur) if ur is not None else (None, 0)
        if lp is None and rp is None:
            self._hist_cache = hist
            fl, fr = self._fallback_bases(self._peaks(hist))
            if (fl, fr) != (ul, ur):
                lp, nl = self._track(binary, fl) if fl is not None else (None, 0)
                rp, nr = self._track(binary, fr) if fr is not None else (None, 0)

        y0 = self.be.y_min + 0.05
        if lp is not None and rp is not None:
            width = np.polyval(rp, y0) - np.polyval(lp, y0)
            if abs(width - p.line_spacing) > p.width_tol:
                if nl >= nr:
                    rp = None
                else:
                    lp = None

        est = LaneEstimate(source='lines', y_lo=self.be.y_min, y_hi=self.be.y_max)
        if lp is not None and rp is not None:
            est.center_poly = (lp + rp) / 2
            est.confidence = 1.0
        elif rp is not None:
            est.center_poly = rp - np.array([0, 0, half])
            est.confidence = 0.6
        elif lp is not None:
            est.center_poly = lp + np.array([0, 0, half])
            est.confidence = 0.6
        est.ok = est.confidence > 0
        est.left_poly, est.right_poly = lp, rp

        self.prev_left = float(np.polyval(lp, y0)) if lp is not None else (
            float(np.polyval(rp, y0)) - p.line_spacing if rp is not None else None)
        self.prev_right = float(np.polyval(rp, y0)) if rp is not None else (
            float(np.polyval(lp, y0)) + p.line_spacing if lp is not None else None)

        # 차가 옆 차로로 넘어갔으면 다음 장부터 새 차로의 선을 찾는다
        if est.ok:
            cx = est.center_x(y0)
            if abs(cx) > p.line_spacing * 0.6:
                move = -np.sign(cx) * p.line_spacing
                self.prev_left += move
                self.prev_right += move

        valid = self.be.valid_mask(bgr.shape)
        for side, poly in (('L', lp), ('R', rp)):
            t = self.line_type(bev, binary, valid, poly) if poly is not None else LINE_UNKNOWN
            t = self._vote(side, poly, y0, t)
            if side == 'L':
                est.left_type = t
            else:
                est.right_type = t

        self.debug = self._draw(bev, binary, est)
        return est

    def detect_from_region(self, region_mask_img, bgr=None):
        """region_mask_img: 원본 영상 크기의 0/255 마스크(차로 영역)."""
        p, be = self.p, self.be
        bev_mask = be.warp(region_mask_img, nearest=True)
        valid = be.valid_mask(region_mask_img.shape)
        h, w = bev_mask.shape
        car_u = (0.0 - be.x_min) / be.res
        ys, xs, wts = [], [], []
        step = max(1, int(round(0.05 / be.res)))
        last_c = car_u
        for v in range(h - 1, -1, -step):
            row = bev_mask[v] > 0
            if not row.any():
                continue
            d = np.diff(np.concatenate(([0], row.view(np.int8), [0])))
            starts, ends = np.where(d == 1)[0], np.where(d == -1)[0] - 1
            j = int(np.argmin(np.abs((starts + ends) / 2 - last_c)))
            a, b = starts[j], ends[j]
            a_edge = a <= 1 or valid[v, max(a - 2, 0)] == 0
            b_edge = b >= w - 2 or valid[v, min(b + 2, w - 1)] == 0
            half_px = p.region_half / be.res
            if not a_edge and not b_edge:
                c, wt = (a + b) / 2, 1.0
                if abs((b - a) * be.res - 2 * p.region_half) > p.width_tol:
                    wt = 0.3
            elif a_edge and not b_edge:
                c, wt = b - half_px, 0.5
            elif b_edge and not a_edge:
                c, wt = a + half_px, 0.5
            else:
                continue
            last_c = c
            x, y = be.bev_to_ground(c, v)
            xs.append(float(x))
            ys.append(float(y))
            wts.append(wt)
        est = LaneEstimate(source='region', y_lo=be.y_min, y_hi=be.y_max)
        if len(ys) >= 4 and (max(ys) - min(ys)) >= p.min_span:
            est.center_poly = _fit(ys, xs, w=np.asarray(wts))
            est.confidence = float(min(1.0, np.mean(wts) * len(ys) / (h / step) * 1.5))
            est.ok = True
            est.y_lo, est.y_hi = min(ys), max(ys)
        if bgr is not None:
            bev = be.warp(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        else:
            bev = np.zeros_like(bev_mask)
        self.debug = self._draw(bev, bev_mask, est)
        return est

    def _draw(self, bev_gray, binary, est):
        dbg = cv2.cvtColor(bev_gray, cv2.COLOR_GRAY2BGR)
        dbg[binary > 0] = (0, 200, 255)
        be = self.be
        ys = np.linspace(be.y_min, be.y_max, 40)

        def poly_pts(poly):
            u, v = be.ground_to_bev(np.polyval(poly, ys), ys)
            return np.stack([u, v], 1).astype(np.int32).reshape(-1, 1, 2)

        for poly, col in ((est.left_poly, (255, 120, 0)), (est.right_poly, (0, 0, 255))):
            if poly is not None:
                cv2.polylines(dbg, [poly_pts(poly)], False, col, 2)
        if est.ok:
            cv2.polylines(dbg, [poly_pts(est.center_poly)], False, (0, 255, 0), 2)
        cu, _ = be.ground_to_bev(0.0, be.y_min)
        cv2.line(dbg, (int(cu), dbg.shape[0] - 1), (int(cu), dbg.shape[0] - 25), (255, 255, 255), 2)
        cv2.putText(dbg, f'{est.source} conf {est.confidence:.1f}', (5, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        names = ('?', 'SOLID', 'DASHED')
        cv2.putText(dbg, f'L:{names[est.left_type]} R:{names[est.right_type]}', (5, 36),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        return dbg


def polygons_to_mask(polygons, height, width):
    """YOLO 분할 결과(테두리 점 목록들)를 채운 마스크로."""
    mask = np.zeros((height, width), np.uint8)
    for poly in polygons:
        pts = np.asarray(poly, dtype=np.float32).reshape(-1, 2)
        if len(pts) >= 3:
            cv2.fillPoly(mask, [np.round(pts).astype(np.int32)], 255)
    return mask
