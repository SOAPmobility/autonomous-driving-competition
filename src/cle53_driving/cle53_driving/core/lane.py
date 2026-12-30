"""차로 중심선 추정.

두 가지 방식이 같은 결과(LaneEstimate)를 냅니다.
- detect_from_lines : OpenCV로 흰 선(실선·점선)을 찾음. 학습 모델 없이 바로 사용 가능
- detect_from_region: YOLO 분할 결과의 '차로 영역'(예: lane2 클래스)으로 중심을 찾음

결과는 모두 바닥 좌표(m)로 나옵니다: x = 오른쪽(+), y = 앞쪽(+), 원점 = 앞범퍼 아래.
"""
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
        self.prev_left = None    # 이전 프레임의 선 위치(m) - 추적용
        self.prev_right = None
        self.debug = None        # 마지막 BEV 디버그 영상
        self.crosswalk = False   # 마지막 프레임에서 횡단보도를 봤는지

    # ------------------------------------------------------------------
    # 1) 흰 선 방식
    # ------------------------------------------------------------------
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
        h, w = binary.shape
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
                if misses > 3:      # 점선 빈칸(약 50cm)은 건너뛰되, 오래 끊기면 중단
                    break
        if not keep:
            return None, 0
        idx = np.concatenate(keep)
        xs, ys = be.bev_to_ground(nz_u[idx], nz_v[idx])
        if ys.max() - ys.min() < p.min_span:
            return None, len(idx)
        return _fit(ys, xs), len(idx)

    def _peaks(self, hist):
        """히스토그램의 봉우리 위치(픽셀) - 서로 15cm 이상 떨어진 것만."""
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
        """기대 위치에서 못 찾았을 때: 간격이 차로 폭과 맞는 봉우리 한 쌍을 고름."""
        res, x0, p = self.be.res, self.be.x_min, self.p
        xs = [q * res + x0 for q in peaks]
        best, best_cost = (None, None), 1e9
        for i in range(len(xs)):
            for j in range(i + 1, len(xs)):
                gap = xs[j] - xs[i]
                if abs(gap - p.line_spacing) < p.width_tol:
                    cost = abs((xs[i] + xs[j]) / 2)          # 차 가운데에 가까운 차로 우선
                    if cost < best_cost:
                        best, best_cost = (peaks[i], peaks[j]), cost
        if best[0] is None and peaks:
            # 짝이 없으면 가장 강한 봉우리 하나만: 차 오른쪽이면 오른쪽 선으로 봄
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

        # 횡단보도: 10cm 띠가 촘촘히 여러 개 → 차선으로 착각하지 않도록 '판단 보류'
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
        if ul is not None and ur is None:          # 한쪽만 찾았으면 차로 폭만큼 떨어진 곳에서 짝을 찾음
            ur = self._base(hist, ul * res + x0 + p.line_spacing, p.width_tol)
        elif ur is not None and ul is None:
            ul = self._base(hist, ur * res + x0 - p.line_spacing, p.width_tol)
        if ul is None and ur is None:
            self._hist_cache = hist
            ul, ur = self._fallback_bases(self._peaks(hist))
        if ul is not None and ur is not None and abs(ul - ur) * self.be.res < p.line_spacing * 0.5:
            # 같은 선을 왼쪽·오른쪽 둘 다로 잡은 경우: 기대 위치에 더 가까운 쪽 하나로만 인정
            x_found = (ul + ur) / 2 * self.be.res + self.be.x_min
            if abs(x_found - exp_l) <= abs(x_found - exp_r):
                ur = None
            else:
                ul = None
        lp, nl = self._track(binary, ul) if ul is not None else (None, 0)
        rp, nr = self._track(binary, ur) if ur is not None else (None, 0)
        if lp is None and rp is None:              # 둘 다 실패 → 봉우리 짝으로 한 번 더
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

        # 다음 프레임 추적용 위치 저장(못 찾으면 기본값으로 돌아감)
        self.prev_left = float(np.polyval(lp, y0)) if lp is not None else (
            float(np.polyval(rp, y0)) - p.line_spacing if rp is not None else None)
        self.prev_right = float(np.polyval(rp, y0)) if rp is not None else (
            float(np.polyval(lp, y0)) + p.line_spacing if lp is not None else None)

        self.debug = self._draw(bev, binary, est)
        return est

    # ------------------------------------------------------------------
    # 2) YOLO 차로 영역 방식
    # ------------------------------------------------------------------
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
            # 연속 구간 중 직전 중심에 가장 가까운 것
            d = np.diff(np.concatenate(([0], row.view(np.int8), [0])))
            starts, ends = np.where(d == 1)[0], np.where(d == -1)[0] - 1
            j = int(np.argmin(np.abs((starts + ends) / 2 - last_c)))
            a, b = starts[j], ends[j]
            a_edge = a <= 1 or valid[v, max(a - 2, 0)] == 0      # 왼쪽 끝이 화면 밖에서 잘림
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
            xs.append(float(x)); ys.append(float(y)); wts.append(wt)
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

    # ------------------------------------------------------------------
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
        return dbg


def polygons_to_mask(polygons, height, width):
    """YOLO 분할 결과(테두리 점 목록들)를 채운 마스크로."""
    mask = np.zeros((height, width), np.uint8)
    for poly in polygons:
        pts = np.asarray(poly, dtype=np.float32).reshape(-1, 2)
        if len(pts) >= 3:
            cv2.fillPoly(mask, [np.round(pts).astype(np.int32)], 255)
    return mask
