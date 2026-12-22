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
    max_contrast: int = 55          # 밝기 기준을 자동으로 올릴 때의 상한
    n_windows: int = 10             # 슬라이딩 윈도 개수
    window_margin: float = 0.15     # 윈도 좌우 탐색 폭(m)
    min_pix: int = 25               # 윈도 안에 이만큼 흰 픽셀이 있어야 선으로 인정
    base_search: float = 0.30       # 시작 위치를 찾을 때 기대 위치에서 좌우로 볼 범위(m)
    base_min: int = 10              # 시작 위치 봉우리로 인정할 최소 픽셀 수
    min_span: float = 0.35          # 선으로 인정할 최소 길이(앞뒤 방향, m)
    min_radius: float = 1.0         # 이보다 급하게 휜 중심선은 버림(m)
    max_lost: int = 8               # 이 프레임 수만큼은 직전 곡선 근처에서만 다시 찾음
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


def offset_poly(poly, dist, y_lo, y_hi):
    """선에서 직각 방향으로 dist(m, + = 오른쪽) 떨어진 곡선.

    옆(x)으로만 밀면 곡선에서 차로 폭이 실제보다 좁게 계산돼 바깥 선 쪽으로 붙게 된다.
    """
    ys = np.linspace(y_lo - 0.6, y_hi + 0.6, 40)
    slope = 2 * poly[0] * ys + poly[1]
    n = np.sqrt(1.0 + slope ** 2)
    x2, y2 = np.polyval(poly, ys) + dist / n, ys - dist * slope / n
    keep = (y2 >= y_lo - 0.1) & (y2 <= y_hi + 0.1)
    if np.count_nonzero(keep) < 3:
        return np.asarray(poly, float) + np.array([0, 0, dist])
    return np.polyfit(y2[keep], x2[keep], 2)


class LaneDetector:
    def __init__(self, birdeye, params=None):
        self.be = birdeye
        self.p = params or LaneParams()
        self.prev_poly = None    # 이전 프레임의 중심 곡선. 있으면 새로 찾지 않고 이 곡선을 따라감
        self.lost = 0            # 연속으로 못 따라간 프레임 수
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
            # 상한이 없으면 횡단보도처럼 아주 밝은 것이 보일 때 옆의 흐린 실선이 지워짐
            th = int(np.clip(np.percentile(vals, 98) * 0.5, th, max(th, self.p.max_contrast)))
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
        """시작점에서 선이 뻗은 방향을 따라 창을 옮겨 가며 픽셀을 모음.

        창을 똑바로 위로만 옮기면 급한 곡선에서 선이 창 옆으로 빠져나가므로 진행 방향을 함께 갱신한다.
        """
        be, p = self.be, self.p
        h, w = binary.shape
        step = h / p.n_windows
        margin = p.window_margin / be.res
        nz_v, nz_u = binary.nonzero()
        ang = 0.0                                              # 0 = 앞, + = 오른쪽
        u, v = float(u_start), float(h)
        used = np.zeros(len(nz_u), bool)
        misses = 0
        for i in range(2 * p.n_windows):
            su, sv = np.sin(ang), -np.cos(ang)                 # 진행 방향 단위벡터(픽셀)
            du, dv = nz_u - u, nz_v - v
            along, side = du * su + dv * sv, -du * sv + dv * su
            sel = (along >= 0) & (along < step) & (np.abs(side) < margin)
            if np.count_nonzero(sel) >= p.min_pix:
                used |= sel
                off = float(np.mean(side[sel]))
                k = 0.0
                if np.ptp(along[sel]) > 0.5 * step:            # 창 안에서 선이 기운 정도
                    k = float(np.polyfit(along[sel], side[sel], 1)[0])
                mid = float(np.mean(along[sel]))
                adv, lat = step, off + k * (step - mid)
                turn = float(np.clip(np.arctan(k), -0.35, 0.35))
                misses = 0
            else:
                adv, lat, turn = step, 0.0, 0.0
                misses += 1
                if misses > 3:      # 점선 빈칸(약 50cm)은 건너뛰되, 오래 끊기면 중단
                    break
            u, v = u + adv * su - lat * sv, v + adv * sv + lat * su
            ang = float(np.clip(ang + turn, -1.3, 1.3))
            if not (0 <= u < w and v > 0):
                break
        n = int(np.count_nonzero(used))
        if n == 0:
            return None, 0
        xs, ys = be.bev_to_ground(nz_u[used], nz_v[used])
        if ys.max() - ys.min() < p.min_span:
            return None, n
        return _fit(ys, xs), n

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

    def _is_crosswalk(self, binary):
        """세로로 긴 줄무늬가 일정한 간격(약 25cm)으로 4개 이상 이어질 때만 횡단보도로 봄.

        트랙 밖 풀·나무 무늬나 휘어진 차선은 짧거나 간격이 들쭉날쭉해서 걸러진다.
        """
        res = self.be.res
        hist = np.sum(binary > 0, axis=0)
        col = np.convolve(hist, np.ones(5) / 5, mode='same') >= 0.40 / res       # 세로 길이 40cm 이상인 열
        edges = np.flatnonzero(np.diff(np.concatenate(([0], col.astype(np.int8), [0]))))
        mids = [(a + b) / 2 * res for a, b in zip(edges[::2], edges[1::2]) if (b - a) * res <= 0.18]
        run = 1
        for gap in np.diff(mids):
            run = run + 1 if 0.18 <= gap <= 0.34 else 1
            if run >= 4:
                return True
        return False

    def _thin_only(self, binary):
        """차선(5cm)보다 두꺼운 흰 덩어리(횡단보도 띠, 정지선, 길 밖 무늬)를 지움."""
        k = max(3, int(round(1.6 * self.p.line_width / self.be.res)))
        disk = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        thick = cv2.morphologyEx(binary, cv2.MORPH_OPEN, disk)
        return cv2.subtract(binary, cv2.dilate(thick, np.ones((5, 5), np.uint8)))

    def _follow(self, binary, margin):
        """직전 중심선 근처에서 맞춘 뒤, 그 결과를 기준으로 한 번 더 맞춤(먼 쪽이 따라오게)."""
        est = self._follow_once(binary, self.prev_poly, margin)
        if est is None:
            return None
        y = self.be.y_min + 0.2
        if abs(est.center_x(y) - np.polyval(self.prev_poly, y)) > margin + 0.02:
            return None
        return self._follow_once(binary, est.center_poly, margin) or est

    def _follow_once(self, binary, prev, margin):
        """기준 중심선에서 차로 폭으로 정해진 위치의 흰 점만 모아 중심선을 갱신.

        매번 새로 찾지 않으므로 점선 빈칸, 횡단보도, 옆 차로 선에 흔들리지 않는다. 못 찾으면 None.
        margin: 직전 위치에서 벗어나도 되는 거리(m).
        """
        be, p = self.be, self.p
        v, u = binary.nonzero()
        if len(v) < p.min_pix:
            return None
        if len(v) > 4000:
            pick = np.linspace(0, len(v) - 1, 4000).astype(int)
            v, u = v[pick], u[pick]
        xs, ys = be.bev_to_ground(u, v)
        cy = np.arange(be.y_min - 1.0, be.y_max + 1.0, 0.05)
        cx = np.polyval(prev, cy)
        n = np.sqrt(1.0 + (2 * prev[0] * cy + prev[1]) ** 2)
        nx, ny = 1.0 / n, -(2 * prev[0] * cy + prev[1]) / n              # 중심선의 오른쪽 수직 방향
        i = np.argmin((xs[:, None] - cx) ** 2 + (ys[:, None] - cy) ** 2, axis=1)
        side = (xs - cx[i]) * nx[i] + (ys - cy[i]) * ny[i]
        half = p.line_spacing / 2
        px, py, seen = [], [], []
        # 우리 차로의 두 선과, 한 차로 더 바깥의 선(±3배). 점선이 안 보여도 반대편 실선으로 위치를 고정
        for s in (-half, half, -3 * half, 3 * half):
            sel = np.abs(side - s) < margin
            if np.count_nonzero(sel) < p.min_pix:
                continue
            hist, edges = np.histogram(side[sel], bins=max(3, int(2 * margin / 0.03)), range=(s - margin, s + margin))
            peak = (edges[np.argmax(hist)] + edges[np.argmax(hist) + 1]) / 2
            sel &= np.abs(side - peak) < 0.08                            # 가장 많이 모인 선 하나만
            if np.count_nonzero(sel) < p.min_pix or np.ptp(ys[sel]) + np.ptp(xs[sel]) < p.min_span:
                continue
            px.append(xs[sel] - s * nx[i[sel]])                          # 선을 중심으로 옮김
            py.append(ys[sel] - s * ny[i[sel]])
            seen.append(s)
        if not seen:
            return None

        def fit(x, y):
            # 짧은 구간만 보일 때 곡선이 멋대로 휘지 않도록 직전 곡선을 약하게(약 5%) 섞음
            gy = np.linspace(be.y_min, be.y_max, 20)
            w = np.concatenate((np.ones(len(x)), np.full(20, np.sqrt(0.05 * len(x) / 20))))
            return np.polyfit(np.concatenate((y, gy)), np.concatenate((x, np.polyval(prev, gy))), 2, w=w)

        # 점이 많은 선(보통 실선)이 기준. 나머지는 그 곡선과 맞을 때만 함께 씀(길 밖 무늬 거르기)
        order = sorted(range(len(seen)), key=lambda k: -len(px[k]))
        use = [order[0]]
        poly = fit(px[order[0]], py[order[0]])
        for k in order[1:]:
            slope = 2 * poly[0] * py[k] + poly[1]
            gap = np.abs(px[k] - np.polyval(poly, py[k])) / np.sqrt(1 + slope ** 2)
            if np.median(gap) < 0.08:
                use.append(k)
                poly = fit(np.concatenate([px[j] for j in use]), np.concatenate([py[j] for j in use]))
        seen = [seen[k] for k in use]
        yy = np.linspace(be.y_min, be.y_min + 1.0, 5)
        curv = np.abs(2 * poly[0]) / (1 + (2 * poly[0] * yy + poly[1]) ** 2) ** 1.5
        if np.median(curv) > 1 / p.min_radius:             # 트랙에 없는 급한 곡선 = 잘못 잡은 것
            return None
        est = LaneEstimate(ok=True, confidence=1.0 if len(seen) >= 2 else 0.6, center_poly=poly,
                           y_lo=be.y_min, y_hi=be.y_max, source='lines')
        for s in seen:
            line = offset_poly(poly, s, be.y_min, be.y_max)
            if s == -half:
                est.left_poly = line
            elif s == half:
                est.right_poly = line
        return est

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
        # 횡단보도: 10cm 띠가 촘촘히 여러 개 → 새 선을 찾지 않고 직전 위치의 선만 좁게 따라감
        self.crosswalk = self._is_crosswalk(binary)
        if self.prev_poly is not None:
            est = self._follow(self._thin_only(binary), 0.07 if self.crosswalk else p.window_margin)
            self.lost = 0 if est is not None else self.lost + 1
            if est is not None:
                self.prev_poly = est.center_poly
            elif self.lost > p.max_lost:
                self.prev_poly = None                  # 오래 놓쳤으면 처음부터 다시 찾음
            if est is not None or self.prev_poly is not None:
                est = est or LaneEstimate(source='lost', y_lo=self.be.y_min, y_hi=self.be.y_max)
                self.debug = self._draw(bev, binary, est)
                return est
        if self.crosswalk:
            est = LaneEstimate(source='crosswalk', y_lo=self.be.y_min, y_hi=self.be.y_max)
            self.debug = self._draw(bev, binary, est)
            return est

        # 처음 찾기: 차 앞 가까운 곳의 봉우리에서 시작
        hist = np.sum(binary[binary.shape[0] * 2 // 3:, :] > 0, axis=0)
        half = p.line_spacing / 2
        exp_l, exp_r = -half, half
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
        y0 = self.be.y_min + 0.05
        lp, nl = self._track(binary, ul) if ul is not None else (None, 0)
        rp, nr = self._track(binary, ur) if ur is not None else (None, 0)
        if lp is None and rp is None:              # 둘 다 실패 → 봉우리 짝으로 한 번 더
            self._hist_cache = hist
            fl, fr = self._fallback_bases(self._peaks(hist))
            if (fl, fr) != (ul, ur):
                lp, nl = self._track(binary, fl) if fl is not None else (None, 0)
                rp, nr = self._track(binary, fr) if fr is not None else (None, 0)

        if lp is not None and rp is not None:
            width = np.polyval(rp, y0) - np.polyval(lp, y0)
            if abs(width - p.line_spacing) > p.width_tol:
                if nl >= nr:
                    rp = None
                else:
                    lp = None

        est = LaneEstimate(source='lines', y_lo=self.be.y_min, y_hi=self.be.y_max)
        if lp is not None and rp is not None:
            est.center_poly = (offset_poly(lp, half, est.y_lo, est.y_hi) + offset_poly(rp, -half, est.y_lo, est.y_hi)) / 2
            est.confidence = 1.0
        elif rp is not None:
            est.center_poly = offset_poly(rp, -half, est.y_lo, est.y_hi)
            est.confidence = 0.6
        elif lp is not None:
            est.center_poly = offset_poly(lp, half, est.y_lo, est.y_hi)
            est.confidence = 0.6
        est.ok = est.confidence > 0
        est.left_poly, est.right_poly = lp, rp

        self.prev_poly = est.center_poly if est.ok else None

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
