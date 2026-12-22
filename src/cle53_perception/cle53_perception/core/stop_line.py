"""위에서 본 영상(BEV)에서 가로 정지선까지의 거리를 잰다.

정지선은 차로를 가로지르는 10cm 띠. 횡단보도 줄무늬는 세로라서 가로로는 절반만 흰색이므로 구분된다.
"""
import cv2
import numpy as np


def find_stop_line(bev_gray, valid, x_min, y_max, res, half_width=0.30, min_fill=0.8,
                   thick=(0.05, 0.20), min_contrast=35):
    """반환: 앞범퍼에서 가장 가까운 정지선까지 거리(m). 없으면 None."""
    k = int(round(0.25 / res)) | 1        # 세로 25cm 보다 얇은 밝은 띠만 남김
    top = cv2.morphologyEx(bev_gray, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (1, k)))
    lo, hi = int((-half_width - x_min) / res), int((half_width - x_min) / res)
    band = (top[:, lo:hi] >= min_contrast) & (valid[:, lo:hi] > 0)
    rows = band.mean(axis=1) >= min_fill
    edges = np.flatnonzero(np.diff(np.concatenate(([0], rows.astype(np.int8), [0]))))
    for a, b in reversed(list(zip(edges[::2], edges[1::2]))):     # 아래(가까운 쪽)부터
        if thick[0] <= (b - a) * res <= thick[1]:
            return float(y_max - b * res)
    return None
