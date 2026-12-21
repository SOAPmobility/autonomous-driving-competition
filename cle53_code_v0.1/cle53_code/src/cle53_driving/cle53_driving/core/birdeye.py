"""카메라 영상 <-> 바닥 좌표(미터) <-> 위에서 내려다본 영상(BEV) 변환.

좌표 약속
- 바닥 좌표: x = 오른쪽(+), y = 앞쪽(+), 단위 m, 원점 = 앞범퍼 가운데 바로 아래 바닥
- BEV 영상: 1픽셀 = res 미터. 왼쪽 위가 (x_min, y_max), 아래로 갈수록 차에 가까워짐
"""
import numpy as np
import cv2


class BirdEye:
    def __init__(self, image_pts, ground_pts, x_min=-1.5, x_max=1.5,
                 y_min=0.3, y_max=2.5, res=0.01):
        img = np.asarray(image_pts, dtype=np.float32).reshape(-1, 2)
        gnd = np.asarray(ground_pts, dtype=np.float32).reshape(-1, 2)
        if len(img) < 4 or len(img) != len(gnd):
            raise ValueError('image_pts와 ground_pts는 같은 개수(4개 이상)여야 합니다')
        self.H_img2gnd, _ = cv2.findHomography(img, gnd)
        if self.H_img2gnd is None:
            raise ValueError('호모그래피 계산 실패: 점 4개가 한 줄에 놓이지 않게 다시 찍으세요')
        self.x_min, self.x_max = float(x_min), float(x_max)
        self.y_min, self.y_max = float(y_min), float(y_max)
        self.res = float(res)
        self.width = int(round((self.x_max - self.x_min) / self.res))
        self.height = int(round((self.y_max - self.y_min) / self.res))
        # 바닥(m) -> BEV 픽셀
        self.M_gnd2bev = np.array([[1.0 / self.res, 0.0, -self.x_min / self.res],
                                   [0.0, -1.0 / self.res, self.y_max / self.res],
                                   [0.0, 0.0, 1.0]])
        self.M_img2bev = self.M_gnd2bev @ self.H_img2gnd
        self._valid_cache = {}

    def warp(self, image, nearest=False):
        flags = cv2.INTER_NEAREST if nearest else cv2.INTER_LINEAR
        return cv2.warpPerspective(image, self.M_img2bev, (self.width, self.height), flags=flags)

    def valid_mask(self, image_shape):
        """원본 영상 안에 들어오는 BEV 영역(255) - 영상 밖에서 들어온 검은 테두리를 구분하는 용도."""
        key = tuple(image_shape[:2])
        if key not in self._valid_cache:
            ones = np.full(key, 255, np.uint8)
            m = self.warp(ones, nearest=True)
            self._valid_cache[key] = cv2.erode(m, np.ones((5, 5), np.uint8))
        return self._valid_cache[key]

    # 좌표 변환 -------------------------------------------------------------
    def bev_to_ground(self, u, v):
        u = np.asarray(u, dtype=float)
        v = np.asarray(v, dtype=float)
        return self.x_min + u * self.res, self.y_max - v * self.res

    def ground_to_bev(self, x, y):
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        return (x - self.x_min) / self.res, (self.y_max - y) / self.res

    def image_to_ground(self, pts):
        p = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(p, self.H_img2gnd).reshape(-1, 2)
