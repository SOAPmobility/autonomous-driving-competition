"""교육용 레포의 Gazebo 트랙을 우리 차 기준으로 쓰기 위한 변환.

교육용 시뮬레이터는 트랙과 차가 모두 실제 대회장의 약 3.3배 크기다. 차만 바꾸지 않고
시뮬레이터에서 나온 길이를 3.3으로 나눠서, 우리 모듈은 실제 대회장과 같은 미터 단위로 동작한다.
"""
import math
import re

import numpy as np

SCALE = 3.3                      # 시뮬레이터 길이 / 실제 길이. 두 차로 폭 6.0m / 실제 1.80m
MAX_STEER = 0.6458               # 시뮬레이터 차의 최대 바퀴 각도(rad)
# 시뮬레이터 차(prius_hybrid) 치수, 시뮬레이터 m
WHEELBASE, FRONT, REAR, HALF_WIDTH, HALF_TRACK = 2.86, 2.24, 2.31, 0.90, 0.80
FRONT_AXLE, REAR_AXLE = 1.41, -1.45      # 모델 원점에서 앞쪽(+)
CAM_FORWARD, CAM_HEIGHT, CAM_PITCH, CAM_HFOV = -0.319, 2.05, 0.1, 1.0856
# 바닥 그림: 51 x 33 모델이 아니라 track.world 안의 53.83 x 40.473 평면이 실제로 보임
GROUND_LONG, GROUND_SHORT = 53.83, 40.473


def project(ground_right, ground_ahead, width=640, height=480, pitch=CAM_PITCH, cam_height=CAM_HEIGHT):
    """바닥 점(실제 m, 앞범퍼 기준) -> 앞 카메라 영상 픽셀."""
    f = width / 2 / math.tan(CAM_HFOV / 2)
    x = ground_right * SCALE
    z = ground_ahead * SCALE + FRONT - CAM_FORWARD
    depth = z * math.cos(pitch) + cam_height * math.sin(pitch)
    down = cam_height * math.cos(pitch) - z * math.sin(pitch)
    return width / 2 + f * x / depth, height / 2 + f * down / depth


def bev_params(near, far, half=0.45, **kw):
    """실차에서 calib_birdeye 로 찍는 점 4개를 계산으로 만든다."""
    ground = [(-half, near), (half, near), (half, far), (-half, far)]
    image = [project(x, y, **kw) for x, y in ground]
    return [float(v) for p in image for v in p], [float(v) for p in ground for v in p]


def patch_vehicle(sdf, pitch, cam_height):
    """교육용 차 모델을 우리 배치에 맞게 고친 사본을 만든다(원본 파일은 그대로 둠).

    - 라이다: 원본은 차 뒤에 있어서 앞범퍼 아래로 옮기고 앞을 보게 함
    - 차선 카메라: 높이와 각도를 우리가 정한 값으로
    - 후방 카메라: 쓰지 않으므로 꺼서 느려지지 않게 함
    """
    out, n = re.subn(r'<pose>8e-06 2\.60856 0\.829644 0 -0 0</pose>',
                     f'<pose>0 {-(FRONT + 0.10):.3f} 0.60 0 0 -1.5708</pose>', sdf, count=1)
    out, m = re.subn(r'<pose>-0\.00031 0\.318688 2\.04993 0 0\.1 -1\.57</pose>',
                     f'<pose>0 0.319 {cam_height} 0 {pitch} -1.5708</pose>', out, count=1)
    out, q = re.subn(r'<remapping>~/out:=scan</remapping>', '<remapping>~/out:=/sim/scan</remapping>', out, count=1)
    out, k = re.subn(r"<sensor name='rear_camera' type='camera'>.*?</sensor>", '', out, count=1, flags=re.S)
    if not (n and m and q and k):
        raise ValueError('교육용 차 모델의 형식이 바뀌었습니다. patch_vehicle 을 고쳐야 합니다')
    return out


class Track:
    """트랙 그림에서 도로 안팎을 읽어 바퀴가 어디 있는지 판정한다."""

    def __init__(self, texture_bgr):
        import cv2
        img = texture_bgr.astype(int)
        self.h, self.w = img.shape[:2]
        self.res = GROUND_LONG / self.w                   # 시뮬레이터 m / 픽셀
        b, g, r = img[..., 0], img[..., 1], img[..., 2]
        dark = ((img.max(axis=2) < 100) & (abs(g - r) < 25)).astype(np.uint8)
        # 도로 = 어두운 영역. 안의 흰 선은 메우고, 가장 큰 덩어리만 남김
        road = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        n, lab, stat, _ = cv2.connectedComponentsWithStats(road)
        road = (lab == 1 + int(np.argmax(stat[1:, cv2.CC_STAT_AREA]))).astype(np.uint8)
        n, lab, stat, _ = cv2.connectedComponentsWithStats(1 - road)
        corner = lab[0, 0]
        areas = [(stat[i, cv2.CC_STAT_AREA], i) for i in range(n) if i != corner and not road[lab == i].any()]
        inside = max(areas)[1]
        for i in range(n):                                 # 횡단보도 줄무늬처럼 도로 안에 남은 구멍을 메움
            if i not in (corner, inside):
                road[lab == i] = 1
        # 이탈은 바깥 실선을 '넘어갔을 때'라서(3.1.5) 실선 폭만큼 도로를 넓힘
        k = 2 * int(round(0.05 * SCALE / self.res)) + 1
        wide = cv2.dilate(road, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
        lab = np.where(wide > 0, -1, lab)
        self.d_out = cv2.distanceTransform((lab != corner).astype(np.uint8), cv2.DIST_L2, 5) * self.res
        self.d_in = cv2.distanceTransform((lab != inside).astype(np.uint8), cv2.DIST_L2, 5) * self.res

    def pixel(self, x, y):
        """Gazebo 좌표 -> 그림 픽셀(가로, 세로). 트랙 평면이 90도 돌아가 있음."""
        return y / self.res + self.w / 2, x / (GROUND_SHORT / self.h) + self.h / 2

    def lateral(self, x, y):
        """(바깥 경계까지, 안쪽 경계까지) 거리. 시뮬레이터 m, 도로 밖이면 한쪽이 0."""
        u, v = self.pixel(x, y)
        u, v = min(self.w - 1, max(0, int(round(u)))), min(self.h - 1, max(0, int(round(v))))
        return float(self.d_out[v, u]), float(self.d_in[v, u])


    def world(self, u, v):
        return (v - self.h / 2) * (GROUND_SHORT / self.h), (u - self.w / 2) * self.res

    def lane_pose(self, u, v, lane, search=60):
        """그림에서 (u, v) 근처의 차로 중심점과 진행 방향(반시계 주행)을 (x, y, yaw) 로."""
        want = 0.25 if lane == 2 else 0.75
        best = None
        for b in range(max(1, int(v) - search), min(self.h - 1, int(v) + search)):
            for a in range(max(1, int(u) - search), min(self.w - 1, int(u) + search)):
                o, i = self.d_out[b, a], self.d_in[b, a]
                if o <= 0 or i <= 0 or abs(o / (o + i) - want) > 0.01:
                    continue
                d = (a - u) ** 2 + (b - v) ** 2
                if best is None or d < best[0]:
                    best = (d, a, b)
        if best is None:
            raise ValueError(f'({u}, {v}) 근처에 차로가 없습니다')
        _, a, b = best
        k = 6                                              # 바깥쪽을 오른쪽에 두고 달리는 방향
        gx = (self.d_out[min(self.h - 1, b + k), a] - self.d_out[max(0, b - k), a])       # x 방향 기울기(안쪽을 가리킴)
        gy = (self.d_out[b, min(self.w - 1, a + k)] - self.d_out[b, max(0, a - k)])
        x, y = self.world(a, b)
        return x, y, math.atan2(gy, gx) - math.pi / 2


# 장애물 배치(규정집 4.4.2 그림에서 읽은 대략 위치, track.png 픽셀) : (가로, 세로, 차로)
LAYOUTS = {
    'none': [],
    'A': [(1035, 201, 2), (591, 243, 1), (232, 105, 2)],
    'B': [(998, 250, 1), (614, 172, 2), (263, 163, 1)],
}
START = {'T1': (92, 387, 2), 'M1': (850, 770, 2)}          # 출발 위치: 토너먼트 T1, 미션 1 M1 직전


def make_world(world_sdf, vehicle_sdf, start, obstacles):
    """교육용 track.world 에 우리 차와 장애물을 넣은 사본. 위성 카메라와 GUI 플러그인은 뺀다."""
    out = re.sub(r"<model name='top_camera'>.*?</model>", '', world_sdf, count=1, flags=re.S)
    out = re.sub(r"<plugin name='keyboard'[^>]*/>", '', out)
    body = re.search(r'<model name=.*</model>', vehicle_sdf, re.S).group(0)
    x, y, yaw = start
    ego = re.sub(r"<model name=['\"][^'\"]*['\"]>",
                 f"<model name='ego_vehicle'><pose>{x:.3f} {y:.3f} 0.0116 0 0 {yaw + math.pi / 2:.4f}</pose>", body, count=1)
    extra = '<plugin name="sim_state" filename="libgazebo_ros_state.so"><ros><namespace>/sim</namespace></ros>' \
            '<update_rate>30</update_rate></plugin>' + ego
    for n, (ox, oy, oyaw) in enumerate(obstacles):
        extra += f'<include><name>obstacle{n + 1}</name><uri>model://hatchback_blue</uri>' \
                 f'<pose>{ox:.3f} {oy:.3f} 0 0 0 {oyaw:.4f}</pose></include>'      # 이 모델은 +x 가 앞
    return out.replace('</world>', extra + '</world>')


def wheels(x, y, yaw):
    """네 바퀴 접지점(Gazebo 좌표). yaw = 차 앞쪽 방향."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a in (FRONT_AXLE, REAR_AXLE) for b in (HALF_TRACK, -HALF_TRACK)]
