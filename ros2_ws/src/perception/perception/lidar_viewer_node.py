"""라이다 처리 결과 확인 화면 (테스트용, 주행 명령은 내지 않음).

입력
- /scan (sensor_msgs/LaserScan)                    : 원본 점군
- perception/obstacles (std_msgs/Float32MultiArray): lidar_obstacle_node 의 실제 출력
- planning/state, planning/target_lane            : 판단 노드가 켜져 있으면 회피 방향·선 종류·목표 차로
화면
- 왼쪽: 위에서 본 그림 (위 = 차 정면). 점 색 = 처리 노드가 분류하는 구역
- 오른쪽: 각 노드가 발행한 값 그대로 (화면에서 다시 판단하지 않음)
설정값은 실행 중인 lidar_obstacle_node 의 파라미터를 읽어 온다.

키: + / - 확대·축소, q 또는 ESC 종료
"""
from dataclasses import fields
import time

import cv2
import numpy as np
import rclpy
from PIL import Image, ImageDraw, ImageFont
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, String

from .core.obstacles import (
    ObstacleParams, Z_IGNORED, Z_LEFT, Z_OTHER, Z_PATH, Z_RIGHT, process_scan,
)
from .rosutil import SENSOR_QOS, declare_all

WINDOW = 'CLE53 LiDAR'
SIZE = 800          # 점군 그림 한 변 (px)
PANEL = 380         # 오른쪽 정보창 폭 (px)

# 색은 모두 RGB (표시 직전에 BGR 로 변환)
BG = (18, 20, 24)
GRID = (55, 60, 68)
TEXT = (230, 230, 230)
DIM = (150, 155, 165)
FRONT = (255, 190, 60)
LEFT = (90, 190, 255)
RIGHT = (200, 140, 255)
IGNORED = (95, 100, 110)
RED = (255, 80, 80)
GREEN = (90, 220, 130)

PARAM_NAMES = [f.name for f in fields(ObstacleParams)]
OTHER = (150, 155, 165)
ZONE_COLOR = {Z_IGNORED: IGNORED, Z_OTHER: OTHER, Z_PATH: FRONT, Z_LEFT: LEFT, Z_RIGHT: RIGHT}

LINE_NAME = {'0': '모름', '1': '실선', '2': '점선'}
STATE_TEXT = {
    'LANE': ('차선 주행', GREEN),
    'AVOID_RIGHT': ('오른쪽으로 회피', FRONT),
    'AVOID_LEFT': ('왼쪽으로 회피', FRONT),
    'BLOCKED': ('정지: 갈 차로 없음', RED),
    'LIDAR_STOP': ('긴급정지', RED),
    'LIDAR_LOST': ('정지: 라이다 끊김', RED),
    'TRAFFIC_STOP': ('신호 정지', RED),
    'OFF': ('대기 중', DIM),
    'OFF_RIGHT': ('대기 (켜면 오른쪽)', FRONT),
    'OFF_LEFT': ('대기 (켜면 왼쪽)', FRONT),
    'OFF_BLOCKED': ('대기 (켜면 정지)', RED),
}


def load_font(size):
    for path in ('/usr/share/fonts/truetype/nanum/NanumGothic.ttf',
                 '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    raise RuntimeError('한글 폰트가 없습니다: sudo apt install fonts-nanum')


class LidarViewerNode(Node):
    def __init__(self):
        super().__init__('lidar_viewer_node')
        get = declare_all(self, {
            'scan_topic': '/scan',
            'obstacle_node': 'lidar_obstacle_node',
            'view_range_m': 3.0,
            'timeout_s': 0.5,
        })
        self.view_range = float(get('view_range_m'))
        self.timeout = float(get('timeout_s'))

        self.scan = None
        self.scan_times = []
        self.obs = None
        self.obs_t = 0.0
        self.cfg = None
        self.state = None
        self.state_t = 0.0
        self.path = None
        self.path_t = 0.0
        self.future = None

        self.font = load_font(18)
        self.font_big = load_font(30)

        self.create_subscription(LaserScan, get('scan_topic'), self.on_scan, SENSOR_QOS)
        self.create_subscription(Float32MultiArray, 'perception/obstacles', self.on_obstacles, 10)
        self.create_subscription(String, 'planning/state', self.on_state, 10)
        self.create_subscription(Float32MultiArray, 'planning/target_lane', self.on_path, 10)
        self.cli = self.create_client(GetParameters, f'{get("obstacle_node")}/get_parameters')
        self.create_timer(1.0, self.request_params)

    def on_scan(self, msg):
        self.scan = msg
        now = time.monotonic()
        self.scan_times = [t for t in self.scan_times if now - t < 2.0] + [now]

    def on_obstacles(self, msg):
        if len(msg.data) >= 7:
            self.obs = list(msg.data[:7])
            self.obs_t = time.monotonic()

    def on_state(self, msg):
        parts = msg.data.split('|')
        if len(parts) == 3:
            self.state = parts
            self.state_t = time.monotonic()

    def on_path(self, msg):
        if len(msg.data) >= 3:
            self.path = list(msg.data[:3])
            self.path_t = time.monotonic()

    def request_params(self):
        """1초마다 다시 읽어, 처리 노드를 다른 설정으로 재시작해도 화면이 따라가게 한다."""
        if self.future is not None and not self.future.done() and self.cli.service_is_ready():
            return
        if self.cli.service_is_ready():
            self.future = self.cli.call_async(GetParameters.Request(names=PARAM_NAMES))
            self.future.add_done_callback(self.on_params)

    def on_params(self, future):
        res = future.result()
        if res is not None and len(res.values) == len(PARAM_NAMES):
            vals = {n: parameter_value_to_python(v) for n, v in zip(PARAM_NAMES, res.values)}
            if all(v is not None for v in vals.values()):
                self.cfg = ObstacleParams(**vals)

    # ───────── 그리기 ─────────
    def render(self):
        img = np.full((SIZE, SIZE + PANEL, 3), BG, np.uint8)
        c0 = SIZE // 2
        ppm = (SIZE / 2 - 20) / self.view_range     # 1m 당 픽셀 (가로·세로 같음)
        cfg = self.cfg or ObstacleParams()
        now = time.monotonic()
        path = self.path if now - self.path_t < self.timeout else None

        def px(x, y):
            """차 좌표(m, 원점 = 앞범퍼) -> 화면. 라이다가 그림 가운데."""
            return (np.round(c0 + np.asarray(x) * ppm).astype(int),
                    np.round(c0 - (np.asarray(y) - cfg.lidar_y_m) * ppm).astype(int))

        def curve(lat, y_lo, y_hi, color, width=1):
            ys = np.linspace(y_lo, y_hi, 30)
            cx = np.polyval(path, np.clip(ys, 0, cfg.side_ahead_m)) if path else 0.0
            pts = np.stack(px(cx + lat * np.ones_like(ys), ys), 1).reshape(-1, 1, 2)
            cv2.polylines(img, [pts.astype(np.int32)], False, color, width, cv2.LINE_AA)

        step = 0.5 if self.view_range <= 3 else 1.0
        rings = np.arange(step, self.view_range + 1e-6, step)
        for m in rings:
            cv2.circle(img, (c0, c0), int(m * ppm), GRID, 1, cv2.LINE_AA)
        # 가정한 차로 경계(회색)와 내 차로 검사 폭(노랑), 긴급정지 호(빨강)
        half = cfg.lane_width_m / 2
        for lat in (-3 * half, -half, half, 3 * half):
            curve(lat, -cfg.side_back_m, cfg.side_ahead_m, (105, 112, 124))
        for lat in (-cfg.path_half_width_m, cfg.path_half_width_m):
            curve(lat, 0.0, cfg.side_ahead_m, FRONT)
        fh = cfg.front_half_angle_deg
        cv2.ellipse(img, (c0, c0), (int(cfg.stop_dist_m * ppm),) * 2, -90, -fh, fh, RED, 2, cv2.LINE_AA)

        scan_live = bool(self.scan_times) and now - self.scan_times[-1] < self.timeout
        n_valid = n_total = 0
        if scan_live:
            n_total = len(self.scan.ranges)
            o = process_scan(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
                             self.scan.range_min, self.scan.range_max, cfg, path)
            n_valid = len(o.xy)
            us, vs = px(o.xy[:, 0], o.xy[:, 1])
            # 이웃한 점이 가까우면 선으로 이어 물체 윤곽이 보이게 한다
            near = np.hypot(*np.diff(o.xy, axis=0).T) < 0.10
            for i in np.flatnonzero(near):
                cv2.line(img, (int(us[i]), int(vs[i])), (int(us[i + 1]), int(vs[i + 1])),
                         ZONE_COLOR[int(o.zone[i])], 2, cv2.LINE_AA)
            for u, v, z in zip(us, vs, o.zone):
                cv2.circle(img, (int(u), int(v)), 2, ZONE_COLOR[int(z)], -1)

        # 라이다 위치 (삼각형 끝 = 정면)
        cv2.fillPoly(img, [np.array([[c0, c0 - 12], [c0 - 8, c0 + 8], [c0 + 8, c0 + 8]])], TEXT)
        img[:, SIZE:] = (28, 31, 37)

        pil = Image.fromarray(img)
        d = ImageDraw.Draw(pil)
        for m in rings:
            d.text((c0 + 4, c0 + int(m * ppm) - 20), f'{m:g}m', font=self.font, fill=DIM)
        d.text((c0 - 18, 2), '정면', font=self.font, fill=TEXT)
        self.draw_panel(d, now, scan_live, n_valid, n_total)
        return cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)

    def draw_panel(self, d, now, scan_live, n_valid, n_total):
        x, y = SIZE + 24, 24

        def line(text, color=TEXT, font=None, gap=30):
            nonlocal y
            d.text((x, y), text, font=font or self.font, fill=color)
            y += gap

        line('라이다 입력 /scan', DIM)
        if scan_live:
            ts = self.scan_times
            hz = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 else 0.0
            line(f'수신 중  {hz:.1f} Hz', GREEN)
            line(f'유효 점 {n_valid} / {n_total}', gap=44)
        else:
            line('수신 안 됨: 드라이버·USB 확인', RED, gap=74)

        line('라이다 처리 결과', DIM)
        if self.obs is None or now - self.obs_t > self.timeout:
            line('수신 안 됨: lidar_obstacle_node 확인', RED)
        else:
            front, _, _, emergency, path, left_blocked, right_blocked = self.obs
            far = self.cfg.max_range_m if self.cfg else 6.0
            line('내 차로 앞  ' + (f'{path:.2f} m' if path < far else '비어 있음'), FRONT)
            line('왼쪽 차로  ' + ('막힘' if left_blocked > 0.5 else '비어 있음'), LEFT)
            line('오른쪽 차로  ' + ('막힘' if right_blocked > 0.5 else '비어 있음'), RIGHT)
            line(f'정면 최소  {front:.2f} m' + ('  긴급정지' if emergency > 0.5 else ''),
                 RED if emergency > 0.5 else TEXT)

        y = 320
        line('주행 판단', DIM)
        if self.state is None or now - self.state_t > self.timeout:
            line('판단 노드 꺼짐 (라이다만 시험 중)', DIM)
        else:
            tag, lt, rt = self.state
            text, color = STATE_TEXT.get(tag, (tag, TEXT))
            line(text, color, self.font_big, 50)
            line(f'왼쪽 선  {LINE_NAME.get(lt, lt)}')
            line(f'오른쪽 선  {LINE_NAME.get(rt, rt)}')

        y = 540
        line('그림 설명', DIM)
        if self.cfg:
            line(f'빨간 호: {self.cfg.stop_dist_m:.2f} m 긴급정지', RED)
            line('노란 선: 내 차로 검사 폭', FRONT)
            line('어두운 점: 판단에서 제외', DIM)
            line(f'정면 보정각 {self.cfg.angle_offset_deg:.0f}°', DIM)
        else:
            line('처리 노드 설정을 읽는 중', DIM)
        y = SIZE - 44
        line('+ / - 확대·축소    q 종료', DIM)


def main():
    rclpy.init()
    node = LidarViewerNode()
    # KEEPRATIO: 창 크기를 바꿔도 가로·세로 비율이 유지되어 거리·각도가 왜곡되지 않는다
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | cv2.WINDOW_GUI_NORMAL)
    cv2.resizeWindow(WINDOW, SIZE + PANEL, SIZE)
    next_draw = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() < next_draw:
                continue
            next_draw = time.monotonic() + 1 / 15
            cv2.imshow(WINDOW, node.render())
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord('+'), ord('=')):
                node.view_range = max(1.0, node.view_range - 0.5)
            elif key == ord('-'):
                node.view_range = min(12.0, node.view_range + 0.5)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
