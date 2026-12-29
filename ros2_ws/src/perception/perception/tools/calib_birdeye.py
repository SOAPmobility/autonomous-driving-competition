"""위에서 본 시점(BEV) 보정 도구 - 바닥 기준점(POI) 4개를 골라 호모그래피를 구합니다. ROS 없이 실행됩니다.

준비: 차 앞 바닥에 테이프로 점 4개를 붙입니다(기본값).
  가까운 왼쪽 (-0.45, 0.6)   가까운 오른쪽 (0.45, 0.6)
  먼 오른쪽   ( 0.45, 1.6)   먼 왼쪽      (-0.45, 1.6)
  x = 차 가운데에서 오른쪽(+)으로 m, y = 앞범퍼에서 앞으로 m
  화면에 안 들어오면 다른 위치에 붙이고 실측한 좌표를 --ground 로 넘기세요(4개 이상, 둘레 순서대로).

실행:
  ros2 run perception calib_birdeye                      (기본 카메라 = /dev/cam_lane)
  ros2 run perception calib_birdeye --image 사진.jpg
  ros2 run perception calib_birdeye --ground="-0.3,0.4;0.3,0.4;0.3,1.0;-0.3,1.0"   (= 필수)

조작: 클릭 = 점 찍기, 점을 끌기 = 위치 조정(BEV 창이 바로 바뀜)
      스페이스 = 화면 정지/재생, u = 하나 취소, c = 모두 지우기, Enter = 결과 출력, q 또는 ESC = 종료
결과 yaml 두 줄을 bringup/config/params.yaml 에 붙여 넣으세요.

점 선택·끌기·실시간 미리보기는 OpenCV 공식 예제를 파이썬으로 옮기고 미터 좌표에 맞게 고친 것입니다(Apache-2.0).
  https://github.com/opencv/opencv/blob/4.x/samples/cpp/warpPerspective_demo.cpp
"""
import argparse
import numpy as np
import cv2

from ..core.birdeye import BirdEye

DEFAULT_GROUND = [(-0.45, 0.6), (0.45, 0.6), (0.45, 1.6), (-0.45, 1.6)]
WIN_SRC = 'POI'
WIN_BEV = 'bird eye (grid 50cm)'
FONT = cv2.FONT_HERSHEY_SIMPLEX


class PointPicker:
    """점을 순서대로 찍고, 찍은 점은 끌어서 옮긴다."""

    def __init__(self, count, grab_radius=12):
        self.count, self.grab_radius = count, grab_radius
        self.pts = []
        self.drag = None

    @property
    def complete(self):
        return len(self.pts) == self.count

    def on_mouse(self, event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN:
            dist = [np.hypot(px - x, py - y) for px, py in self.pts]
            if dist and min(dist) < self.grab_radius:
                self.drag = int(np.argmin(dist))
            elif not self.complete:
                self.pts.append((x, y))
                self.drag = len(self.pts) - 1
        elif event == cv2.EVENT_MOUSEMOVE and self.drag is not None:
            self.pts[self.drag] = (x, y)
        elif event == cv2.EVENT_LBUTTONUP:
            self.drag = None

    def undo(self):
        self.drag = None
        if self.pts:
            self.pts.pop()

    def clear(self):
        self.drag = None
        self.pts = []


class Source:
    """카메라(실시간) 또는 사진 한 장."""

    def __init__(self, args):
        self.cap, self.frozen = None, False
        if args.image:
            self.frame = cv2.imread(args.image)
            if self.frame is None:
                raise SystemExit(f'사진을 열 수 없음: {args.image}')
            return
        dev = int(args.device) if args.device.isdigit() else args.device
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        ok, self.frame = self.cap.read()
        if not ok:
            raise SystemExit(f'카메라 영상을 받을 수 없음: {args.device} (view_cameras 나 camera_node 가 쓰고 있으면 먼저 끄세요)')
        if self.frame.shape[:2] != (args.height, args.width):
            print(f'주의: 요청한 {args.width}x{args.height} 대신 {self.frame.shape[1]}x{self.frame.shape[0]} 로 열렸습니다')

    def read(self):
        if self.cap is not None and not self.frozen:
            ok, frame = self.cap.read()
            if ok:
                self.frame = frame
        return self.frame

    def release(self):
        if self.cap is not None:
            self.cap.release()


def solve(pts, ground):
    """점 배치가 잘못돼 풀 수 없으면 None."""
    try:
        be = BirdEye(pts, ground)
    except (ValueError, cv2.error):
        return None
    return be if np.isfinite(be.M_img2bev).all() and abs(np.linalg.det(be.H_img2gnd)) > 1e-12 else None


def draw_points(img, picker, ground, frozen):
    vis = img.copy()
    n = len(picker.pts)
    for i in range(n if picker.complete else n - 1):
        cv2.line(vis, picker.pts[i], picker.pts[(i + 1) % n], (0, 0, 255), 1, cv2.LINE_AA)
    for i, (x, y) in enumerate(picker.pts):
        gx, gy = ground[i]
        cv2.circle(vis, (x, y), 6, (0, 255, 0), 1, cv2.LINE_AA)
        cv2.circle(vis, (x, y), 1, (0, 0, 255), -1)
        cv2.putText(vis, f'{i + 1} ({gx:+.2f},{gy:.2f})', (x + 9, y - 7), FONT, 0.45, (0, 0, 255), 1, cv2.LINE_AA)
    if picker.complete:
        msg = 'drag to adjust   Enter = done   u = undo   c = clear'
    else:
        gx, gy = ground[n]
        msg = f'click #{n + 1}: x={gx:+.2f} y={gy:.2f} m   space = {"play" if frozen else "freeze"}'
    cv2.putText(vis, msg, (10, 22), FONT, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(vis, msg, (10, 22), FONT, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
    return vis


def draw_bev(img, be, ground):
    bev = be.warp(img)
    for x in np.arange(-1.5, 1.51, 0.5):
        u, _ = be.ground_to_bev(x, 0)
        cv2.line(bev, (int(u), 0), (int(u), bev.shape[0]), (80, 80, 80), 1)
    for y in np.arange(0.5, 2.51, 0.5):
        _, v = be.ground_to_bev(0, y)
        cv2.line(bev, (0, int(v)), (bev.shape[1], int(v)), (80, 80, 80), 1)
    for gx, gy in ground:
        u, v = be.ground_to_bev(gx, gy)
        cv2.circle(bev, (int(u), int(v)), 4, (0, 0, 255), -1)
    return bev


def visible_far(be, shape):
    """영상 맨 윗줄 가운데가 바닥 몇 m 앞인지. 지평선 위라서 바닥이 아니면 None."""
    h, w = shape[:2]
    top, bottom = np.array([w / 2, 0, 1.0]), np.array([w / 2, h - 1, 1.0])
    if (be.H_img2gnd[2] @ top) * (be.H_img2gnd[2] @ bottom) <= 0:
        return None
    return float(be.image_to_ground([top[:2]])[0, 1])


def report(pts, ground, be, shape):
    print('\n# bringup/config/params.yaml 의 bev 항목에 붙여 넣으세요')
    print(f'      image_pts: {[float(v) for p in pts for v in p]}')
    print(f'      ground_pts: {[float(v) for p in ground for v in p]}')
    print(f'\n영상 크기 {shape[1]}x{shape[0]} 기준입니다. lane_camera_node 의 width/height 와 같아야 합니다.')
    if len(pts) > 4:
        err = np.linalg.norm(be.image_to_ground(pts) - np.asarray(ground), axis=1) * 100
        print('점별 오차(cm): ' + ', '.join(f'{e:.1f}' for e in err))
    far = visible_far(be, shape)
    if far is not None:
        print(f'화면에 보이는 가장 먼 바닥: 앞범퍼에서 약 {far:.2f} m (bev.y_max 를 이보다 크게 잡아도 정보가 없음)')
    print('확인: BEV 창에서 차선이 곧게 세로로 서 있고, 차로 폭이 격자 약 1.7칸(85cm)이면 성공')


def main():
    ap = argparse.ArgumentParser(description='BEV 기준점(POI) 보정')
    ap.add_argument('--device', default='/dev/cam_lane')
    ap.add_argument('--image', default='')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--ground', default='', help='점 좌표 직접 지정(음수 때문에 = 필요): --ground="x1,y1;x2,y2;x3,y3;x4,y4"')
    args = ap.parse_args()

    ground = DEFAULT_GROUND
    if args.ground:
        ground = [tuple(float(v) for v in p.split(',')) for p in args.ground.split(';')]
    if len(ground) < 4:
        raise SystemExit('--ground 에는 점이 4개 이상 필요합니다')

    src = Source(args)
    picker = PointPicker(len(ground))
    cv2.namedWindow(WIN_SRC, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(WIN_SRC, 1080, 810)
    cv2.setMouseCallback(WIN_SRC, picker.on_mouse)
    try:
        while True:
            img = src.read()
            be = solve(picker.pts, ground) if picker.complete else None
            cv2.imshow(WIN_SRC, draw_points(img, picker, ground, src.frozen))
            if be is not None:
                cv2.imshow(WIN_BEV, draw_bev(img, be, ground))
            k = cv2.waitKey(15) & 0xFF
            if k == ord(' '):
                src.frozen = not src.frozen
            elif k == ord('u'):
                picker.undo()
            elif k == ord('c'):
                picker.clear()
            elif k in (13, 10) and picker.complete:
                if be is None:
                    print('호모그래피 계산 실패: 점들이 한 줄에 놓이지 않게 다시 찍으세요')
                    continue
                report(picker.pts, ground, be, img.shape)
                break
            elif k in (ord('q'), 27) or cv2.getWindowProperty(WIN_SRC, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        src.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
