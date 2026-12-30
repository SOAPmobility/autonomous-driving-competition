"""위에서 본 시점(BEV) 보정 도구. ROS 없이 실행됩니다.

준비: 차 앞 바닥에 테이프로 점 4개를 붙입니다(기본값).
  가까운 왼쪽 (-0.45, 0.6)   가까운 오른쪽 (0.45, 0.6)
  먼 오른쪽   ( 0.45, 1.6)   먼 왼쪽      (-0.45, 1.6)
  x = 차 가운데에서 오른쪽(+)으로 m, y = 앞범퍼에서 앞으로 m

실행:
  ros2 run cle53_driving calib_birdeye --device /dev/video0
  ros2 run cle53_driving calib_birdeye --image 사진.jpg
화면에서 위 순서대로 4점을 클릭 → Enter. 결과 yaml 두 줄을 params.yaml 에 붙여 넣으세요.
"""
import argparse
import numpy as np
import cv2

from ..core.birdeye import BirdEye

DEFAULT_GROUND = [(-0.45, 0.6), (0.45, 0.6), (0.45, 1.6), (-0.45, 1.6)]


def grab(args):
    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit(f'사진을 열 수 없음: {args.image}')
        return img
    dev = int(args.device) if args.device.isdigit() else args.device
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    print('카메라 화면: 스페이스 = 이 장면으로 보정, q = 종료')
    img = None
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        cv2.imshow('camera', frame)
        k = cv2.waitKey(1) & 0xFF
        if k == ord(' '):
            img = frame.copy()
            break
        if k == ord('q'):
            break
    cap.release()
    cv2.destroyWindow('camera')
    if img is None:
        raise SystemExit(0)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--device', default='/dev/video0')
    ap.add_argument('--image', default='')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--ground', default='', help='점 좌표 직접 지정: "x1,y1;x2,y2;x3,y3;x4,y4"')
    args = ap.parse_args()

    img = grab(args)
    ground = DEFAULT_GROUND
    if args.ground:
        ground = [tuple(float(v) for v in p.split(',')) for p in args.ground.split(';')]
    clicks = []

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and len(clicks) < len(ground):
            clicks.append((x, y))

    cv2.namedWindow('click')
    cv2.setMouseCallback('click', on_mouse)
    while True:
        vis = img.copy()
        for i, (x, y) in enumerate(clicks):
            cv2.circle(vis, (x, y), 5, (0, 0, 255), -1)
            cv2.putText(vis, str(i + 1), (x + 6, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        if len(clicks) < len(ground):
            gx, gy = ground[len(clicks)]
            msg = f'click #{len(clicks) + 1}: ground ({gx:+.2f}, {gy:.2f}) m   [u = undo]'
        else:
            msg = 'Enter = compute   u = undo'
        cv2.putText(vis, msg, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imshow('click', vis)
        k = cv2.waitKey(20) & 0xFF
        if k == ord('u') and clicks:
            clicks.pop()
        if k in (13, 10) and len(clicks) == len(ground):
            break
        if k == ord('q'):
            raise SystemExit(0)

    be = BirdEye(clicks, ground)
    bev = cv2.cvtColor(be.warp(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)), cv2.COLOR_GRAY2BGR)
    for x in np.arange(-1.5, 1.51, 0.5):                       # 50cm 격자
        u, _ = be.ground_to_bev(x, 0)
        cv2.line(bev, (int(u), 0), (int(u), bev.shape[0]), (80, 80, 80), 1)
    for y in np.arange(0.5, 2.51, 0.5):
        _, v = be.ground_to_bev(0, y)
        cv2.line(bev, (0, int(v)), (bev.shape[1], int(v)), (80, 80, 80), 1)
    for gx, gy in ground:
        u, v = be.ground_to_bev(gx, gy)
        cv2.circle(bev, (int(u), int(v)), 4, (0, 0, 255), -1)
    cv2.imshow('bird eye (grid 50cm)', bev)
    flat_img = [float(v) for p in clicks for v in p]
    flat_gnd = [float(v) for p in ground for v in p]
    print('\n# params.yaml 의 bev 항목에 붙여 넣으세요')
    print(f'    image_pts: {flat_img}')
    print(f'    ground_pts: {flat_gnd}')
    print('\n확인: 위 창에서 차선이 곧게 세로로 서 있고, 차로 폭이 격자 약 1.7칸(85cm)이면 성공')
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
