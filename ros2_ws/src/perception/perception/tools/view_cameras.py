"""연결된 카메라를 한 창에 모두 띄워 순서(어느 장치가 어느 카메라인지)를 확인하는 도구. ROS 없이 실행됩니다.

실행:
  ros2 run perception view_cameras
  python3 view_cameras.py --devices /dev/video2 /dev/video4

키: s = 현재 화면 저장, q 또는 ESC = 종료
/dev/videoN 번호는 재부팅·재연결 때 바뀔 수 있으므로 params.yaml 에는 고정 이름(/dev/cam_lane, /dev/cam_traffic)을 씁니다.
고정 이름은 bringup/config/99-cle53.rules 에서 허브 구멍 번호로 정합니다.
"""
import argparse
import glob
import os
import threading
import time

import cv2
import numpy as np

WINDOW = 'cameras'


def find_cameras():
    """영상이 나오는 장치만 (by-path 의 index0). [(/dev/videoN, by-path 경로)]"""
    found = {}
    for link in sorted(glob.glob('/dev/v4l/by-path/*-video-index0')):
        found.setdefault(os.path.realpath(link), link)
    return sorted(found.items(), key=lambda kv: int(kv[0].replace('/dev/video', '')))


def by_path_of(dev):
    real = os.path.realpath(dev)
    return dict(find_cameras()).get(real, dev)


def card_name(dev):
    node = os.path.basename(os.path.realpath(dev))
    try:
        with open(f'/sys/class/video4linux/{node}/name', encoding='utf-8') as fp:
            return fp.read().strip()
    except OSError:
        return '?'


class Reader(threading.Thread):
    """카메라마다 따로 읽어서 한 대가 느리거나 끊겨도 나머지 화면은 계속 나오게 한다."""

    def __init__(self, dev, width, height, fps):
        super().__init__(daemon=True)
        self.dev, self.size, self.want_fps = dev, (width, height), fps
        self.frame, self.stamp, self.fps = None, 0.0, 0.0
        self.running = True

    def open(self):
        cap = cv2.VideoCapture(os.path.realpath(self.dev), cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
        cap.set(cv2.CAP_PROP_FPS, self.want_fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def run(self):
        cap = self.open()
        while self.running:
            ok, frame = cap.read() if cap.isOpened() else (False, None)
            if not ok:
                cap.release()
                time.sleep(1.0)
                cap = self.open()
                continue
            now = time.monotonic()
            if self.stamp:
                self.fps = 0.9 * self.fps + 0.1 / max(1e-3, now - self.stamp)
            self.frame, self.stamp = frame, now
        cap.release()


def tile(reader, index, w, h):
    alive = reader.frame is not None and time.monotonic() - reader.stamp < 1.5
    if alive:
        img = cv2.resize(reader.frame, (w, h))
    else:
        img = np.zeros((h, w, 3), np.uint8)
        cv2.putText(img, 'NO SIGNAL', (w // 2 - 110, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
    lines = [
        (f'[{index}] {os.path.realpath(reader.dev)}  {reader.fps:.0f}fps', 0.8, (0, 255, 255)),
        (card_name(reader.dev), 0.5, (255, 255, 255)),
        (os.path.basename(by_path_of(reader.dev)), 0.45, (255, 255, 255)),
    ]
    cv2.rectangle(img, (0, 0), (w, 80), (0, 0, 0), -1)
    for i, (text, scale, color) in enumerate(lines):
        cv2.putText(img, text, (8, 28 + i * 22), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1 + (i == 0), cv2.LINE_AA)
    return img


def main():
    ap = argparse.ArgumentParser(description='연결된 카메라 순서 확인')
    ap.add_argument('--devices', nargs='*', default=[], help='비우면 자동 검색')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--out', default='.', help='s 키로 저장할 폴더')
    args = ap.parse_args()

    devices = args.devices or [dev for dev, _ in find_cameras()]
    if not devices:
        raise SystemExit('카메라를 찾지 못했습니다. ls -l /dev/v4l/by-path/ 로 확인하세요.')

    readers = [Reader(d, args.width, args.height, args.fps) for d in devices]
    for i, r in enumerate(readers):
        print(f'[{i}] {os.path.realpath(r.dev)}  {card_name(r.dev)}\n     {by_path_of(r.dev)}', flush=True)
        r.start()

    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, min(1800, 600 * len(readers)), 450)
    try:
        while True:
            view = np.hstack([tile(r, i, args.width, args.height) for i, r in enumerate(readers)])
            cv2.imshow(WINDOW, view)
            key = cv2.waitKey(30) & 0xFF
            if key in (ord('q'), 27) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord('s'):
                path = os.path.join(args.out, time.strftime('cameras_%Y%m%d_%H%M%S.jpg'))
                cv2.imwrite(path, view)
                print(f'저장: {path}', flush=True)
    finally:
        for r in readers:
            r.running = False
        for r in readers:
            r.join(timeout=2.0)
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
