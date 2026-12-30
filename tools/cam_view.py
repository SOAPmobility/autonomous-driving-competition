#!/usr/bin/env python3
"""
CLE53 카메라 확인 (Logitech C920 2대, ROS 없이)

  python3 cam_view.py               C920 2대를 동시에 나란히 표시
  python3 cam_view.py --list        연결된 카메라 목록과 꽂힌 USB 위치만 출력
  python3 cam_view.py --res 1280x720
  python3 cam_view.py --dev /dev/video2 /dev/video4   직접 지정

화면에 나오는 것: 카메라마다 장치 이름, 꽂힌 USB 위치, 실제 fps·해상도·형식, 밝기
                  가운데 십자선과 3등분 선 (차선 카메라 각도 맞출 때)

창에서
  s           두 카메라 사진 저장 (cam_<장치>_<시각>.jpg)
  g           격자 켜기/끄기
  a           자동 초점 켜기/끄기 (주행 중 초점이 왔다 갔다 하면 끄기)
  [ / ]       수동 초점 가깝게 / 멀게 (자동 초점을 끈 상태에서)
  x           좌우 카메라 자리 바꾸기
  q 또는 Esc  종료

필요: pip3 install opencv-python numpy
주의: camera_node(ROS)나 다른 카메라 앱이 켜져 있으면 먼저 끄기
"""

import argparse
import glob
import os
import sys
import time

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit("opencv 가 없습니다:  pip3 install opencv-python numpy")


def list_cameras():
    """(장치, 이름, USB 위치) 목록. index 0 인 노드만 실제 영상"""
    cams = []
    for d in sorted(glob.glob("/sys/class/video4linux/video*"), key=lambda p: int(p.rsplit("video", 1)[1])):
        dev = "/dev/" + os.path.basename(d)
        try:
            name = open(os.path.join(d, "name")).read().strip()
            index = int(open(os.path.join(d, "index")).read().strip())
        except (OSError, ValueError):
            continue
        if index != 0:
            continue
        path = next((p for p in glob.glob("/dev/v4l/by-path/*") if os.path.realpath(p) == dev), "")
        cams.append((dev, name, path))
    return cams


def usb_port(path):
    """by-path 이름에서 USB 포트 부분만: pci-0000:05:00.3-usb-0:2.1:1.0-video-index0 → usb 2.1"""
    if not path:
        return "?"
    b = os.path.basename(path)
    if "-usb-" in b:
        part = b.split("-usb-")[1].split(":")
        return "usb " + (part[1] if len(part) > 1 else part[0])
    return b


class Cam:
    def __init__(self, dev, name, path, w, h, fps):
        self.dev, self.name, self.path = dev, name, path
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.ok = self.cap.isOpened()
        self.frames, self.fails, self.last = [], 0, None
        self.autofocus = True
        self.focus = 0
        if self.ok:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # 2대 동시 → 압축 영상 필수
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)                              # 지연 줄이기
            f = self.cap.get(cv2.CAP_PROP_FOCUS)
            self.focus = int(f) if f >= 0 else 0

    def info(self):
        fcc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        fcc_s = "".join(chr((fcc >> (8 * i)) & 0xFF) for i in range(4)).strip() or "?"
        return int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)), fcc_s

    def fps(self):
        now = time.time()
        self.frames = [t for t in self.frames if now - t < 2.0]
        if len(self.frames) < 2:
            return 0.0
        return (len(self.frames) - 1) / (self.frames[-1] - self.frames[0])

    def set_autofocus(self, on):
        self.autofocus = on
        self.cap.set(cv2.CAP_PROP_AUTOFOCUS, 1 if on else 0)
        if not on:
            self.cap.set(cv2.CAP_PROP_FOCUS, self.focus)

    def step_focus(self, d):
        if self.autofocus:
            self.set_autofocus(False)
        self.focus = int(np.clip(self.focus + d, 0, 255))      # C920: 0 = 멀리, 255 = 가까이 (5 단위)
        self.cap.set(cv2.CAP_PROP_FOCUS, self.focus)

    def release(self):
        if self.ok:
            self.cap.release()


class FakeCam(Cam):
    """카메라 없는 곳에서 화면 확인용 (--demo)"""

    def __init__(self, i, w, h):
        self.dev, self.name, self.path = f"/dev/video{2 + 2 * i}", "HD Pro Webcam C920 (demo)", \
            f"/dev/v4l/by-path/pci-0000:05:00.3-usb-0:{1 + i}:1.0-video-index0"
        self.ok, self.frames, self.fails, self.last = True, [], 0, None
        self.w, self.h, self.t, self.i = w, h, 0, i
        self.autofocus, self.focus = True, 0

    def grab(self):
        time.sleep(1 / 60)
        return True

    def retrieve(self):
        self.t += 1
        img = np.full((self.h, self.w, 3), 70, np.uint8)
        cv2.line(img, (int(self.w * 0.2), self.h), (int(self.w * 0.45), int(self.h * 0.45)), (230, 230, 230), 8)
        cv2.line(img, (int(self.w * 0.8), self.h), (int(self.w * 0.55), int(self.h * 0.45)), (230, 230, 230), 8)
        cv2.circle(img, ((self.t * 4) % self.w, int(self.h * 0.3)), 20, (0, 0, 255) if self.i else (0, 200, 0), -1)
        return True, img

    def info(self):
        return self.w, self.h, "MJPG"

    def set_autofocus(self, on):
        self.autofocus = on

    def step_focus(self, d):
        self.autofocus = False
        self.focus = int(np.clip(self.focus + d, 0, 255))

    def release(self):
        pass


def overlay(img, cam, grid, label):
    h, w = img.shape[:2]
    out = img.copy()
    if grid:
        col = (0, 255, 255)
        cv2.line(out, (w // 2, 0), (w // 2, h), col, 1)
        cv2.line(out, (0, h // 2), (w, h // 2), col, 1)
        for k in (1, 2):
            cv2.line(out, (w * k // 3, 0), (w * k // 3, h), (0, 160, 160), 1)
            cv2.line(out, (0, h * k // 3), (w, h * k // 3), (0, 160, 160), 1)
    cw, ch, fcc = cam.info()
    bright = float(img.mean())
    fps = cam.fps()
    warn = []
    if fps and fps < 15:
        warn.append("LOW FPS")
    if bright < 20:
        warn.append("TOO DARK / COVERED")
    if img.std() < 6:
        warn.append("FLAT IMAGE")
    lines = [f"{label}  {cam.dev}  ({usb_port(cam.path)})",
             f"{fps:4.1f} fps  {cw}x{ch} {fcc}  bright {bright:.0f}",
             "focus: auto" if cam.autofocus else f"focus: manual {cam.focus}"]
    cv2.rectangle(out, (0, 0), (w, 22 * len(lines) + 8), (0, 0, 0), -1)
    for i, t in enumerate(lines):
        cv2.putText(out, t, (8, 20 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    if warn:
        cv2.putText(out, " / ".join(warn), (8, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2, cv2.LINE_AA)
    return out


def main():
    ap = argparse.ArgumentParser(description="CLE53 카메라 확인")
    ap.add_argument("--list", action="store_true", help="카메라 목록만 출력")
    ap.add_argument("--dev", nargs="+", help="장치 직접 지정, 예: /dev/video2 /dev/video4")
    ap.add_argument("--res", default="640x480", help="해상도 (기본 640x480)")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--all", action="store_true", help="C920 이 아닌 카메라(노트북 내장)도 포함")
    ap.add_argument("--seconds", type=float, default=0, help="이 시간 뒤 자동 종료")
    ap.add_argument("--snapshot", help="창 없이 한 장 그려 저장하고 종료")
    ap.add_argument("--demo", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()
    w, h = (int(x) for x in args.res.lower().split("x"))

    found = list_cameras()
    if args.list or not (found or args.dev or args.demo):
        if not found:
            print("영상 장치가 없습니다. 카메라 USB 연결과 lsusb (046d:08e5) 확인")
        for dev, name, path in found:
            mark = "  ← C920" if "c920" in name.lower() else "  (점검 대상 아님)"
            print(f"{dev:12} {name:32} {usb_port(path):10} {os.path.basename(path)}{mark}")
        if found:
            print("\nUSB 위치가 같은 포트에 꽂으면 항상 같으므로, 앞/아래 카메라를 정할 때 이 값을 기준으로 삼기")
        return

    if args.demo:
        cams = [FakeCam(0, w, h), FakeCam(1, w, h)]
    else:
        if args.dev:
            sel = [(d, next((n for dd, n, _ in found if dd == d), "?"), next((p for dd, _, p in found if dd == d), ""))
                   for d in args.dev]
        else:
            sel = [c for c in found if args.all or "c920" in c[1].lower()]
            others = [c for c in found if c not in sel]
            for dev, name, _ in others:
                print(f"(건너뜀) {dev}: {name} — 노트북 내장 카메라 등. 포함하려면 --all")
        if not sel:
            sys.exit("C920 을 찾지 못했습니다. --list 로 목록 확인")
        cams = []
        for dev, name, path in sel:
            c = Cam(dev, name, path, w, h, args.fps)
            if not c.ok:
                print(f"! {dev} 을 열 수 없음: 다른 프로그램(camera_node, cheese 등)이 쓰는 중인지 확인")
                continue
            cams.append(c)
            cw, ch, fcc = c.info()
            print(f"{dev}: {name}, {usb_port(path)}, {cw}x{ch} {fcc}")
        if not cams:
            sys.exit("열린 카메라가 없습니다")
        if len(cams) == 1:
            print("※ 카메라 1대만 열림 — 나머지 1대의 선·포트 확인")

    grid, swap = True, False
    t0, last_report = time.time(), 0.0
    labels = ["CAM A", "CAM B", "CAM C"]
    try:
        while True:
            for c in cams:
                c.grab()                                  # 두 대를 거의 동시에
            for c in cams:
                ok, f = c.retrieve() if isinstance(c, FakeCam) else c.cap.retrieve()
                if ok and f is not None:
                    if (f.shape[1], f.shape[0]) != (w, h):
                        f = cv2.resize(f, (w, h))
                    c.last = f
                    c.frames.append(time.time())
                else:
                    c.fails += 1
            order = cams[::-1] if swap else cams
            tiles = [overlay(c.last if c.last is not None else np.zeros((h, w, 3), np.uint8), c, grid, labels[i])
                     for i, c in enumerate(order)]
            view = np.hstack(tiles)

            if time.time() - last_report > 2.0:
                last_report = time.time()
                print("  ".join(f"{c.dev} {c.fps():4.1f}fps (실패 {c.fails})" for c in cams), flush=True)

            if args.snapshot and time.time() - t0 > 2.0:
                cv2.imwrite(args.snapshot, view)
                print("저장:", args.snapshot)
                break
            if not args.snapshot:
                scale = min(1.0, 1600 / view.shape[1])
                cv2.imshow("CLE53 cameras", cv2.resize(view, None, fx=scale, fy=scale) if scale < 1 else view)
                k = cv2.waitKey(1) & 0xFF
                if k in (ord("q"), 27):
                    break
                if k == ord("g"):
                    grid = not grid
                if k == ord("x"):
                    swap = not swap
                if k == ord("a"):
                    for c in cams:
                        c.set_autofocus(not c.autofocus)
                if k in (ord("["), ord("]")):
                    for c in cams:
                        c.step_focus(5 if k == ord("[") else -5)
                if k == ord("s"):
                    stamp = time.strftime("%Y%m%d_%H%M%S")
                    for c in cams:
                        if c.last is not None:
                            fn = f"cam_{os.path.basename(c.dev)}_{stamp}.jpg"
                            cv2.imwrite(fn, c.last)
                            print("저장:", fn)
            if args.seconds and time.time() - t0 > args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        for c in cams:
            c.release()
        cv2.destroyAllWindows()
        for c in cams:
            fps = c.fps()
            if fps and fps < 15:
                print(f"※ {c.dev} 가 {fps:.1f}fps: 어두우면 C920 이 노출을 늘려 느려짐 → 조명 확인, "
                      "아니면 두 카메라를 노트북의 다른 USB 포트에 따로 꽂기")


if __name__ == "__main__":
    main()
