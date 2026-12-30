#!/usr/bin/env python3
"""
CLE53 라이다 실시간 보기 (RPLIDAR A1M8, ROS 없이)

  python3 lidar_view.py                 화면에 실시간 표시 (위쪽 = 차량 정면)
  python3 lidar_view.py --offset 91     라이다를 돌려 달았을 때: 차량 정면이 라이다 몇 도인지
  python3 lidar_view.py --text          창 없이 글자로만 (방향별 가장 가까운 거리)
  python3 lidar_view.py --port /dev/ttyUSB1

창에서
  마우스 클릭   그 점의 라이다 각도·거리 표시 → 정면 각도(--offset) 찾을 때
  + / -         확대 / 축소
  s             지금 화면(PNG)과 점(CSV) 저장
  q 또는 Esc    종료 (라이다 모터도 멈춤)

필요: pip3 install pyserial opencv-python numpy
주의: sllidar_ros2 노드가 켜져 있으면 포트가 겹치므로 먼저 끄기 (Ctrl+C)
"""

import argparse
import glob
import math
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial 이 없습니다:  pip3 install pyserial")

CAR_LEN, CAR_WID = 1.03, 0.57      # 차체 (m)
LIDAR_FROM_FRONT = 0.05            # 라이다가 앞범퍼에서 안쪽으로 몇 m (그림용)

# 방향 구역 (차량 기준 각도, 시계 방향 +, 0 = 정면)
SECTORS = [("정면", -30, 30), ("오른쪽", 60, 120), ("뒤", 150, 210), ("왼쪽", 240, 300)]


def find_port(given):
    if given:
        return given
    if os.path.exists("/dev/lidar"):
        return "/dev/lidar"
    for p in glob.glob("/dev/serial/by-id/*"):
        n = os.path.basename(p).lower()
        if "cp210" in n or "silicon_labs" in n:
            return p
    ports = sorted(glob.glob("/dev/ttyUSB*"))
    return ports[0] if ports else None


class RPLidar:
    """RPLIDAR A1 통신 (115200bps). 요청 0xA5 + 명령, 응답 0xA5 0x5A + 길이 + 종류"""

    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.05)
        self.motor(True)
        self.raw = b""

    def motor(self, on):
        try:
            self.s.dtr = not on        # A1 USB 어댑터: DTR 끄면 모터가 돎
        except (OSError, serial.SerialException):
            pass

    def _cmd(self, c):
        self.s.write(bytes([0xA5, c]))

    def _descriptor(self, timeout=1.5):
        t0, data = time.time(), b""
        while time.time() - t0 < timeout:
            data += self.s.read(64)
            i = data.find(b"\xA5\x5A")
            if i >= 0 and len(data) >= i + 7:
                self.raw = data[i + 7:]
                return data[i:i + 7]
        return None

    def _payload(self, n, timeout=1.0):
        t0 = time.time()
        while len(self.raw) < n and time.time() - t0 < timeout:
            self.raw += self.s.read(n - len(self.raw))
        p, self.raw = self.raw[:n], self.raw[n:]
        return p if len(p) == n else None

    def stop(self):
        self._cmd(0x25)
        time.sleep(0.05)
        self.s.reset_input_buffer()
        self.raw = b""

    def health(self):
        self.stop()
        self._cmd(0x52)
        return self._payload(3) if self._descriptor() else None

    def info(self):
        self.stop()
        self._cmd(0x50)
        return self._payload(20) if self._descriptor() else None

    def start_scan(self):
        self.stop()
        self._cmd(0x20)
        return self._descriptor() is not None

    def read_points(self):
        """지금까지 들어온 점들: (각도°, 거리 m, 새 바퀴 시작?)"""
        self.raw += self.s.read(max(self.s.in_waiting, 5))
        out, i, r = [], 0, self.raw
        while len(r) - i >= 5:
            b0, b1, b2, b3, b4 = r[i:i + 5]
            s = b0 & 1
            if s == ((b0 >> 1) & 1) or not (b1 & 1):    # 어긋난 바이트 → 한 칸 밀어 맞춤
                i += 1
                continue
            ang = (((b2 << 7) | (b1 >> 1)) / 64.0) % 360.0
            dist = (b3 | (b4 << 8)) / 4000.0
            out.append((ang, dist if (b0 >> 2) > 0 else 0.0, s == 1))
            i += 5
        self.raw = r[i:]
        return out

    def close(self):
        try:
            self.stop()
            self.motor(False)
        finally:
            self.s.close()


def car_angle(lidar_ang, offset):
    """라이다 각도 → 차량 기준 각도 (0 = 정면, 시계 방향 +)"""
    return (lidar_ang - offset) % 360.0


def sector_min(scan, offset, mask):
    res = {}
    for name, a0, a1 in SECTORS:
        best = None
        for a, d in scan:
            if d <= 0 or masked(a, mask):
                continue
            ca = car_angle(a, offset)
            if a0 < 0:
                inside = ca >= 360 + a0 or ca <= a1
            else:
                inside = a0 <= ca <= a1
            if inside and (best is None or d < best[1]):
                best = (ca, d)
        res[name] = best
    return res


def masked(a, mask):
    for lo, hi in mask:
        if (lo <= hi and lo <= a <= hi) or (lo > hi and (a >= lo or a <= hi)):
            return True
    return False


def parse_mask(text):
    """'170-200,300-320' → [(170,200),(300,320)] (라이다 각도 기준)"""
    out = []
    for part in filter(None, (text or "").split(",")):
        lo, hi = part.split("-")
        out.append((float(lo) % 360, float(hi) % 360))
    return out


def draw(scan, offset, mask, scale_m, hz, click, size=720):
    import cv2
    import numpy as np
    img = np.zeros((size, size, 3), np.uint8)
    c = size // 2
    ppm = (size / 2 - 20) / scale_m                       # 1m 당 픽셀

    def to_px(ca, d):
        r = math.radians(ca)
        return int(c + math.sin(r) * d * ppm), int(c - math.cos(r) * d * ppm)

    # 거리 원 (0.5m 마다)
    step = 0.5 if scale_m <= 4 else 1.0
    k = step
    while k <= scale_m + 1e-6:
        cv2.circle(img, (c, c), int(k * ppm), (60, 60, 60), 1, cv2.LINE_AA)
        cv2.putText(img, f"{k:g}m", (c + 4, c - int(k * ppm) + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (110, 110, 110), 1)
        k += step
    for a in range(0, 360, 30):
        cv2.line(img, (c, c), to_px(a, scale_m), (40, 40, 40), 1)
    # 차체 (라이다가 앞범퍼 근처에 있다고 보고 그림)
    f, w = LIDAR_FROM_FRONT, CAR_WID / 2                  # x = 오른쪽, y = 앞 (m), 라이다가 원점
    pts = [(-w, f), (w, f), (w, f - CAR_LEN), (-w, f - CAR_LEN)]
    poly = [(int(c + x * ppm), int(c - y * ppm)) for x, y in pts]
    cv2.polylines(img, [np.array(poly)], True, (90, 140, 90), 1, cv2.LINE_AA)
    cv2.arrowedLine(img, (c, c), (c, c - int(0.3 * ppm)), (0, 200, 255), 2, tipLength=0.3)

    # 점: 가까울수록 빨강, 멀수록 초록. 가린 각도는 회색
    for a, d in scan:
        if d <= 0 or d > scale_m:
            continue
        x, y = to_px(car_angle(a, offset), d)
        if masked(a, mask):
            col = (90, 90, 90)
        else:
            t = min(d / 2.0, 1.0)
            col = (0, int(255 * t), int(255 * (1 - t)))
        cv2.circle(img, (x, y), 2, col, -1)

    # 방향별 가장 가까운 것
    y0 = 20
    cv2.putText(img, f"{hz:.1f} Hz  {len(scan)} pts  offset {offset:+.0f}  (q quit, s save, +/- zoom)",
                (10, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
    names = {"정면": "FRONT", "오른쪽": "RIGHT", "뒤": "REAR", "왼쪽": "LEFT"}
    for i, (name, best) in enumerate(sector_min(scan, offset, mask).items()):
        txt = f"{names[name]:5} " + (f"{best[1]:.2f} m @ {best[0]:.0f}" if best else "-")
        col = (0, 0, 255) if best and best[1] < 0.5 else (220, 220, 220)
        cv2.putText(img, txt, (10, y0 + 22 * (i + 1)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
        if best:
            cv2.circle(img, to_px(best[0], best[1]), 6, col, 1)
    if click:
        cv2.putText(img, click, (10, size - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    return img, ppm


def main():
    ap = argparse.ArgumentParser(description="CLE53 라이다 실시간 보기")
    ap.add_argument("--port", help="라이다 포트 (기본: 자동)")
    ap.add_argument("--offset", type=float, default=0.0, help="차량 정면이 라이다 몇 도인지 (hw_check 의 정면 방향 값)")
    ap.add_argument("--mask", default="", help="무시할 라이다 각도, 예: 170-210 (차체에 가린 쪽)")
    ap.add_argument("--range", type=float, default=3.0, help="화면에 보일 최대 거리 m")
    ap.add_argument("--text", action="store_true", help="창 없이 글자로만")
    ap.add_argument("--seconds", type=float, default=0, help="이 시간 뒤 자동 종료 (0 = 계속)")
    ap.add_argument("--snapshot", help="창 없이 한 장 그려서 이 파일로 저장하고 종료 (확인용)")
    args = ap.parse_args()

    port = find_port(args.port)
    if not port:
        sys.exit("라이다 포트가 없습니다. USB 연결과 ls /dev/ttyUSB* 확인")
    try:
        lid = RPLidar(port)
    except serial.SerialException as e:
        sys.exit(f"포트를 열 수 없음: {e}\n→ sllidar 노드가 켜져 있으면 끄고, 권한 오류면 dialout 그룹 확인")
    mask = parse_mask(args.mask)
    gui = not args.text and not args.snapshot
    if gui:
        try:
            import cv2
        except ImportError:
            lid.close()
            sys.exit("opencv 가 없습니다: pip3 install opencv-python   (또는 --text 로 실행)")

    try:
        print(f"라이다 포트: {port}  (모터 회전 대기)")
        time.sleep(1.5)
        h = lid.health()
        if not h:
            sys.exit("라이다 응답 없음: 어댑터-라이다 선, 다른 프로그램이 포트를 쓰는지 확인")
        print(f"상태: {['정상', '경고', '오류'][min(h[0], 2)]} (오류코드 {h[1] | (h[2] << 8)})")
        inf = lid.info()
        if inf:
            print(f"모델 {inf[0]}, 펌웨어 {inf[2]}.{inf[1]:02d}, 하드웨어 {inf[3]}")
        if not lid.start_scan():
            sys.exit("스캔 시작 실패")

        cur, scan = [], []
        revs, t_rev = [], time.time()
        click, scale = "", args.range
        last_print, t_start = 0.0, time.time()
        state = {"click": None}
        if gui:
            import cv2
            cv2.namedWindow("CLE53 LiDAR")
            cv2.setMouseCallback("CLE53 LiDAR", lambda e, x, y, f, p: state.__setitem__("click", (x, y)) if e == cv2.EVENT_LBUTTONDOWN else None)

        while True:
            for a, d, start in lid.read_points():
                if start and cur:
                    scan = cur
                    cur = []
                    now = time.time()
                    revs.append(now)
                    revs = [t for t in revs if now - t < 2.0]
                cur.append((a, d))
            hz = (len(revs) - 1) / (revs[-1] - revs[0]) if len(revs) > 2 else 0.0

            if args.snapshot and len(revs) >= 4:
                import cv2
                img, _ = draw(scan, args.offset, mask, scale, hz, "")
                cv2.imwrite(args.snapshot, img)
                print(f"저장: {args.snapshot} ({len(scan)}점, {hz:.1f}Hz)")
                break

            if args.text and time.time() - last_print > 0.5 and scan:
                last_print = time.time()
                parts = []
                for name, best in sector_min(scan, args.offset, mask).items():
                    parts.append(f"{name} {best[1]:.2f}m({best[0]:.0f}°)" if best else f"{name} -")
                print(f"[{hz:4.1f}Hz {len(scan):3d}점] " + "  ".join(parts), flush=True)

            if gui and scan:
                import cv2
                img, ppm = draw(scan, args.offset, mask, scale, hz, click)
                cv2.imshow("CLE53 LiDAR", img)
                if state["click"]:
                    x, y = state["click"]
                    state["click"] = None
                    c = img.shape[0] // 2
                    ca = math.degrees(math.atan2(x - c, c - y)) % 360
                    la = (ca + args.offset) % 360
                    near = min(((abs((car_angle(a, args.offset) - ca + 180) % 360 - 180), a, d) for a, d in scan if d > 0),
                               default=None)
                    if near and near[0] < 3:
                        click = f"clicked: lidar {near[1]:.1f} deg, {near[2]:.2f} m  (car angle {ca:.0f})  -> front? use --offset {near[1]:.0f}"
                    else:
                        click = f"clicked: car angle {ca:.0f} deg = lidar {la:.0f} deg"
                    print(click)
                k = cv2.waitKey(1) & 0xFF
                if k in (ord("q"), 27):
                    break
                if k in (ord("+"), ord("=")):
                    scale = max(0.5, scale / 1.25)
                if k in (ord("-"), ord("_")):
                    scale = min(12.0, scale * 1.25)
                if k == ord("s"):
                    stamp = time.strftime("%Y%m%d_%H%M%S")
                    cv2.imwrite(f"lidar_{stamp}.png", img)
                    with open(f"lidar_{stamp}.csv", "w") as f:
                        f.write("lidar_angle_deg,car_angle_deg,dist_m\n")
                        for a, d in scan:
                            f.write(f"{a:.2f},{car_angle(a, args.offset):.2f},{d:.3f}\n")
                    print(f"저장: lidar_{stamp}.png / .csv")
            else:
                time.sleep(0.005)

            if args.seconds and time.time() - t_start > args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        lid.close()
        if gui:
            import cv2
            cv2.destroyAllWindows()
        print("라이다 정지")


if __name__ == "__main__":
    main()
