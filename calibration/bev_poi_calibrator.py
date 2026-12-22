#!/usr/bin/env python3
"""Interactive 4-point manual POI Homography calibrator for BEV camera."""

import argparse
import glob
import json
import os
import subprocess
import sys
import time


def ensure_x11_env():
    """Ensure DISPLAY and XAUTHORITY are populated when launched without them."""
    if not os.environ.get("DISPLAY"):
        sockets = sorted(glob.glob("/tmp/.X11-unix/X*"))
        if sockets:
            disp_num = os.path.basename(sockets[0]).lstrip("X")
            os.environ["DISPLAY"] = f":{disp_num}"
        else:
            os.environ["DISPLAY"] = ":0"

    if not os.environ.get("XAUTHORITY"):
        uid = os.getuid()
        candidates = [
            f"/run/user/{uid}/gdm/Xauthority",
            os.path.expanduser("~/.Xauthority"),
        ]
        for cand in candidates:
            if os.path.exists(cand):
                os.environ["XAUTHORITY"] = cand
                break


ensure_x11_env()

import cv2
import numpy as np


LABELS = ["1:TL", "2:TR", "3:BR", "4:BL"]
COLORS = [(0, 255, 255), (0, 255, 0), (0, 140, 255), (255, 100, 255)]


def set_autofocus(device, enabled):
    """Toggle V4L2 focus_automatic_continuous on the camera."""
    try:
        val = 1 if enabled else 0
        subprocess.run(
            ["v4l2-ctl", "-d", device, "--set-ctrl", f"focus_automatic_continuous={val}"],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2,
        )
        return True
    except Exception:
        return False


def get_autofocus(device):
    """Read current focus_automatic_continuous setting (True/False/None)."""
    try:
        out = subprocess.check_output(
            ["v4l2-ctl", "-d", device, "--get-ctrl", "focus_automatic_continuous"],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=2,
        )
        return out.strip().endswith("1")
    except Exception:
        return None


def make_dst_points(out_w, out_h, margin_ratio):
    """Build destination rectangle corners inside (out_w, out_h) with optional margin."""
    mx = out_w * margin_ratio
    my = out_h * margin_ratio
    return np.array(
        [
            [mx, my],
            [out_w - 1 - mx, my],
            [out_w - 1 - mx, out_h - 1 - my],
            [mx, out_h - 1 - my],
        ],
        dtype=np.float32,
    )


def draw_grid(img, step=60):
    """Draw alignment grid and center crosshair onto warped BEV image."""
    h, w = img.shape[:2]
    for x in range(step, w, step):
        cv2.line(img, (x, 0), (x, h), (70, 70, 70), 1)
    for y in range(step, h, step):
        cv2.line(img, (0, y), (w, y), (70, 70, 70), 1)
    # Center crosshair
    cv2.line(img, (w // 2, 0), (w // 2, h), (0, 220, 220), 1)
    cv2.line(img, (0, h // 2), (w, h // 2), (0, 220, 220), 1)


class BEVCalibrator:
    def __init__(self, device, raw_w, raw_h, out_w, out_h, config_path):
        self.device = device
        self.raw_w = raw_w
        self.raw_h = raw_h
        self.out_w = out_w
        self.out_h = out_h
        self.config_path = config_path

        self.points = []  # List of [x, y] in raw image coords
        self.dragging_idx = None
        self.hover_idx = None
        self.margin_ratio = 0.15  # 15% margin around POI rect by default
        self.show_grid = True
        self.status_msg = "Click 4 POI corners on LEFT image: 1:TL -> 2:TR -> 3:BR -> 4:BL"
        self.status_until = 0.0
        self.autofocus = get_autofocus(device)

        self._load_if_exists()

    def set_status(self, msg, duration=3.0):
        self.status_msg = msg
        self.status_until = time.time() + duration

    def _load_if_exists(self):
        if not os.path.exists(self.config_path):
            return
        try:
            with open(self.config_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            pts = data.get("src_points", [])
            if len(pts) == 4:
                self.points = [[float(p[0]), float(p[1])] for p in pts]
                self.margin_ratio = float(data.get("margin_ratio", self.margin_ratio))
                self.set_status(f"Loaded calibration from {os.path.basename(self.config_path)}", 4.0)
                print(f"[INFO] Loaded saved POI calibration from {self.config_path}", flush=True)
        except Exception as exc:
            print(f"[WARN] Failed to load {self.config_path}: {exc}", flush=True)

    def get_homography(self):
        if len(self.points) != 4:
            return None, None
        src = np.array(self.points, dtype=np.float32)
        dst = make_dst_points(self.out_w, self.out_h, self.margin_ratio)
        H = cv2.getPerspectiveTransform(src, dst)
        return H, dst

    def save(self):
        if len(self.points) != 4:
            self.set_status("Need 4 POI points before saving!", 3.0)
            return
        H, dst = self.get_homography()
        payload = {
            "device": self.device,
            "raw_size": [self.raw_w, self.raw_h],
            "output_size": [self.out_w, self.out_h],
            "margin_ratio": round(self.margin_ratio, 4),
            "src_points": [[round(p[0], 2), round(p[1], 2)] for p in self.points],
            "dst_points": [[round(float(p[0]), 2), round(float(p[1]), 2)] for p in dst],
            "homography": H.tolist(),
        }
        os.makedirs(os.path.dirname(os.path.abspath(self.config_path)), exist_ok=True)
        with open(self.config_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)
        self.set_status(f"Saved! -> {self.config_path}", 4.0)
        print(f"[SAVED] Calibration saved to {self.config_path}", flush=True)

    def _find_near_point(self, x, y, radius=18):
        best_idx = None
        best_dist = radius
        for idx, (px, py) in enumerate(self.points):
            d = ((x - px) ** 2 + (y - py) ** 2) ** 0.5
            if d < best_dist:
                best_dist = d
                best_idx = idx
        return best_idx

    def on_mouse(self, event, x, y, flags, param):
        # Ignore clicks outside left raw image area
        if x >= self.raw_w or y >= self.raw_h:
            if event == cv2.EVENT_LBUTTONUP:
                self.dragging_idx = None
            return

        x = max(0, min(self.raw_w - 1, x))
        y = max(0, min(self.raw_h - 1, y))

        if event == cv2.EVENT_LBUTTONDOWN:
            near = self._find_near_point(x, y)
            if near is not None:
                self.dragging_idx = near
            elif len(self.points) < 4:
                self.points.append([float(x), float(y)])
                idx = len(self.points) - 1
                self.set_status(f"Added {LABELS[idx]} at ({x}, {y})", 2.0)
            else:
                # If already 4 points, pick nearest point to drag
                dists = [((x - px) ** 2 + (y - py) ** 2) ** 0.5 for px, py in self.points]
                self.dragging_idx = int(np.argmin(dists))
                self.points[self.dragging_idx] = [float(x), float(y)]

        elif event == cv2.EVENT_MOUSEMOVE:
            if self.dragging_idx is not None:
                self.points[self.dragging_idx] = [float(x), float(y)]
            else:
                self.hover_idx = self._find_near_point(x, y)

        elif event == cv2.EVENT_LBUTTONUP:
            self.dragging_idx = None

    def run(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            print(f"[ERROR] Cannot open {self.device}", file=sys.stderr, flush=True)
            sys.exit(1)

        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.raw_w)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.raw_h)
        cap.set(cv2.CAP_PROP_FPS, 30)

        window_name = f"BEV POI Calibrator ({self.device})"
        cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
        cv2.setMouseCallback(window_name, self.on_mouse)

        print(
            f"[OK] Opened {self.device} on DISPLAY={os.environ.get('DISPLAY')} "
            f"(config: {self.config_path})",
            flush=True,
        )

        try:
            while True:
                ret, frame = cap.read()
                if not ret or frame is None:
                    frame = np.zeros((self.raw_h, self.raw_w, 3), dtype=np.uint8)
                    cv2.putText(frame, "NO SIGNAL", (180, 240), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 2)
                elif frame.shape[1] != self.raw_w or frame.shape[0] != self.raw_h:
                    frame = cv2.resize(frame, (self.raw_w, self.raw_h))

                left = frame.copy()

                # Draw polygon and POI handles on left image
                if len(self.points) >= 2:
                    pts_int = np.array(self.points, dtype=np.int32)
                    cv2.polylines(left, [pts_int], isClosed=(len(self.points) == 4), color=(0, 255, 180), thickness=2)

                for idx, (px, py) in enumerate(self.points):
                    ix, iy = int(px), int(py)
                    radius = 9 if idx in (self.dragging_idx, self.hover_idx) else 6
                    cv2.circle(left, (ix, iy), radius, COLORS[idx], -1)
                    cv2.circle(left, (ix, iy), radius + 2, (0, 0, 0), 2)
                    cv2.putText(
                        left,
                        LABELS[idx],
                        (ix + 10, iy - 8),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        COLORS[idx],
                        2,
                    )

                # Right warped BEV panel
                H, dst = self.get_homography()
                if H is not None:
                    right = cv2.warpPerspective(frame, H, (self.out_w, self.out_h))
                    if self.show_grid:
                        draw_grid(right, step=60)
                    # Draw destination POI rectangle boundary
                    dst_int = dst.astype(np.int32)
                    cv2.polylines(right, [dst_int], isClosed=True, color=(0, 255, 180), thickness=1)
                else:
                    right = np.zeros((self.out_h, self.out_w, 3), dtype=np.uint8)
                    next_label = LABELS[len(self.points)]
                    cv2.putText(
                        right,
                        f"Click {next_label} on LEFT",
                        (60, self.out_h // 2 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.8,
                        (0, 255, 255),
                        2,
                    )
                    cv2.putText(
                        right,
                        f"Selected: {len(self.points)} / 4",
                        (120, self.out_h // 2 + 30),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (200, 200, 200),
                        2,
                    )

                # Pad heights to match if raw_h != out_h
                panel_h = max(self.raw_h, self.out_h)
                if left.shape[0] < panel_h:
                    left = cv2.copyMakeBorder(left, 0, panel_h - left.shape[0], 0, 0, cv2.BORDER_CONSTANT)
                if right.shape[0] < panel_h:
                    right = cv2.copyMakeBorder(right, 0, panel_h - right.shape[0], 0, 0, cv2.BORDER_CONSTANT)

                # Header labels
                cv2.rectangle(left, (0, 0), (self.raw_w, 32), (0, 0, 0), -1)
                cv2.putText(
                    left,
                    f"RAW BEV ({self.device}) | Click/Drag 4 POIs",
                    (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.58,
                    (0, 255, 180),
                    2,
                )

                cv2.rectangle(right, (0, 0), (self.out_w, 32), (0, 0, 0), -1)
                af_str = "ON" if self.autofocus else ("OFF(Locked)" if self.autofocus is False else "N/A")
                cv2.putText(
                    right,
                    f"RECTIFIED BEV | Margin:{int(self.margin_ratio*100)}% AF:{af_str}",
                    (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    (0, 255, 255),
                    2,
                )

                combined = np.hstack([left, right])

                # Bottom status & shortcut bar
                bar_h = 54
                bar = np.zeros((bar_h, combined.shape[1], 3), dtype=np.uint8)
                msg = (
                    self.status_msg
                    if time.time() < self.status_until
                    else "Click 4 corners (TL->TR->BR->BL) or drag any point to fine-tune"
                )
                cv2.putText(bar, msg, (12, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
                cv2.putText(
                    bar,
                    "[s] Save JSON   [g] Grid   [ [ / ] ] Margin   [f] Lock AF   [z] Undo   [r] Reset   [q/ESC] Quit",
                    (12, 44),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (200, 200, 200),
                    1,
                )

                canvas = np.vstack([combined, bar])
                cv2.imshow(window_name, canvas)

                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                elif key == ord("s"):
                    self.save()
                elif key == ord("r"):
                    self.points.clear()
                    self.set_status("Reset all POI points.", 2.5)
                elif key == ord("z"):
                    if self.points:
                        self.points.pop()
                        self.set_status("Removed last POI point.", 2.0)
                elif key == ord("g"):
                    self.show_grid = not self.show_grid
                    self.set_status(f"Grid {'ON' if self.show_grid else 'OFF'}", 2.0)
                elif key == ord("["):
                    self.margin_ratio = max(0.0, round(self.margin_ratio - 0.05, 2))
                    self.set_status(f"Margin: {int(self.margin_ratio * 100)}%", 2.0)
                elif key == ord("]"):
                    self.margin_ratio = min(0.40, round(self.margin_ratio + 0.05, 2))
                    self.set_status(f"Margin: {int(self.margin_ratio * 100)}%", 2.0)
                elif key == ord("0"):
                    self.margin_ratio = 0.0
                    self.set_status("Margin: 0% (tight crop)", 2.0)
                elif key == ord("f"):
                    target = not bool(self.autofocus)
                    if set_autofocus(self.device, target):
                        self.autofocus = target
                        self.set_status(f"Autofocus {'ON' if target else 'OFF (Locked)'}", 2.5)
                    else:
                        self.set_status("Failed to toggle autofocus on this camera", 2.5)

                if cv2.getWindowProperty(window_name, cv2.WND_PROP_VISIBLE) < 1:
                    break
        finally:
            cap.release()
            cv2.destroyAllWindows()


def main():
    default_cfg = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bev_homography.json")
    parser = argparse.ArgumentParser(description="Manual 4-point POI Homography calibrator for BEV camera")
    parser.add_argument("--device", default="/dev/video4", help="V4L2 device path (default: /dev/video4)")
    parser.add_argument("--width", type=int, default=640, help="Raw capture width")
    parser.add_argument("--height", type=int, default=480, help="Raw capture height")
    parser.add_argument("--out-width", type=int, default=480, help="Rectified BEV output width")
    parser.add_argument("--out-height", type=int, default=480, help="Rectified BEV output height")
    parser.add_argument("--config", default=default_cfg, help="Path to save/load calibration JSON")
    args = parser.parse_args()

    cal = BEVCalibrator(args.device, args.width, args.height, args.out_width, args.out_height, args.config)
    cal.run()


if __name__ == "__main__":
    main()
