#!/usr/bin/env python3
"""
CLE53 하드웨어 전체 점검 (노트북에서 실행)

점검 순서
  1. USB 장치 인식 (아두이노, 라이다, 카메라 2대, 포트 권한)
  2. 초음파 6개 (기본값 + 손 대기 시험으로 위치·배선 확인)
  3. 조향 회전 센서 잡음
  4. 조향 모터 + 센서 연동 (보정값으로 왼쪽·가운데·오른쪽 이동)
  5. 뒷바퀴 모터 2개 (방향 확인 → invert 값 알려줌)
  6. 라이다 (상태, 회전 속도, 가려진 방향, 정면 각도)
  7. 카메라 2대 동시 (fps, 밝기, 사진 저장)

필요한 것: 아두이노에 hw_check.ino 업로드, pip 패키지 pyserial·opencv-python·numpy
실행:  python3 hw_check.py            (질문에 답하며 전부)
       python3 hw_check.py --auto     (움직이는 시험·질문 없이 센서만)
       python3 hw_check.py --only lidar,cam
결과:  hw_check_out/<날짜시각>/ 에 report.txt, report.json, 카메라 사진
"""

import argparse
import datetime
import glob
import json
import math
import os
import statistics
import subprocess
import sys
import time

try:
    import serial
except ImportError:
    print("pyserial 이 없습니다:  pip3 install pyserial")
    sys.exit(1)

PASS, WARN, FAIL, SKIP = "PASS", "WARN", "FAIL", "SKIP"
ICON = {PASS: "[ OK ]", WARN: "[주의]", FAIL: "[실패]", SKIP: "[건너뜀]"}
RESULTS = []

US_NAMES = ["S1 후방 대각 왼쪽", "S2 후방 대각 오른쪽", "S3 왼쪽 측면(문)", "S4 오른쪽 측면(문)", "S5 후면 왼쪽", "S6 후면 오른쪽"]
SECTIONS = ["usb", "us", "pot", "steer", "drive", "lidar", "cam"]


def record(section, item, status, detail="", fix=""):
    RESULTS.append({"section": section, "item": item, "status": status, "detail": detail, "fix": fix})
    line = f"  {ICON[status]} {item}"
    if detail:
        line += f" — {detail}"
    print(line)
    if fix and status in (WARN, FAIL):
        print(f"         → {fix}")


def header(title):
    print("\n" + "=" * 64 + f"\n {title}\n" + "=" * 64)


class Asker:
    """질문. --auto 이면 묻지 않고 None 을 돌려줌"""

    def __init__(self, interactive):
        self.interactive = interactive

    def enter(self, msg):
        if not self.interactive:
            return False
        try:
            r = input(f"\n  ▶ {msg}\n    (준비되면 Enter, 건너뛰려면 s + Enter): ").strip().lower()
        except EOFError:
            return False
        return r != "s"

    def choice(self, msg, options):
        if not self.interactive:
            return None
        keys = "/".join(options)
        while True:
            try:
                r = input(f"  ? {msg} [{keys}]: ").strip().lower()
            except EOFError:
                return None
            if r in options:
                return r
            print(f"    {keys} 중 하나를 입력하세요")


# ───────────────────────── 1. USB ─────────────────────────

USB_IDS = {
    "046d:08e5": "Logitech C920 카메라", "046d:082d": "Logitech C920 카메라",
    "10c4:ea60": "CP210x (라이다 USB 어댑터)",
    "2341:0042": "Arduino Mega 2560", "2341:0010": "Arduino Mega 2560", "2a03:0042": "Arduino Mega 2560",
    "1a86:7523": "CH340 (호환 아두이노)",
}


def find_serial(kind, given):
    if given:
        return given
    links = {"arduino": "/dev/arduino", "lidar": "/dev/lidar"}       # 99-cle53.rules 를 설치했다면
    if os.path.exists(links[kind]):
        return links[kind]
    byid = glob.glob("/dev/serial/by-id/*")
    for p in byid:
        n = os.path.basename(p).lower()
        if kind == "arduino" and ("arduino" in n or "2341" in n or "ch340" in n or "1a86" in n):
            return p
        if kind == "lidar" and ("cp210" in n or "silicon_labs" in n):
            return p
    fallback = sorted(glob.glob("/dev/ttyACM*")) if kind == "arduino" else sorted(glob.glob("/dev/ttyUSB*"))
    return fallback[0] if fallback else None


def check_usb(args):
    header("1. USB 장치 인식")
    try:
        out = subprocess.run(["lsusb"], capture_output=True, text=True, timeout=5).stdout
    except (FileNotFoundError, subprocess.TimeoutExpired):
        out = ""
        record("usb", "lsusb", WARN, "lsusb 를 실행할 수 없음", "sudo apt install usbutils")
    found = {}
    for line in out.splitlines():
        for vid, name in USB_IDS.items():
            if f"ID {vid}" in line:
                found[name] = found.get(name, 0) + 1
    if out:
        cams = found.get("Logitech C920 카메라", 0)
        record("usb", "C920 카메라", PASS if cams >= 2 else (WARN if cams == 1 else FAIL),
               f"{cams}대 인식", "카메라 USB 선을 다시 꽂거나 다른 포트로")
        lid = found.get("CP210x (라이다 USB 어댑터)", 0)
        record("usb", "라이다 USB 어댑터(CP210x)", PASS if lid else FAIL, "인식됨" if lid else "없음",
               "라이다 어댑터 보드와 USB 선 확인 (어댑터의 LED 가 켜지는지)")
        ard = found.get("Arduino Mega 2560", 0) + found.get("CH340 (호환 아두이노)", 0)
        record("usb", "아두이노", PASS if ard else FAIL, "인식됨" if ard else "없음", "USB 선 확인 (충전 전용 선이면 안 됨)")

    groups = subprocess.run(["id", "-nG"], capture_output=True, text=True).stdout.split()
    for kind, given in (("arduino", args.arduino), ("lidar", args.lidar)):
        p = find_serial(kind, given)
        name = "아두이노 포트" if kind == "arduino" else "라이다 포트"
        if not p:
            record("usb", name, FAIL, "포트 없음", "선을 꽂은 뒤 ls /dev/ttyACM* /dev/ttyUSB* 로 확인")
            continue
        real = os.path.realpath(p)
        if not os.access(real, os.R_OK | os.W_OK):
            record("usb", name, FAIL, f"{p} 권한 없음",
                   "sudo usermod -aG dialout $USER 후 로그아웃·로그인" if "dialout" not in groups else "sudo chmod a+rw " + real)
        else:
            record("usb", name, PASS, f"{p}" + (f" → {real}" if real != p else ""))


# ───────────────────────── 아두이노 연결 ─────────────────────────

class WrongFirmware(Exception):
    pass


class Arduino:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.1)

    def wait_ready(self, timeout=5.0):
        """보드가 열리면서 재부팅됨 → 준비 메시지를 기다림. 다른 스케치가 올라가 있으면 알려줌"""
        t0 = time.time()
        other = None
        while time.time() - t0 < timeout:
            line = self.s.readline().decode(errors="replace").strip()
            if "hw_check ready" in line:
                return
            if line.startswith("S,") or "drive firmware" in line:
                other = "cle53_drive.ino (주행 펌웨어)"
            elif line.startswith("pot=") or "조향 시험" in line:
                other = "steer_only.ino (조향 시험)"
            if other and time.time() - t0 > 2.5:
                raise WrongFirmware(other)
        r = self.cmd("PING", "PONG", 1.0)
        if r is None:
            raise WrongFirmware(other or "알 수 없는 스케치 (응답 없음)")

    def cmd(self, line, prefix, timeout):
        self.s.reset_input_buffer()
        self.s.write((line + "\n").encode())
        t0 = time.time()
        while time.time() - t0 < timeout:
            r = self.s.readline().decode(errors="replace").strip()
            if r.startswith(prefix + ",") or r == prefix:
                return r.split(",")[1:]
            if r.startswith("ERR"):
                raise RuntimeError(f"아두이노가 명령을 거부함: {line} → {r}")
        return None

    def stop(self):
        try:
            self.s.write(b"X\nSTOP\n")
        except Exception:
            pass

    def close(self):
        self.stop()
        self.s.close()


def open_arduino(args):
    port = find_serial("arduino", args.arduino)
    if not port:
        return None
    try:
        ard = Arduino(port)
    except serial.SerialException as e:
        msg = str(e)
        fix = ("아두이노 IDE 의 시리얼 모니터를 닫고, ros2 launch 로 띄운 serial_bridge 노드도 끄기 (Ctrl+C)"
               if "busy" in msg.lower() or "16" in msg else "포트 이름·권한 확인")
        record("arduino", "아두이노 연결", FAIL, msg, fix)
        return None
    try:
        ard.wait_ready()
    except WrongFirmware as e:
        record("arduino", "점검 스케치", FAIL, f"지금 올라가 있는 것: {e}",
               "아두이노 IDE 로 arduino/hw_check/hw_check.ino 를 업로드한 뒤 다시 실행 (점검 후 cle53_drive.ino 를 다시 올리기)")
        ard.s.close()
        return None
    record("arduino", "점검 스케치 응답", PASS, port)
    return ard


# ───────────────────────── 2. 초음파 ─────────────────────────

def us_rounds(ard, n):
    rows = []
    for _ in range(n):
        r = ard.cmd("US", "US", 2.0)
        if r and len(r) == 6:
            rows.append([int(x) for x in r])
    return rows


def med_valid(vals):
    v = [x for x in vals if x > 0]
    return (statistics.median(v) if v else None), v


def check_ultrasonic(ard, ask):
    header("2. 초음파 센서 6개")
    rows = us_rounds(ard, 8)
    if not rows:
        record("us", "초음파 읽기", FAIL, "아두이노가 값을 안 보냄", "스케치·연결 확인")
        return
    base = []
    for i in range(6):
        col = [r[i] for r in rows]
        m, v = med_valid(col)
        base.append(m)
        rate = len(v) / len(col)
        if not v:
            record("us", US_NAMES[i], WARN, "반사 없음 (앞 5m 안에 물체가 없으면 정상)",
                   "아래 손 대기 시험으로 확인. 그래도 없으면 VCC·GND·TRIG/ECHO 선")
        elif m <= 3:
            record("us", US_NAMES[i], WARN, f"{m:.0f}cm: 너무 가까움", "센서 앞을 차체나 범퍼가 가리는지, 센서 각도 확인")
        else:
            spread = max(v) - min(v)
            st = PASS if (rate >= 0.75 and spread <= 10) else WARN
            record("us", US_NAMES[i], st, f"{m:.0f}cm, 성공 {rate*100:.0f}%, 흔들림 {spread}cm",
                   "값이 흔들림: 비스듬한 면·천 같은 흡음 물체를 피하거나 선 접촉 확인")

    if not ask.interactive:
        return
    print("\n  손 대기 시험: 센서마다 손바닥을 10~20cm 앞에 대면 '그 센서만' 줄어들어야 함")
    print("  (다른 센서가 반응하면 커넥터가 바뀐 것)")
    for i in range(6):
        if not ask.enter(f"{US_NAMES[i]} 센서 앞 10~20cm 에 손바닥을 대세요 (다른 센서 앞은 비워 두기)"):
            record("us", f"{US_NAMES[i]} 손 대기", SKIP)
            continue
        hand = us_rounds(ard, 4)
        meds = [med_valid([r[j] for r in hand])[0] for j in range(6)]
        responded = [j for j in range(6) if meds[j] is not None and meds[j] <= 30
                     and (base[j] is None or meds[j] < base[j] * 0.7)]
        got = ", ".join(f"S{j+1}={meds[j]:.0f}cm" for j in responded) or "없음"
        if responded == [i]:
            record("us", f"{US_NAMES[i]} 손 대기", PASS, f"{meds[i]:.0f}cm 로 반응")
        elif i in responded:
            record("us", f"{US_NAMES[i]} 손 대기", WARN, f"반응한 센서: {got}",
                   "옆 센서도 같이 반응: 손이 너무 넓었거나 두 센서가 같은 방향을 봄")
        elif responded:
            others = ", ".join(f"S{j+1}" for j in responded)
            pins = " · ".join(f"S{j+1}=D{24+2*j}/D{25+2*j}" for j in [i] + responded)
            record("us", f"{US_NAMES[i]} 손 대기", FAIL, f"S{i+1} 대신 {others} 가 반응",
                   f"선이 서로 바뀜 ({pins}, TRIG/ECHO) → 아두이노 쪽 선을 맞바꾸기")
        else:
            record("us", f"{US_NAMES[i]} 손 대기", FAIL, "아무 센서도 반응 안 함",
                   f"S{i+1}: TRIG→D{24+2*i}, ECHO→D{25+2*i}, VCC(5V)·GND 확인. TRIG 와 ECHO 가 바뀌었을 수 있음")


# ───────────────────────── 3. 조향 센서 잡음 ─────────────────────────

def check_pot(ard):
    header("3. 조향 회전 센서 (가변저항)")
    r = ard.cmd("POTN,300", "POTN", 3.0)
    if not r:
        record("pot", "센서 읽기", FAIL, "응답 없음")
        return None
    mn, mx, mean, std = int(r[0]), int(r[1]), float(r[2]), float(r[3])
    rng = mx - mn
    detail = f"평균 {mean:.0f}, 범위 {mn}~{mx} (흔들림 {rng}), 표준편차 {std:.1f}"
    if mean < 5 or mean > 1018:
        record("pot", "센서 값", FAIL, detail,
               "0 근처 = OUT 선이나 VCC 가 빠짐, 1023 근처 = GND 가 빠짐. 모듈 OUT→A0, VCC→5V, GND→GND 확인")
        return None
    if rng <= 8:
        record("pot", "센서 잡음", PASS, detail)
    elif rng <= 25:
        record("pot", "센서 잡음", WARN, detail, "조금 흔들림: 점퍼선을 꽉 꽂고, 센서 GND 를 아두이노 GND 에 직접 연결")
    else:
        record("pot", "센서 잡음", FAIL, detail,
               "크게 튐(선이 떠 있음): GND·VCC 헐거움, 허브 GND 와 아두이노 GND 가 이어졌는지 확인. 고칠 때까지 조향 시험 중지")
        return None
    return mean


# ───────────────────────── 4. 조향 ─────────────────────────

def check_steering(ard, ask, allow_motion, pot_ok):
    header("4. 조향 모터 + 센서")
    r = ard.cmd("CAL", "CAL", 1.0)
    cal = None
    if r and r[0] == "1":
        L, C, R, D = (int(x) for x in r[1:5])
        cal = (L, C, R, D)
        problems = []
        if (C - L) * (R - C) <= 0:
            problems.append("가운데 값이 좌우 끝 사이에 없음")
        if abs(R - L) < 100:
            problems.append(f"좌우 차이 {abs(R-L)} (100 미만)")
        if min(L, R) < 10 or max(L, R) > 1013:
            problems.append("끝 값이 0/1023 에 닿음")
        record("steer", "저장된 보정값", WARN if problems else PASS,
               f"왼쪽 {L}, 가운데 {C}, 오른쪽 {R}, 방향 {D}" + (" / " + ", ".join(problems) if problems else ""),
               "steer_only.ino 로 다시 보정 (d → R, C, L → w)")
    else:
        record("steer", "저장된 보정값", WARN, "없음",
               "steer_only.ino 를 올려 d → R, C, L → w 로 저장한 뒤 이 스케치를 다시 올리기 (값은 유지됨)")

    if not allow_motion or pot_ok is None:
        record("steer", "조향 움직임 시험", SKIP, "센서 이상" if pot_ok is None else "움직임 시험 끔")
        return
    if not ask.enter("조향 바퀴가 움직입니다. 바퀴·핸들 주변에서 손을 치우세요"):
        record("steer", "조향 움직임 시험", SKIP)
        return

    # (1) 짧게 밀어 보고 방향 확인 (보정값 방향이 틀리면 끝까지 달려가는 것 방지)
    a = ard.cmd("MOT,S,150,150", "MOT", 2.0)
    b = ard.cmd("MOT,S,-150,150", "MOT", 2.0)
    if not a or not b:
        record("steer", "조향 모터", FAIL, "응답 없음")
        return
    if a[5] == "FAULT" or b[5] == "FAULT":
        record("steer", "조향 모터", FAIL, "움직이는 중 센서 값 이상", "센서 선이 움직일 때 빠지는지 확인")
        return
    delta = int(a[2]) - int(a[1])
    back = int(b[2]) - int(b[1])
    if abs(delta) < 3:
        moved = ask.choice("방금 조향 바퀴가 조금이라도 움직였나요?", ["y", "n"])
        if moved == "y":
            record("steer", "모터-센서 연동", FAIL, f"모터는 돌았는데 센서 변화 {delta}",
                   "센서 축이 조향축과 안 맞물림: 이음쇠가 헛돌거나 빠졌는지 확인")
        else:
            record("steer", "조향 모터", FAIL, f"센서 변화 {delta}",
                   "모터가 안 돎: SMPS 전원, MD3 의 PWM(D9)·IN1(D22)·IN2(D23), 드라이버 출력선 확인")
        return
    meas_dir = 1 if delta > 0 else -1
    record("steer", "모터-센서 연동", PASS, f"+150 으로 0.15초 → 센서 {delta:+d}, 되돌리기 {back:+d}")

    if not cal:
        record("steer", "왼쪽·가운데·오른쪽 이동", SKIP, "보정값 없음")
        return
    L, C, R, D = cal
    if D != meas_dir:
        record("steer", "보정 방향", FAIL, f"저장된 방향 {D}, 실제 {meas_dir}",
               "모터 선(+/−)을 바꿨거나 센서를 다시 끼움 → steer_only.ino 로 d 부터 다시 보정")
        return
    m = 15
    left_t = L + (m if C > L else -m)
    right_t = R + (m if C > R else -m)
    plan = [("가운데", C), ("왼쪽 끝", left_t), ("가운데", C), ("오른쪽 끝", right_t), ("가운데", C)]
    for step, (name, tgt) in enumerate(plan):
        g = ard.cmd(f"GOTO,{tgt},{D},2500", "GOTO", 4.0)
        if not g:
            record("steer", f"→ {name}", FAIL, "응답 없음")
            return
        res, final, ms = g[0], int(g[1]), int(g[2])
        err = final - tgt
        if res == "OK":
            record("steer", f"→ {name} ({tgt})", PASS if ms < 1500 else WARN, f"{ms}ms, 오차 {err:+d}",
                   "느림: 걸림이 있거나 STEER_MIN_PWM 이 낮음")
        elif res == "FAULT":
            record("steer", f"→ {name} ({tgt})", FAIL, "센서 값 이상으로 정지", "센서 선 확인")
            return
        else:
            record("steer", f"→ {name} ({tgt})", FAIL, f"2.5초 안에 못 감, 멈춘 곳 {final} (오차 {err:+d})",
                   "기계적으로 걸림, 모터 힘 부족(MIN_PWM↑), 또는 보정값이 실제 끝보다 바깥")
            ard.cmd(f"GOTO,{C},{D},2500", "GOTO", 4.0)
            return
        if name == "왼쪽 끝":
            ans = ask.choice("앞바퀴가 운전석 기준 '왼쪽'으로 꺾였나요?", ["y", "n"])
            if ans == "n":
                record("steer", "좌우 확인", FAIL, "왼쪽 명령에 오른쪽으로 꺾임",
                       "보정 때 R 과 L 을 바꿔 저장함 → steer_only.ino 에서 R(오른쪽 끝), L(왼쪽 끝) 다시 저장")
            elif ans == "y":
                record("steer", "좌우 확인", PASS, "왼쪽 명령 → 왼쪽")
        if step == 0:
            ans = ask.choice("앞바퀴가 똑바로(가운데) 있나요?", ["y", "n"])
            if ans == "n":
                record("steer", "가운데 확인", WARN, "가운데 값에서 바퀴가 비뚤어짐",
                       "steer_only.ino 에서 바퀴를 똑바로 맞추고 C → w 로 가운데만 다시 저장")
    pot_dir = 1 if R >= L else -1
    inv = "false" if D == pot_dir else "true"
    record("steer", "cle53_drive.ino 설정", PASS,
           f"STEER_CALIBRATED=true, POT_LEFT={L}, POT_CENTER={C}, POT_RIGHT={R}, MOT_S invert={inv}")


# ───────────────────────── 5. 뒷바퀴 ─────────────────────────

def check_drive(ard, ask, allow_motion):
    header("5. 뒷바퀴 모터 (MD1 왼쪽, MD2 오른쪽)")
    if not allow_motion:
        record("drive", "뒷바퀴 시험", SKIP, "움직임 시험 끔")
        return
    if not ask.enter("뒷바퀴가 1.5초씩 돕니다. 차를 받침대에 올려 뒷바퀴를 바닥에서 띄우세요"):
        record("drive", "뒷바퀴 시험", SKIP)
        return
    lines = []
    for ch, name, pins in (("L", "왼쪽 뒷바퀴", (2, 3, 4)), ("R", "오른쪽 뒷바퀴", (5, 6, 7))):
        print(f"\n  {name}를 + 방향으로 돌립니다…")
        r = ard.cmd(f"MOT,{ch},120,1500", "MOT", 4.0)
        if not r:
            record("drive", name, FAIL, "응답 없음")
            continue
        ans = ask.choice(f"{name}가 어떻게 돌았나요?  f=앞으로(전진)  b=뒤로  o=반대쪽 바퀴가 돎  x=안 돎",
                         ["f", "b", "o", "x"])
        motor = "MOT_L" if ch == "L" else "MOT_R"
        if ans == "f":
            record("drive", name, PASS, "전진 방향 맞음")
            lines.append(f"MotorPins {motor} = {{{pins[0]}, {pins[1]}, {pins[2]}, false}};")
        elif ans == "b":
            record("drive", name, PASS, "돌긴 하지만 방향 반대 → invert 를 true 로")
            lines.append(f"MotorPins {motor} = {{{pins[0]}, {pins[1]}, {pins[2]}, true}};")
        elif ans == "o":
            record("drive", name, FAIL, "다른 쪽 바퀴가 돎",
                   "MD1 과 MD2 의 모터 출력선(또는 핀 D2~D7)이 서로 바뀜 → 선을 바꾸기")
        elif ans == "x":
            record("drive", name, FAIL, "안 돎",
                   f"모터 SMPS 전원, 드라이버 PWM(D{pins[0]})·IN1(D{pins[1]})·IN2(D{pins[2]}), 드라이버→모터 선 확인")
    if lines:
        print("\n  cle53_drive.ino 에 넣을 줄:")
        for l in lines:
            print("    " + l)
        record("drive", "cle53_drive.ino 설정", PASS, " / ".join(lines))


# ───────────────────────── 6. 라이다 (RPLIDAR A1) ─────────────────────────

class RPLidar:
    """sllidar_ros2 없이 직접 읽는 최소 구현 (A1M8, 115200bps)"""

    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.05)
        self.motor(True)
        self.buf = b""

    def motor(self, on):
        try:
            self.s.dtr = not on     # A1 USB 어댑터: DTR 을 끄면 모터가 돎
        except (OSError, serial.SerialException):
            pass                    # 일부 어댑터는 DTR 제어가 없음 (모터가 항상 돎)

    def send(self, cmd):
        self.s.write(bytes([0xA5, cmd]))

    def descriptor(self, timeout=1.5):
        t0 = time.time()
        data = b""
        while time.time() - t0 < timeout:
            data += self.s.read(64)
            i = data.find(b"\xA5\x5A")
            if i >= 0 and len(data) >= i + 7:
                d = data[i:i + 7]
                self.buf = data[i + 7:]
                ln = int.from_bytes(d[2:6], "little") & 0x3FFFFFFF
                return ln, d[6]
        return None

    def payload(self, n, timeout=1.0):
        t0 = time.time()
        while len(self.buf) < n and time.time() - t0 < timeout:
            self.buf += self.s.read(n - len(self.buf))
        p, self.buf = self.buf[:n], self.buf[n:]
        return p if len(p) == n else None

    def stop(self):
        self.send(0x25)
        time.sleep(0.05)
        self.s.reset_input_buffer()
        self.buf = b""

    def health(self):
        self.stop()
        self.send(0x52)
        d = self.descriptor()
        return self.payload(3) if d else None

    def info(self):
        self.stop()
        self.send(0x50)
        d = self.descriptor()
        return self.payload(20) if d else None

    def scan(self, seconds):
        """(각도°, 거리mm, 품질, 새 바퀴 시작 여부) 목록"""
        self.stop()
        self.send(0x20)
        if not self.descriptor():
            return None
        pts = []
        t0 = time.time()
        raw = self.buf
        while time.time() - t0 < seconds:
            raw += self.s.read(1000)
            i = 0
            while len(raw) - i >= 5:
                b0, b1, b2, b3, b4 = raw[i:i + 5]
                s, ns = b0 & 1, (b0 >> 1) & 1
                if s == ns or not (b1 & 1):          # 맞지 않는 바이트 → 한 칸 밀어 다시 맞춤
                    i += 1
                    continue
                ang = ((b2 << 7) | (b1 >> 1)) / 64.0
                dist = (b3 | (b4 << 8)) / 4.0
                pts.append((ang % 360.0, dist, b0 >> 2, s == 1))
                i += 5
            raw = raw[i:]
        self.stop()
        return pts

    def close(self):
        try:
            self.stop()
            self.motor(False)
        finally:
            self.s.close()


def lidar_bins(pts, width=2):
    """각도 bin 별 최소 거리(mm). 반사 없음은 None"""
    nb = int(360 / width)
    best = [None] * nb
    for a, d, q, _ in pts:
        if d <= 0 or q == 0:
            continue
        k = int(a // width) % nb
        if best[k] is None or d < best[k]:
            best[k] = d
    return best


def circ_mean(angles_w):
    sx = sum(w * math.cos(math.radians(a)) for a, w in angles_w)
    sy = sum(w * math.sin(math.radians(a)) for a, w in angles_w)
    return math.degrees(math.atan2(sy, sx)) % 360.0


def ranges_text(idx, width):
    """연속된 bin 묶음을 '30~50°' 처럼"""
    if not idx:
        return "없음"
    idx = sorted(idx)
    groups, start, prev = [], idx[0], idx[0]
    for k in idx[1:] + [None]:
        if k is not None and k == prev + 1:
            prev = k
            continue
        groups.append(f"{start*width}~{(prev+1)*width}°")
        if k is not None:
            start = prev = k
    return ", ".join(groups)


def check_lidar(args, ask, outdir):
    header("6. 라이다 (RPLIDAR A1)")
    port = find_serial("lidar", args.lidar)
    if not port:
        record("lidar", "라이다 포트", FAIL, "없음", "어댑터 USB 연결 확인")
        return
    try:
        lid = RPLidar(port)
    except serial.SerialException as e:
        record("lidar", "라이다 연결", FAIL, str(e), "sllidar_ros2 노드가 켜져 있으면 끄기 (Ctrl+C)")
        return
    try:
        time.sleep(1.5)                 # 모터가 돌기 시작할 시간
        h = lid.health()
        if not h:
            record("lidar", "라이다 응답", FAIL, f"{port} 에서 응답 없음",
                   "다른 프로그램이 포트를 쓰는지, 어댑터-라이다 사이 5핀 선, 어댑터 스위치 확인")
            return
        st = {0: PASS, 1: WARN, 2: FAIL}.get(h[0], FAIL)
        record("lidar", "라이다 상태", st, f"상태 {['정상','경고','오류'][min(h[0],2)]}, 오류코드 {h[1] | (h[2]<<8)}",
               "오류면 USB 를 뽑았다 다시 꽂아 재시작")
        inf = lid.info()
        if inf:
            record("lidar", "라이다 정보", PASS,
                   f"모델 {inf[0]}, 펌웨어 {inf[2]}.{inf[1]:02d}, 하드웨어 {inf[3]}, 시리얼 {inf[4:].hex().upper()[:8]}…")
        pts = lid.scan(3.0)
        if not pts:
            record("lidar", "스캔", FAIL, "스캔 데이터 없음", "모터가 도는지(소리) 확인. 안 돌면 어댑터 전원 부족 → USB 직결")
            return
        revs = sum(1 for p in pts if p[3])
        valid = [p for p in pts if p[1] > 0]
        hz = revs / 3.0
        ppr = len(pts) / max(revs, 1)
        st = PASS if (4 <= hz <= 12 and ppr >= 200) else WARN
        record("lidar", "스캔 속도", st, f"{hz:.1f}회전/초, 한 바퀴 {ppr:.0f}점, 유효 {len(valid)/len(pts)*100:.0f}%",
               "회전이 느리면 USB 전원 부족(허브 대신 노트북에 직결) 또는 모터 이상")

        width = 10
        bins = lidar_bins(pts, width)
        near = [k for k, d in enumerate(bins) if d is not None and d < 200]
        empty = [k for k, d in enumerate(bins) if d is None]
        record("lidar", "20cm 안이 막힌 방향(차체·범퍼로 추정)", WARN if near else PASS, ranges_text(near, width),
               "이 각도는 코드에서 무시(self-mask)해야 함. 기록해 두기")
        record("lidar", "반사가 없는 방향", PASS if len(empty) < 9 else WARN, ranges_text(empty, width),
               "넓게 비면 그쪽이 막혔거나 아주 멀리 트인 공간. 라이다가 수평인지 확인")
        base2 = lidar_bins(pts, 2)
        with open(os.path.join(outdir, "lidar_scan.csv"), "w") as f:
            f.write("angle_deg,dist_mm,quality\n")
            for a, d, q, _ in pts:
                f.write(f"{a:.2f},{d:.0f},{q}\n")

        if ask.enter("차량 '정면' 방향, 라이다에서 30~60cm 앞에 상자나 다리를 두세요 (다른 물체는 1m 밖으로)"):
            pts2 = lid.scan(2.0) or []
            now2 = lidar_bins(pts2, 2)
            hits = []
            for k, (b, n) in enumerate(zip(base2, now2)):
                if n is not None and 200 <= n <= 800 and (b is None or n < b - 250):
                    hits.append((k * 2 + 1, 1.0))
            if len(hits) >= 2:
                ang = circ_mean(hits)
                off = ang if ang <= 180 else ang - 360
                record("lidar", "정면 방향", PASS,
                       f"차량 정면 = 라이다 각도 {ang:.0f}° (보정값 {off:+.0f}°, 각도는 시계 방향으로 증가)",
                       "")
                print(f"         → 코드에서 라이다 각도에서 {off:+.0f}° 를 빼면 0° 가 차량 정면")
            else:
                record("lidar", "정면 방향", WARN, "새 물체를 못 찾음",
                       "물체를 30~60cm 로, 라이다 높이(약 27cm)에 걸리게 다시 두고 재시도")
        else:
            record("lidar", "정면 방향", SKIP)
    finally:
        lid.close()


# ───────────────────────── 7. 카메라 ─────────────────────────

def list_cameras():
    cams, others = [], []
    for d in sorted(glob.glob("/sys/class/video4linux/video*"), key=lambda p: int(p.rsplit("video", 1)[1])):
        dev = "/dev/" + os.path.basename(d)
        try:
            name = open(os.path.join(d, "name")).read().strip()
            index = int(open(os.path.join(d, "index")).read().strip())
        except (OSError, ValueError):
            continue
        if index != 0:              # 0 번만 실제 영상 (나머지는 메타데이터 노드)
            continue
        path = next((p for p in glob.glob("/dev/v4l/by-path/*") if os.path.realpath(p) == dev), "")
        (cams if "c920" in name.lower() else others).append((dev, name, path))
    return cams, others


def frame_stats(frames):
    """밝기 평균, 화면 대비(표준편차), 연속 프레임 차이"""
    import numpy as np
    g = [f.mean(axis=2) if f.ndim == 3 else f for f in frames]
    bright = float(np.mean([x.mean() for x in g]))
    contrast = float(np.mean([x.std() for x in g]))
    diffs = [float(np.abs(a.astype(np.int16) - b.astype(np.int16)).mean()) for a, b in zip(g, g[1:])]
    return bright, contrast, (max(diffs) if diffs else 0.0)


def check_cameras(args, ask, outdir):
    header("7. 카메라 2대 (동시에)")
    try:
        import cv2
        import numpy as np
    except ImportError:
        record("cam", "OpenCV", FAIL, "cv2 없음", "pip3 install opencv-python numpy")
        return
    cams, others = list_cameras()
    for dev, name, _ in others:
        print(f"  (참고) {dev}: {name} — 노트북 내장 카메라 등, 점검 대상 아님")
    if not cams:
        record("cam", "C920 찾기", FAIL, "C920 영상 장치 없음", "카메라 USB 연결 확인 (lsusb 에 046d:08e5 가 보여야 함)")
        return
    record("cam", "C920 찾기", PASS if len(cams) >= 2 else WARN, ", ".join(c[0] for c in cams),
           "2대 중 1대만 보임: 선·포트 확인")

    caps = []
    for dev, name, path in cams:
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            record("cam", dev, FAIL, "열 수 없음", "다른 프로그램(camera_node, cheese 등)이 사용 중인지 확인")
            continue
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # USB2 하나에 2대 → 압축 영상 필수
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.cam_width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.cam_height)
        cap.set(cv2.CAP_PROP_FPS, 30)
        caps.append((dev, path, cap))
    if not caps:
        return

    for _ in range(10):                                  # 노출 맞추는 시간
        for _, _, c in caps:
            c.read()
    frames = {dev: [] for dev, _, _ in caps}
    fails = {dev: 0 for dev, _, _ in caps}
    t0 = time.time()
    while time.time() - t0 < 3.0:
        for _, _, c in caps:
            c.grab()                                     # 두 대를 거의 동시에 찍음
        for dev, _, c in caps:
            ok, f = c.retrieve()
            if ok and f is not None:
                frames[dev].append(f)
            else:
                fails[dev] += 1
    dt = time.time() - t0

    shots = []
    for dev, path, c in caps:
        fs = frames[dev]
        fcc = int(c.get(cv2.CAP_PROP_FOURCC))
        fcc_s = "".join(chr((fcc >> (8 * i)) & 0xFF) for i in range(4)).strip() or "?"
        w, h = int(c.get(cv2.CAP_PROP_FRAME_WIDTH)), int(c.get(cv2.CAP_PROP_FRAME_HEIGHT))
        c.release()
        if not fs:
            record("cam", dev, FAIL, f"프레임 0장 (실패 {fails[dev]})",
                   "USB 대역폭 부족 가능: 두 카메라를 다른 USB 포트(가능하면 다른 컨트롤러)에 꽂기")
            continue
        fps = len(fs) / dt
        bright, contrast, motion = frame_stats(fs[-15:])
        st = PASS if fps >= 20 else (WARN if fps >= 10 else FAIL)
        tag = os.path.basename(path) if path else dev
        record("cam", f"{dev} 속도", st, f"{fps:.1f}fps, {w}x{h} {fcc_s}, 위치 {tag}",
               "느림: 조명이 어두우면 C920 이 노출을 늘려 fps 가 떨어짐 / USB 대역폭 (다른 포트로)")
        if bright < 15:
            record("cam", f"{dev} 영상", FAIL, f"거의 검은 화면 (밝기 {bright:.0f})", "렌즈 덮개·가림 확인")
        elif contrast < 5:
            record("cam", f"{dev} 영상", WARN, f"화면이 한 가지 색 (대비 {contrast:.1f})", "렌즈 앞이 가려졌거나 초점이 크게 어긋남")
        else:
            record("cam", f"{dev} 영상", PASS, f"밝기 {bright:.0f}/255, 대비 {contrast:.0f}")
        fn = os.path.join(outdir, f"cam_{os.path.basename(dev)}.jpg")
        cv2.imwrite(fn, fs[-1])
        shots.append(fs[-1])
        print(f"         사진 저장: {fn}")
    if len(shots) >= 2:
        hh = min(s.shape[0] for s in shots)
        both = np.hstack([cv2.resize(s, (int(s.shape[1] * hh / s.shape[0]), hh)) for s in shots])
        cv2.imwrite(os.path.join(outdir, "cam_both.jpg"), both)
    if len(cams) >= 2:
        print("  카메라 위치(by-path)를 params.yaml 에 적으면 꽂는 순서가 바뀌어도 앞/뒤 카메라가 안 섞임")


# ───────────────────────── 요약 ─────────────────────────

def summary(outdir):
    header("요약")
    n = {s: sum(1 for r in RESULTS if r["status"] == s) for s in (PASS, WARN, FAIL, SKIP)}
    print(f"  통과 {n[PASS]}  주의 {n[WARN]}  실패 {n[FAIL]}  건너뜀 {n[SKIP]}")
    bad = [r for r in RESULTS if r["status"] in (FAIL, WARN)]
    if bad:
        print("\n  고칠 것 (실패 먼저):")
        for r in sorted(bad, key=lambda r: r["status"] != FAIL):
            print(f"   {ICON[r['status']]} [{r['section']}] {r['item']}: {r['detail']}")
            if r["fix"]:
                print(f"            → {r['fix']}")
    conf = [r for r in RESULTS if r["item"] == "cle53_drive.ino 설정"]
    if conf:
        print("\n  cle53_drive.ino 에 반영할 값:")
        for r in conf:
            print("   " + r["detail"])
    print("\n  ※ 점검이 끝나면 아두이노에 cle53_drive.ino 를 다시 업로드하세요.")
    with open(os.path.join(outdir, "report.json"), "w") as f:
        json.dump(RESULTS, f, ensure_ascii=False, indent=1)
    with open(os.path.join(outdir, "report.txt"), "w") as f:
        for r in RESULTS:
            f.write(f"{r['status']:5} [{r['section']}] {r['item']}: {r['detail']}" + (f"  → {r['fix']}" if r["fix"] else "") + "\n")
    print(f"\n  결과 파일: {outdir}/report.txt")
    return 1 if n[FAIL] else 0


def main():
    ap = argparse.ArgumentParser(description="CLE53 하드웨어 전체 점검")
    ap.add_argument("--arduino", help="아두이노 포트 (기본: 자동, 보통 /dev/ttyACM0)")
    ap.add_argument("--lidar", help="라이다 포트 (기본: 자동, 보통 /dev/ttyUSB0)")
    ap.add_argument("--only", help="일부만: " + ",".join(SECTIONS))
    ap.add_argument("--auto", action="store_true", help="질문 없이 (모터 시험·손 대기 시험 생략)")
    ap.add_argument("--no-motion", action="store_true", help="모터를 움직이는 시험 생략")
    ap.add_argument("--cam-width", type=int, default=640)
    ap.add_argument("--cam-height", type=int, default=480)
    args = ap.parse_args()

    only = set(args.only.split(",")) if args.only else set(SECTIONS)
    unknown = only - set(SECTIONS)
    if unknown:
        ap.error("--only 에 쓸 수 있는 것: " + ",".join(SECTIONS))
    ask = Asker(not args.auto)
    allow_motion = not args.auto and not args.no_motion
    outdir = os.path.join("hw_check_out", datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(outdir, exist_ok=True)
    print("CLE53 하드웨어 점검 — 결과 폴더:", outdir)
    if allow_motion:
        print("※ 모터 시험이 있습니다. 비상시 Ctrl+C (모든 모터가 멈춤). 바퀴는 띄워 두세요.")

    ard = None
    try:
        if "usb" in only:
            check_usb(args)
        if only & {"us", "pot", "steer", "drive"}:
            header("아두이노 연결")
            ard = open_arduino(args)
        if ard:
            if "us" in only:
                check_ultrasonic(ard, ask)
            pot = check_pot(ard) if (only & {"pot", "steer"}) else None
            if "steer" in only:
                check_steering(ard, ask, allow_motion, pot)
            if "drive" in only:
                check_drive(ard, ask, allow_motion)
            ard.close()
            ard = None
        if "lidar" in only:
            check_lidar(args, ask, outdir)
        if "cam" in only:
            check_cameras(args, ask, outdir)
    except KeyboardInterrupt:
        print("\n\n중단함 — 모터 정지")
    finally:
        if ard:
            ard.close()
    sys.exit(summary(outdir))


if __name__ == "__main__":
    main()
