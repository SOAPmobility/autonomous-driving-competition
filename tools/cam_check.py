# CLE53 카메라 확인 (C920 2대 동시)  —  실행: python3 cam_check.py
# 키: s = 사진 저장, q = 종료
import glob, os, time
import cv2
import numpy as np

W, H = 640, 480

# 1) C920 찾기 (노트북 내장 카메라는 뺌)
cams = []
for d in sorted(glob.glob("/sys/class/video4linux/video*")):
    dev = "/dev/" + os.path.basename(d)
    name = open(d + "/name").read().strip()
    index = open(d + "/index").read().strip()
    if index == "0" and "C920" in name:
        cams.append(dev)
print("찾은 C920:", cams if cams else "없음 (USB 연결 확인)")

# 2) 카메라 열기 (2대 동시라 MJPG 압축 필수)
caps = []
for dev in cams:
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        print(dev, "열 수 없음 (다른 프로그램이 쓰는 중?)")
        continue
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    cap.set(cv2.CAP_PROP_FPS, 30)
    caps.append((dev, cap))
if not caps:
    raise SystemExit("열린 카메라가 없습니다")

# 3) 화면에 나란히 표시
count = {dev: 0 for dev, _ in caps}
fps = {dev: 0.0 for dev, _ in caps}
t0 = time.time()
while True:
    tiles = []
    for dev, cap in caps:
        ok, frame = cap.read()
        if not ok:
            frame = np.zeros((H, W, 3), np.uint8)
            cv2.putText(frame, "NO FRAME", (20, H // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 2)
        else:
            count[dev] += 1
        frame = cv2.resize(frame, (W, H))
        bright = frame.mean()
        cv2.line(frame, (W // 2, 0), (W // 2, H), (0, 255, 255), 1)      # 가운데 십자선
        cv2.line(frame, (0, H // 2), (W, H // 2), (0, 255, 255), 1)
        cv2.putText(frame, f"{dev}  {fps[dev]:.1f} fps  bright {bright:.0f}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        tiles.append(frame)

    if time.time() - t0 >= 2.0:                                            # 2초마다 fps 계산
        for dev in count:
            fps[dev] = count[dev] / (time.time() - t0)
            count[dev] = 0
        print("  ".join(f"{d}: {f:.1f}fps" for d, f in fps.items()))
        t0 = time.time()

    cv2.imshow("CLE53 cameras", np.hstack(tiles))
    key = cv2.waitKey(1) & 0xFF
    if key == ord("q"):
        break
    if key == ord("s"):
        for (dev, _), img in zip(caps, tiles):
            fn = f"cam_{os.path.basename(dev)}.jpg"
            cv2.imwrite(fn, img)
            print("저장:", fn)

for _, cap in caps:
    cap.release()
cv2.destroyAllWindows()
