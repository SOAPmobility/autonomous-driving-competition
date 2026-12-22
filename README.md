# autonomous-driving-competition
2027 SKKU Autonomous driving competiton


- [통합 아키텍처](docs/ARCHITECTURE.md): 전체 구조, 미션별 계획, 오픈소스 조사, 정해야 할 것
- [설치와 실행](docs/SETUP.md): 빌드, 경기 모드 실행, 차 없이 시험하기, 함께 작업하는 법
- [실측값 채우기](docs/CALIBRATION.md): 조향, 크기, 센서 위치를 재서 한 파일에 넣는 법
- [ros2_ws 주행 스택](ros2_ws/README.md): 라이다 확인 화면, 점선·실선 인식, 장애물 회피 (`src/`의 cle53_* 패키지와 별개로 동작)

---

## BEV 카메라 수동 4점 POI 보정 도구 (`calibration/bev_poi_calibrator.py`)

BEV 카메라가 완전히 고정되지 않아 주행 전 각도가 틀어질 수 있는 환경에서, 별도의 차량 마커 없이 **기준 직사각형의 4개 POI(꼭짓점)**를 마우스로 지정해 호모그래피(Homography) 보정 행렬을 생성·저장하는 도구입니다.

### 필요 패키지
```bash
sudo apt install -y python3-opencv v4l-utils
```

### 실행 방법
```bash
# 기본 실행 (/dev/video4, 저장 경로: calibration/bev_homography.json)
python3 calibration/bev_poi_calibrator.py --device /dev/video4

# 해상도 및 저장 경로 직접 지정 예시
python3 calibration/bev_poi_calibrator.py \
  --device /dev/video4 \
  --width 640 --height 480 \
  --out-width 480 --out-height 480 \
  --config calibration/bev_homography.json
```

> 여러 대의 USB 카메라를 연결한 경우 `v4l2-ctl --list-devices` 또는 `ls -l /dev/v4l/by-path/`로 BEV 카메라 장치 경로를 먼저 확인하세요.

### 사용 순서
1. **왼쪽 원본 화면**에서 바닥 기준 직사각형의 꼭짓점 4개를 순서대로 좌클릭합니다.
   - `1:TL`(좌상) → `2:TR`(우상) → `3:BR`(우하) → `4:BL`(좌하)
   - *현장 팁*: 주행 전 차량 앞 트랙에 A4/A3 용지나 직사각형 보드(또는 트랙 차선 구간)를 임시로 두고 4점을 찍은 뒤 치우면 차량에 마커를 붙이지 않고도 보정할 수 있습니다.
2. **오른쪽 보정된 BEV 화면**의 격자(그리드)와 중앙 십자선을 보면서, 왼쪽 화면의 점을 **드래그**해 차선·직선이 반듯하게 수직/수평이 되도록 미세 조정합니다.
3. 필요 시 `f` 키로 오토포커스를 잠그고(`AF:OFF(Locked)`), `s` 키를 눌러 보정 결과를 JSON으로 저장합니다.
4. 다음 실행 시 기존 JSON 파일이 있으면 저장된 4점을 자동으로 불러와 바로 미세 조정할 수 있습니다.

### 단축키
| 키 / 조작 | 기능 |
| :--- | :--- |
| 마우스 좌클릭 / 드래그 | POI 4점 지정 (`TL → TR → BR → BL`) 및 기존 점 위치 미세 조정 |
| `s` | 현재 4점 좌표 및 3×3 Homography 행렬을 JSON으로 저장 |
| `g` | 오른쪽 BEV 화면의 정렬 확인용 그리드·십자선 ON/OFF |
| `[` / `]` | 보정된 BEV 화면의 4점 바깥 여백(마진) 축소 / 확대 (`0`: 여백 0%) |
| `f` | 카메라 오토포커스 잠금/해제 (`v4l2-ctl` 연동) |
| `z` / `r` | 마지막 점 취소 / 4점 전체 초기화 |
| `q` / `ESC` | 프로그램 종료 |

### 주행 코드에서 보정 행렬 적용 예시
```python
import json
import cv2
import numpy as np

with open("calibration/bev_homography.json", "r", encoding="utf-8") as f:
    cfg = json.load(f)

H = np.array(cfg["homography"], dtype=np.float32)
out_w, out_h = cfg["output_size"]

# 매 프레임 적용
bev_frame = cv2.warpPerspective(raw_frame, H, (out_w, out_h))
```
