> v0.2 통합 후보의 [새 안내](../../README_INTEGRATION.md)를 먼저 확인하세요. M 직접 구동은 통합 펌웨어에서 차단되었습니다.

# CLE53 자율주행 코드 v0.1 (차로 따라가기 1단계)

주최측(SKKUAutoLab) 두 저장소의 구조를 참고해서, **소스를 전부 볼 수 있게 새로 짠 코드**입니다.

- `2027-Gyeonggi-AutoDriving-Competition`: 시뮬레이터 교육용
- `ROS2-Based-Autonomous-Driving-SW-Camp`: 실차 교육용

두 저장소 모두 핵심 함수와 아두이노 펌웨어는 컴파일된 파일로만 제공돼서 내용을 볼 수 없습니다. 그래서 같은 흐름(카메라 → 차로 인식 → 위에서 본 시점 → 목표점 → 조향 → 시리얼)을 따르되 직접 구현했습니다. 우리 핀맵과 초음파 배치에 맞췄습니다.

```
camera_node ──camera/image_raw──▶ lane_detector_node ──lane/center──▶ lane_follower_node ──cmd/auto──┐
     │                         (lines: OpenCV 흰 선)                (퓨어 퍼슈트)                     │
     │                         (region: YOLO lane2 영역) ◀─detections─ yolov8_node(주최측)             ▼
     └─▶ recorder_node(녹화)                                teleop_key_node ──cmd/manual──▶ serial_bridge_node ──USB──▶ 아두이노
                                                             (m = 자율 시작/정지) ─auto/enable─▶      ◀── 초음파·조향센서
```

## 0. 들어 있는 것

| 파일 | 역할 |
|---|---|
| `arduino/cle53_drive/cle53_drive.ino` | 주행 펌웨어: 조향 위치 제어, 뒷바퀴 2개, 초음파 6개, 0.3초 워치독 |
| `cle53_driving/core/birdeye.py` | 카메라 영상 ↔ 바닥 좌표(m) ↔ 위에서 본 영상 변환 |
| `cle53_driving/core/lane.py` | 차로 중심 찾기 (흰 선 방식 / YOLO 영역 방식), 횡단보도 감지 |
| `cle53_driving/core/control.py` | 퓨어 퍼슈트 조향 + 곡선 감속 + 차선 놓침 처리 |
| `cle53_driving/core/protocol.py` | 노트북 ↔ 아두이노 메시지 형식 |
| `*_node.py` | ROS 2 노드 6개 (카메라, 차로 인식, 차로 따라가기, 시리얼, 키보드, 녹화) |
| `tools/calib_birdeye.py` | 위에서 본 시점 보정 도구 (ROS 없이 실행) |
| `tools/test_lane_offline.py` | 녹화한 사진으로 인식 시험 (차 없이 실행) |
| `config/params.yaml` | 모든 설정값 |
| `config/99-cle53.rules` | 장치 이름 고정(/dev/arduino, /dev/lidar) |

> **어제 만든 펌웨어와의 관계:** 이 코드는 `cle53_drive.ino` 펌웨어와 짝입니다. 어제 만든 펌웨어를 계속 쓰려면 `core/protocol.py`의 메시지 형식을 그 펌웨어에 맞게 고치면 됩니다.

## 1. 설치 (Ubuntu 22.04 + ROS 2 Humble)

`~/SOAP` 폴더 자체가 ROS 2 워크스페이스입니다 (패키지는 `~/SOAP/src/cle53_driving`).

```bash
sudo apt install -y python3-serial python3-opencv ros-humble-cv-bridge
cd ~/SOAP && source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select cle53_driving
source install/setup.bash
```

- 지금 기본값인 OpenCV 방식(`mode: lines`)은 `cle53_driving`만 빌드하면 됩니다.
- YOLO 방식(`mode: region`)을 쓸 때만, 주최측 저장소(https://github.com/SKKUAutoLab/2027-Gyeonggi-AutoDriving-Competition)의 `interfaces_pkg`, `camera_perception_pkg` 폴더를 `~/SOAP/src/` 에 복사한 뒤 `--packages-select interfaces_pkg camera_perception_pkg cle53_driving` 로 빌드합니다.
- 장치 이름 고정: `sudo cp ~/SOAP/src/cle53_driving/config/99-cle53.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger`

## 2. 아두이노 펌웨어 올리기와 조향 보정 (가장 먼저, 차를 받침대에 올리고)

1. Arduino IDE로 `arduino/steer_only/steer_only.ino`를 메가에 올리고, 시리얼 모니터를 115200bps, "새 줄"로 엽니다.
2. `d`로 모터 방향을 확인한 뒤, `r`/`l`로 움직이며 오른쪽 끝에서 `R`, 왼쪽 끝에서 `L`, 똑바로 놓고 `C`를 입력합니다.
3. **`w`로 저장**하고 `c`, `50`, `-50`으로 제대로 움직이는지 확인합니다.
4. `arduino/cle53_drive/cle53_drive.ino`를 올립니다. 저장한 보정값과 조향모터 방향을 **자동으로 읽습니다.** 코드에 값을 옮겨 적을 필요가 없습니다.
5. 시리얼 모니터에 `# 조향 보정(EEPROM): 왼쪽 …`이 나오고 `S,pot,...`의 마지막 숫자(flags)가 1이면 정상입니다. 2가 더해져 있으면 보정 안 됨, 4가 더해져 있으면 센서 이상이고, 이때는 조향이 움직이지 않으며 자율주행도 출발하지 않습니다.
6. 여기부터는 명령을 0.3초 안에 계속 보내야 해서 시리얼 모니터로는 어렵습니다. 4장의 **키보드 조종**(`teleop_key_node`)으로 확인합니다.
   - `x` → 바퀴가 가운데로, `d`를 5번 → 오른쪽 절반으로 가면 정상
   - `w`를 7~8번(PWM 70~80) → **두 뒷바퀴 모두 전진**해야 함. 거꾸로 도는 쪽은 펌웨어에서 그 모터의 `invert = true`
7. 조향이 목표를 지나쳐서 떨리면 `STEER_KP`를 낮추고, 느리면 높입니다. 안 움직이고 "웅" 소리만 나면 `STEER_MIN_PWM`을 높입니다.

## 3. 실측해서 `config/params.yaml`에 넣을 값

| 항목 | 재는 법 |
|---|---|
| `control.wheelbase` | 앞바퀴 중심 ~ 뒷바퀴 중심 거리 |
| `control.bumper_to_rear_axle` | 앞범퍼 끝 ~ 뒷바퀴 중심 거리 |
| `control.min_turn_radius` | 조향을 끝까지 꺾고 천천히 한 바퀴 돌았을 때, 뒷바퀴 축 가운데가 그린 원의 반경 |
| `bev.image_pts / ground_pts` | 아래 보정 도구 |

**위에서 본 시점 보정**
1. 차 앞 바닥에 테이프로 점 4개를 붙입니다. 차 가운데 기준 좌우 ±45cm, 앞범퍼에서 60cm와 160cm 지점입니다.
2. `ros2 run cle53_driving calib_birdeye --device /dev/video0` → 스페이스로 장면 고정 → 가까운 왼쪽, 가까운 오른쪽, 먼 오른쪽, 먼 왼쪽 순서로 클릭 → Enter
3. 출력된 두 줄을 `params.yaml`의 `bev:` 아래에 붙여 넣습니다.
4. 결과 창에서 차선이 세로로 곧게 서 있고 차로 폭이 격자(50cm) 1.7칸이면 성공입니다.
5. **카메라를 건드리면 다시 해야 합니다.** 그래서 카메라는 고정 지그로 단단히 묶어야 합니다.

## 4. 실행 순서

```bash
# 터미널 1: 주행 스택 (OpenCV 흰 선 방식, 녹화 포함)
ros2 launch cle53_driving drive.launch.py record:=true
# 터미널 2: 키보드 (w/s 속도, a/d 조향, x 가운데, space 정지, m 자율 시작/정지, r 녹화)
ros2 run cle53_driving teleop_key_node
# 터미널 3(선택): 인식 화면 보기
ros2 run rqt_image_view rqt_image_view /lane/debug
```

1. **수동 주행 확인:** `a`를 누르면 바퀴가 왼쪽으로 가야 합니다. 반대면 `serial_bridge_node.invert_steer: true`로 바꿉니다.
2. **영상 녹화:** `r`을 켜고 트랙을 여러 바퀴 돕니다. 일부러 좌우로 치우친 장면도 섞으세요. 사진은 `~/cle53_data/날짜시각/`에 저장됩니다.
3. **차 없이 인식 시험:** `ros2 run cle53_driving test_lane_offline --params ~/ws/src/cle53_driving/config/params.yaml --input ~/cle53_data/<폴더> --out ~/lane_check`
   인식률이 90% 넘을 때까지 `lane.min_contrast` 등을 조정합니다. 틀린 장면을 열어 보면 원인(반사, 그림자, 횡단보도)이 보입니다.
4. **저속 자율주행:** 사람이 차 옆에서 따라가며 `m`으로 시작합니다. **`space`가 비상 정지**입니다. `base_pwm`은 70~90부터 시작합니다.
5. 2바퀴 무침범이 되면 `base_pwm`을 10씩 올립니다(대회는 10회 연속 성공 속도의 85~90%).

## 5. 튜닝 순서 (한 번에 하나씩만 바꾸기)

| 증상 | 바꿀 값 |
|---|---|
| 직선에서 좌우로 흔들림 | `lookahead` ↑ (1.2 → 1.5) 또는 `steer_lpf` ↓ |
| 곡선 바깥으로 밀림 | `lookahead` ↓, `curve_slowdown` ↑, `steer_gain` ↑ |
| 곡선 안쪽(점선)을 밟음 | `lookahead` ↑ 또는 `lane_bias`를 0에 가깝게 |
| 반응이 늦음 | `steer_rate` ↑, 카메라 지연 확인(`camera_node` MJPG) |
| 선을 못 찾음 / 엉뚱한 걸 선으로 잡음 | `lane.min_contrast` ↓ / ↑, `bev.y_max` ↓(먼 곳은 흐림) |

## 6. 주최측 코드와 다른 점

| | 주최측 교육 코드 | 이 코드 |
|---|---|---|
| 핵심 함수 | 컴파일된 파일(.pyc), 소스 비공개 | 전부 소스 공개, 직접 수정 가능 |
| 조향 결정 | 기울기 부호로 −7 / 0 / +7 세 단계(예시) | 퓨어 퍼슈트 연속 조향(−100~100), 실측값 기반 |
| 위에서 본 시점 | 픽셀 좌표 고정값 | 바닥 실측(m) 기반 보정 도구 |
| 모델 없이 | 불가 | OpenCV 흰 선 방식으로 바로 주행 |
| 차선 놓침 | 처리 없음 | 직전 조향 유지하며 저속 진행(곡선에서 바깥 실선 이탈 방지) |
| 횡단보도 | 처리 없음 | 줄무늬 감지 → 차선 판단 보류(나중에 신호등 정지 위치로 활용) |
| 안전 | 없음 | 노트북·아두이노 양쪽 0.3초 워치독, 첫 명령 전 정지, 조향 끝 보호 |

YOLO 방식(`lane_source:=yolo`)은 주최측 `yolov8_node`의 `detections`에서 `lane2` 영역을 받아 씁니다. 주최측 `sim.pt`는 시뮬레이터 영상으로 학습된 모델이라 실차에서는 우리 사진으로 다시 학습해야 합니다. 같은 클래스 이름(`car`, `center_line`, `lane1`, `lane2`, `traffic_light`)을 쓰면 이 코드를 그대로 쓸 수 있습니다.

## 7. 안전 수칙
- 처음 켤 때, 펌웨어를 바꿨을 때, 조향 값을 바꿨을 때는 **반드시 바퀴를 띄운 상태**에서 먼저 시험하세요.
- 자율주행 시험 중에는 키보드 앞에 한 명이 항상 있어야 합니다(`space`). 노트북 프로그램을 꺼도 아두이노가 0.3초 안에 멈추는지 미리 확인하세요.
- 키보드 노드가 닫히거나 0.5초 넘게 멈추면(`auto_timeout_s`) 자율주행이 꺼집니다. 다시 켜려면 `m`을 눌러 끈 뒤 한 번 더 누릅니다. **대회 중에도 키보드 터미널을 닫으면 차가 멈춥니다.**
- `lost_stop_s`(기본 4초)는 연습용 안전장치입니다. 대회에서는 5초 정지가 실패라서, 대회 전에 값을 정해야 합니다.

## 8. 다음 단계 (v0.2 이후)
- 라이다 노드(sllidar_ros2) + 자기 차 가림 각도 제거, 장애물 회피
- 신호등(카메라2): 횡단보도 감지 → 정지 구역 정차 → 초록불 5초 안에 출발
- 평행주차 상태기계: 좌측면 초음파로 "차 → 빈칸 → 차" 찾기 → 후진 진입
- 경기별 launch 파일(토너먼트 / 미션1 / 미션2)
