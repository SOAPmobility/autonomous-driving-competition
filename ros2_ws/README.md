# autonomous-driving-competition

2027 SKKU Autonomous Driving Competition — CLE53 자율주행 스택 (Ubuntu 22.04 + ROS 2 Humble + Arduino Mega 2560)

> **⚠️ 실행 전 확인**
> - 장애물 회피와 점선·실선 인식은 **가상 트랙에서만 시험**했습니다. 실제 트랙·카메라·모터로는 아직 확인하지 않았으니, 처음에는 바퀴를 띄우거나 저속으로, 비상정지(space)를 준비하고 시험하세요.
> - 이 `ros2_ws`와 `architecture-draft` 브랜치의 `src/cle53_*` 패키지를 **동시에 실행하지 마세요**. 서로 별개인 주행 코드라 같은 라이다·아두이노 포트를 두고 충돌할 수 있습니다.

## 폴더 구조

```text
autonomous-driving-competition/
├── firmware/arduino/
│   ├── cle53_drive/cle53_drive.ino              # 주행 통합 펌웨어 (모터2 + 조향위치제어 + 초음파6 + 워치독)
│   └── ultrasonic_reactive_test/                # 초음파 단독 테스트 펌웨어
└── ros2_ws/src/
    ├── perception/   # 멀티 카메라, BEV 차선 인식, 원거리 신호등 인식, 라이다 장애물 감지, 녹화, BEV 보정
    ├── planning/     # 퓨어 퍼슈트 차선 추종 + 라이다 정지/회피 + 신호등 정차 통합 판단
    ├── control/      # 아두이노 시리얼 브리지(30Hz 워치독 유지), 키보드 수동/자율 전환
    └── bringup/      # 통합 params.yaml, udev 장치 고정 규칙, 단계별 launch 파일
```

## 1. 초기 설치 및 빌드

```bash
# 필수 패키지 설치
sudo apt install -y python3-serial python3-opencv python3-yaml ros-humble-cv-bridge

# (라이다 사용 시) sllidar_ros2 드라이버 추가
cd /home/soap/autonomous-driving-competition/ros2_ws/src
git clone https://github.com/Slamtec/sllidar_ros2.git

# 워크스페이스 빌드
cd /home/soap/autonomous-driving-competition/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### USB 장치 이름 고정 (`/dev/arduino`, `/dev/lidar`, `/dev/cam_lane`, `/dev/cam_traffic`)
```bash
sudo cp /home/soap/autonomous-driving-competition/ros2_ws/src/bringup/config/99-cle53.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
```
카메라 두 대는 같은 모델이라 USB 허브의 구멍 번호로 구분합니다. 허브를 노트북의 다른 포트에 꽂아도 되지만, 허브 안에서 카메라를 옮기면 `99-cle53.rules`의 번호도 고쳐야 합니다.

---

## 2. 단계별 실행 가이드

### Step 1. 아두이노 조향 보정 & 수동 주행 테스트 (바퀴 띄우고 진행)
1. `firmware/arduino/cle53_drive/cle53_drive.ino`를 `STEER_CALIBRATED = false` 상태로 업로드
2. 시리얼 모니터(115200bps)에서 손으로 바퀴를 좌/중앙/우로 돌리며 `POT_LEFT`, `POT_CENTER`, `POT_RIGHT` 실측
3. `M,90` 전송 시 오른쪽으로 도는지 확인 (반대면 `MOT_S.invert = true`)
4. 실측값 입력 후 `STEER_CALIBRATED = true` 로 재업로드
5. 키보드 수동 주행 확인:
   ```bash
   # 터미널 1
   ros2 launch bringup teleop.launch.py port:=/dev/arduino
   # 터미널 2 (w/s 속도, a/d 조향, x 중앙, space 비상정지, m 자율전환, r 녹화)
   ros2 run control teleop_key_node
   ```
----재부팅시 시작
 cd ~/autonomous-driving-competition/ros2_ws

    source /opt/ros/humble/setup.bash

    source install/setup.bash

    sudo chmod 666 /dev/ttyUSB0

    ros2 launch bringup lidar.launch.py
    serial_port:=/dev/ttyUSB0 serial_baudrate:=115200



### Step 2. 라이다 단독 체크
```bash
# 모델별 baudrate: A1/A2M8=115200, A2M12/A3/S1=256000, C1=460800
ros2 launch bringup lidar.launch.py serial_port:=/dev/lidar serial_baudrate:=115200

# 처리 결과 확인 화면 포함 (점군 + 전방/좌/우 거리 + 정지/회피 판단)
ros2 launch bringup lidar.launch.py view:=true
```
전방 방향이 반대라면 `params.yaml`의 `lidar_obstacle_node.angle_offset_deg`를 `180.0`으로, 차체에 가리는 각도는 `blind_angles_deg`에 반영하세요.

#### 장애물 회피 규칙 (`use_lidar:=true`)
- 내 차로 앞 `avoid.avoid_dist`(2.0m) 안에 장애물이 있으면 **오른쪽을 먼저**, 안 되면 왼쪽을 봅니다.
- 그쪽 선이 **점선**이고 옆 차로가 비어 있을 때만 넘어갑니다. 실선이거나 종류를 모르면 넘지 않고, 양쪽 다 안 되면 정지합니다.
- 넘어간 뒤에는 그 차로를 계속 달립니다. `lane_source:=yolo` 에서는 선 종류를 알 수 없어 회피하지 않고 정지합니다.
- 회피와 별개로 다음 경우에는 바로 정지합니다.
  - `LIDAR_STOP`: 전방 장애물이 `stop_dist_m`(0.65m) 이내
  - `LIDAR_LOST`: 라이다 처리 결과가 `sensor_timeout_s`(0.5초) 넘게 끊김. 라이다 드라이버(`/scan`)가 꺼져 있어도 출발하지 않습니다.
- 실측 필요: `lane.dash_min_gap`(트랙 점선 간격보다 작게), `lidar_y_m`(앞범퍼 기준 라이다 위치), `bev:` 보정값
- 가상 트랙 시험: `python3 -m pytest -q src/planning/test`

### Step 3. 높은 시야각 차선 카메라 BEV 보정
```bash
ros2 run perception view_cameras     # 카메라 순서 확인 (q 로 종료)
ros2 run perception calib_birdeye    # 바닥 기준점 4개 클릭, 끌어서 조정, Enter
```
출력된 `image_pts`, `ground_pts`를 `ros2_ws/src/bringup/config/params.yaml`의 `bev:` 항목에 붙여 넣습니다.

### Step 4. 통합 자율주행 실행
```bash
# 1) 차선 BEV 주행만
ros2 launch bringup drive.launch.py

# 2) 차선 + 라이다 장애물 감지/회피
ros2 launch bringup drive.launch.py use_lidar:=true

# 3) 차선 + 라이다 + 원거리 신호등 전체 통합
ros2 launch bringup drive.launch.py use_lidar:=true use_traffic_light:=true

# 별도 터미널에서 키보드 실행 (m = 자율 시작/정지, space = 비상정지)
ros2 run control teleop_key_node
```
`use_lidar`, `use_traffic_light`, `lane_source`는 위처럼 **launch 인자로만** 켜세요. `params.yaml`의 `use_lidar`, `use_traffic_light`, `mode`가 launch 인자를 덮어써 옵션이 무시되던 문제가 있어 파일에서 뺐습니다. 다시 적으면 같은 문제가 생깁니다.

### 디버그 화면 확인
```bash
ros2 run rqt_image_view rqt_image_view /lane/debug
ros2 run rqt_image_view rqt_image_view /traffic_light/debug
```
