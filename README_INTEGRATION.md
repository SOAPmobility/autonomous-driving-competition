# SOAP v0.2 — 통합 점검·주행 후보
2026-12-30 / 기준: GitHub SOAPmobility/autonomous-driving-competition의 soap-v0.1 브랜치.

## 1. 검토한 브랜치 및 통합 방향
- main: 초기 cle53_code와 조향 단독 펌웨어. 구동 펌웨어에는 현재 차량과 다른 임시 조향 값이 들어 있음.
- soap-v0.1: 최신 단일 워크스페이스 구조, EEPROM 조향 보정, 하드웨어 점검, 6개 초음파 재배치. 이번 변경의 베이스.
- bev-camera-setup: 별도 ros2_ws에 점선/실선 감지, 멀티카메라, 라이다, 신호등, 회피. 필요한 코드만 단일 cle53_driving 패키지로 통합.
- architecture-draft: 여러 cle53_* 패키지, 미션 관리자·주차 FSM·시뮬레이션·RL 연구 코드. 실제 연결이 확인되지 않음.
- Component: 조향 마운트 STL 등 기계 부품. 주행 코드와 별도 유지.
기존 워크스페이스를 동시에 실행하지 않는다. 특히 Arduino와 RPLIDAR USB 포트의 소유자는 각각 단 하나여야 한다.

## 2. 현재 확인된 하드웨어 순서
운전석 기준:
| S | 위치 | TRIG/ECHO (기존 팀 핀맵) | 최신 사진 예시 |
|---|---|---|---:|
| 1 | 좌 후면대각 | D24/D25 | 38 cm |
| 2 | 우 후면대각 | D26/D27 | 48 cm |
| 3 | 좌 문쪽 | D28/D29 | 23 cm |
| 4 | 우 문쪽 | D30/D31 | 83 cm |
| 5 | 좌 후면 | D32/D33 | 49 cm |
| 6 | 우 후면 | D34/D35 | 51 cm |

사진의 S,247,512,38,48,23,83,49,51,1: ADC 현재 247, 목표 512, 센서 거리 여섯 개, flags=1 (워치독 상태). 보정 성공을 의미하지 않으며 이전에 재었던 ADC 값과도 다르다.
전방 초음파는 없다. 전방 정지는 RPLIDAR /scan, 후방 및 대각선 정지는 S1,2,5,6, 측면은 S3,4로 처리한다. -1은 무반사이며 고장과 구분할 수 없다. 후진은 무반사 상태에서 허가하지 않는다.
모터·조향 방향/ADC 값은 추정 업데이트하지 않음. 기존 EEPROM 값을 읽되 바퀴 실제 위치와 비교 검증 필요.

## 3. 새로 연결한 ROS 그래프
- camera_node -> /camera/image_raw -> lane_detector_node -> /lane/center (실선/점선 분류 포함)
- traffic_camera_node -> /camera/traffic/image_raw -> /perception/traffic_light 및 /traffic_light/debug
- sllidar_node -> /scan -> lidar_obstacle_node -> /perception/obstacles
- lane_follower_node -> /cmd/auto, /planning/state, /planning/target_lane
- teleop_key_node -> /cmd/manual, /auto/enable
- serial_bridge_node -> 단 하나의 USB 포트 -> Arduino C,..., X, S,...; /vehicle/ultrasonic, /vehicle/steer_pot, /vehicle/steer_target, /vehicle/safety_reason, /vehicle/applied_cmd
- cle53_parking: /vehicle/ultrasonic + /perception/obstacles + 실제 /parking/odom -> /parking/preview_cmd (모터와 연결되지 않음)
- /vehicle/watchdog 는 MCU의 명령 공백 또는 X 정지 상태. 예전 펌웨어에서는 bit16이 없으므로 새 브리지는 구동을 거부한다.

## 4. 설치/빌드 — USB 전원 외 모터 공급 전원 분리, 바퀴 고정 후 점검
기존 ~/SOAP가 있으면 덮어쓰지 말고 별도 로컬 브랜치에 patch를 적용하거나 압축본을 새 폴더에 풀기.
Ubuntu 22.04 + ROS2 Humble:
```bash
cd ~/SOAP-v0.2
source /opt/ros/humble/setup.bash
sudo apt install python3-serial python3-opencv python3-numpy python3-yaml ros-humble-cv-bridge v4l-utils
# sllidar_ros2가 이미 설치된 워크스페이스는 중복 설치 금지
git clone https://github.com/Slamtec/sllidar_ros2.git src/sllidar_ros2
colcon build --symlink-install --packages-select cle53_driving cle53_parking sllidar_ros2
source install/setup.bash
python3 tools/test_integration_core.py
```
주의: 이미 sllidar_ros2를 다른 곳에 설치했다면 해당 install/setup.bash를 source하고 clone 및 해당 패키지 빌드를 생략.
ROS2/Arduino IDE 컴파일은 실차 노트북에서 별도 실행해야 한다.

## 5. 모터를 연결하지 않고 먼저 확인
```bash
ls -l /dev/serial/by-id /dev/v4l/by-path
v4l2-ctl --list-devices
ls -l /dev/ttyACM* /dev/ttyUSB*
```
카메라 두 대의 index0 장치 경로, 실제 Arduino 및 라이다 포트를 확인. Arduino IDE 시리얼 모니터는 닫는다.
기본 launch는 구동을 허용하지 않으며 구형 펌웨어에서 새 X 명령이 지원되지 않아도 C 명령은 보내지 않는다.
```bash
ros2 launch cle53_driving drive.launch.py \
 motion_enable:=false \
 arduino_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 \
 lane_camera:=/dev/v4l/by-path/실제차선카메라-video-index0 \
 traffic_camera:=/dev/v4l/by-path/실제신호등카메라-video-index0
```
경로는 예시이며 반드시 설치 장치로 바꾼다. 이미 /scan을 별도 실행 중이면 lidar_driver:=false.
새 터미널에서 source 후:
```bash
ros2 topic echo /vehicle/ultrasonic
ros2 topic echo /vehicle/steer_pot
ros2 topic echo /vehicle/steer_target
ros2 topic echo /vehicle/safety_reason
ros2 topic echo /vehicle/applied_cmd
ros2 topic hz /scan
ros2 topic hz /camera/image_raw
ros2 topic hz /camera/traffic/image_raw
ros2 topic echo /planning/state
ros2 topic list
```
rqt_image_view로 /lane/debug 및 /traffic_light/debug를 확인.
라이다 offset은 정면에 물체를 놓아 /scan 및 시각화에서 직접 확인하고 lidar_offset_deg 런치 인자에 반영.
두 카메라가 실제로 서로 다른 장치인지, 프레임 640x480인지 확인하고 BEV 4점 보정.

## 6. 실차 제어 활성화 전 체크리스트
- 실제 조향축 결합 상태 및 좌/중/우 ADC 재측정. 이전 300/512/700 등의 임시값 사용 금지.
- 기존 steer_only.ino로 방향 확인과 EEPROM 저장 후, 통합 cle53_drive.ino로 다시 올려 상태 확인. 펌웨어 업로드·모터 전원 인가는 반드시 현장에서 담당자가 승인하고 차량 바퀴가 뜬 상태에서.
- 새 통합 펌웨어 bit16 지원, flags의 보정/센서 이상 bit2/4 없음 확인. flags=17은 X 또는 워치독 정지이며 정상적인 대기 상태.
- 구동 모터 방향과 조향 방향, 기계적 끝 여유, 조향 센서 이상/스톨 시 정지 검증. 구동 전원 자체를 차단할 수 있는 비상 스위치 준비.
- 노트북·카메라·라이다·센서·케이블을 기계적으로 고정. 주행 전 외부 연장선 제거, 전원 및 배선 용량 검증.
- /scan 정면/사각, 실제 제동거리, 회전 중 측면 여유, 초음파 간섭, BEV와 차량 치수 실측 후 config/params.yaml의 calibration_verified를 true로 승인.
- 초기 PWM 상한 90, 전방 0.65m, 후면 30cm, 측면 15cm는 검증용 초기 설정일 뿐 인증된 안전거리가 아님.
- 승인 뒤에만 motion_enable:=true를 명시한 launch와 별도 teleop_key_node 실행. 문쪽/후면에 손을 넣지 말고 물체로 센서 확인. space 정지 후 실제 모터 전원 차단이 잘 되는지 별도로 검증.
- 안전 정지 이후에는 space로 수동/중립 상태 재설정해야 재출발 가능.
- 차선이 유효하지 않으면 즉시 0 명령. 대회 규정에 맞춘 미션 튜닝보다 실내 시험 안전 우선.

## 7. 임무 상태 및 남은 제한
- 기본 차선 추종/점선·실선 인식: 코드 통합, 카메라·BEV 실측 필요.
- 장애물 인지/정지: 라이다 원시 스캔과 방향별 초음파 안전 경계 통합. 회피는 allow_avoidance:=true로 별도 활성화하지만 실제 트랙 검증 전에는 켜지 않는다.
- 신호등: HSV 기반 색 인식 미리보기, 녹색 확인 대기 로직. use_traffic_light:=true는 실제 신호등 영상 검증 후 사용한다. 차선·정지선 정밀 위치 제어는 아직 검증되지 않았다.
- 주차: 기존 FSM의 전방 오해를 수정(후방 대각 2개를 후방으로, 전방은 별도 라이다 거리). 실제 odom 공급 노드가 없고 바퀴 엔코더도 없음. 주차는 preview_cmd로만 발행, 모터 명령 연결하지 않음. 실차 좌표계·속도표·주차 위치와 차폭 검증 필요.
- RL: 기존 rl/parking 연구용 코드, 실차 정책 모델과 평가가 없어서 실차 구동에 연결하지 않음.
- 테스트: tools/test_integration_core.py 10개 통과 (주차 2 배치×3 측면 거리, 6개 시뮬레이션 완료 포함); Python 구문 검사. ROS2 Humble/OpenCV/Arduino AVR toolchain이 없는 환경이므로 해당 빌드와 하드웨어 시험은 미수행.
- 안전 경계는 실험용 보조 제어일 뿐이며 사람·물체와 분리된 공간, 보조자 및 독립 모터 전원 차단 장치가 필수.
