# CLE53 자율주행차 (팀 SOAP) — Claude Code 작업 안내

2027 경기도 대학생 자율주행 경진대회(성균관대 주관) 출전 차량의 주행 코드.
- 공식 연습주행: 2027-02-15(월) 14:00–17:00 (실제 트랙은 이 3시간뿐)
- 본대회: 2027-02-23(화). 코드 동결 2/19, 질문 게시판 마감 2/22 18:00
- 답변·주석·로그 메시지는 한국어로. 각 변경의 이유를 짧게 설명할 것

## 차량과 하드웨어 (사실만. 모르는 값은 추측하지 말고 물어볼 것)
- 차체: Mercedes-AMG CLE 53 유아용 전동차, 약 103×57cm. 규정 상한 110×60×75cm (센서 포함)
- 노트북(Ubuntu + ROS 2 Humble)이 두뇌, 아두이노 Mega 2560 이 모터·센서 담당 (USB 시리얼 /dev/ttyACM0, 115200)
- 뒷바퀴 모터 2개(좌 MD1: PWM D2·IN1 D3·IN2 D4 / 우 MD2: D5·D6·D7), 조향 모터 MD3(D9·D22·D23)
- 조향 각도 센서: YwRobot 가변저항 → A0. 3D 프린트 홀더·이음쇠로 조향축에 연결
- 초음파 HC-SR04 6개 (TRIG/ECHO): S1 후방 대각 좌 D24/25, S2 후방 대각 우 D26/27,
  S3 좌측면 D28/29, S4 우측면 D30/31, S5 후면 좌 D32/33, S6 후면 우 D34/35. 좌우 = 운전석 기준. 전방 초음파 없음
- 라이다 RPLIDAR A1M8: 앞범퍼 높이 약 27cm, CP210x 어댑터 /dev/ttyUSB0 (sllidar_ros2 또는 tools/lidar_view.py)
- 카메라 Logitech C920 2대 (/dev/video2, /dev/video4 로 추정. 노트북 내장 카메라도 있음 → by-path 로 고정). MJPG 필수
- 바퀴 엔코더 없음 → 거리·위치는 센서로만 판단
- 실측 필요 (params.yaml 의 "실측" 항목): wheelbase, bumper_to_rear_axle, min_turn_radius, BEV 보정, 조향 POT 값,
  모터 invert, 라이다 정면 각도(offset)·차체에 가린 각도(mask), 카메라 높이·각도

## 코드 구조 (`~/SOAP` = git 저장소이자 ROS 2 워크스페이스)
- `src/cle53_driving/` ROS 2 패키지 (ament_python)
  - 노드: camera_node, lane_detector_node(lines = OpenCV / region = YOLO lane2), lane_follower_node(퓨어 퍼슈트),
    serial_bridge_node(수동/자율 선택, 워치독), teleop_key_node, recorder_node
  - `core/`: birdeye, lane, control, protocol, config — ROS 없이 시험 가능한 순수 파이썬. 새 알고리즘도 여기에 먼저
  - `tools/`: calib_birdeye, test_lane_offline
  - `config/params.yaml` 모든 튜닝 값, `launch/drive.launch.py`
- `arduino/` 아두이노 스케치 (폴더 이름 = 파일 이름이어야 IDE 에서 열림)
  - `cle53_drive/` 주행 펌웨어 (평소에 올려 두는 것)
  - `steer_only/` 조향 보정 (EEPROM 에 L/C/R/방향 저장 → cle53_drive 가 읽음), `hw_check/` 전체 점검, `us_check/` 초음파만 확인
- `tools/` ROS 없이 쓰는 점검 도구: hw_check.py(전체), lidar_view.py, cam_check.py(간단), cam_view.py(자세히)
- `print/` 3D 출력 파일 (조향 센서 홀더·이음쇠)
- 시리얼 프로토콜 (바꾸면 펌웨어와 serial_bridge 둘 다 바꿀 것):
  - 노트북→아두이노: `C,<steer -100~100>,<left pwm>,<right pwm>` / `M,<pwm>` / `P`
  - 아두이노→노트북 (초당 20회): `S,<pot>,<target>,<us1..us6 cm>,<flags>`
  - flags(더해서 옴): 1 워치독 정지, 2 조향 보정 안 됨, 4 조향 센서 이상. 2·4 이면 serial_bridge 가 자율주행 명령을 막음
  - auto/enable 이 0.5초 끊기면 serial_bridge 가 자율주행을 끔 (core/safety.py)
  - 0.3초 동안 명령이 없으면 아두이노가 정지. 첫 명령 전에는 움직이지 않음
- 빌드: `cd ~/SOAP && colcon build --symlink-install --packages-select cle53_driving && source install/setup.bash`
- 펌웨어 컴파일 확인: `arduino-cli compile -b arduino:avr:mega arduino/cle53_drive` (업로드는 사람이 확인 후)

## 대회 규칙 중 코드에 영향 주는 것
- 진행 (규정집 3.3): 토너먼트로 13팀 선발 → 패자부활전으로 최대 7팀 추가 → 최대 20팀만 미션수행 경기.
  토너먼트를 통과해야 미션 기회가 생기므로 차선 주행이 최우선
- 토너먼트: 2차선(바깥 차로) 반시계. 오른쪽 실선 이탈 = 즉시 실패, 왼쪽 점선 침범 = +10초, 5초 정지 = 실패
  → 차선을 잃어도 멈추지 말고 직전 조향 유지, 곡선에서 목표점을 점선 쪽으로 약간. T4 부근 S자(우회전) 주의
- 미션 1 (4.4.2): 장애물 차량 3대, 배치 2가지 → 라이다로 회피
- 미션 2: 기준차량 사이 평행주차, 출발 위치 4곳. 기준차량은 전면이 OUT 쪽. 주차 줄은 진행 방향 왼쪽(확인 중)
  → "차 → 빈칸 → 차" 순서로 찾고, 앞차 옆에 섰다가 후진으로 들어감 (측면·후방 대각·후면 초음파 사용)
- 신호등: 가로형 3구, 위쪽에 있음
- 트랙: 차로 850mm, 선 폭 50mm, 횡단보도 1000×100, 주차칸 850×1500. 바닥은 짙은 회색, 대회장은 유리창 역광
- 경기 중 코드 수정 불가 → 경기별 launch 파일, 키 하나로 출발/정지
- 검차 후 하드웨어 구성 변경 불가, 지급품 외 부품 금지, 차체 가공 금지

## 작업 원칙 (반드시 지킬 것)
1. **모터를 움직이는 명령(ros2 launch, 시리얼 쓰기, 펌웨어 업로드)은 실행 전에 사람에게 묻는다.**
   차가 받침대 위인지, 주변에 사람이 없는지 확인받은 뒤 실행
2. 새 알고리즘은 `core/` 에 순수 함수로 만들고, 녹화 데이터(~/cle53_data, rosbag)로 오프라인 시험부터
3. 실차 시험은 base_pwm 낮게(60~90) 시작. 안전 정지(워치독, 키 정지)를 없애거나 우회하지 않는다
4. 하드웨어 값·핀·규정 수치를 추측해서 바꾸지 않는다. 모르면 물어본다
5. 한 번에 한 기능. 동작하는 상태마다 git commit (메시지 한국어)
6. params.yaml 에 새 값을 넣을 때 단위와 "실측" 여부를 주석으로
