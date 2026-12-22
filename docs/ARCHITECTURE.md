# CLE53 통합 아키텍처 (초안 v0.1)

2026-12-22 작성. 규정집 v2.2, 회로도, 장비 배치도, 팀 레포의 `cle53_code_v0.1` 을 기준으로 했습니다.
실측해야 하는 값은 [CALIBRATION.md](CALIBRATION.md)에 모았습니다.

## 1. 큰 그림

**인식은 학습 모델, 판단은 규칙, 구동은 아두이노**로 나눕니다. 모듈마다 따로 만들고 따로 시험할 수 있고, 틀렸을 때 어디가 문제인지 바로 보입니다.

```mermaid
flowchart LR
  subgraph 센서
    CAM1[차선 카메라]
    CAM2[신호등 카메라]
    LIDAR[라이다]
  end
  subgraph 인식
    LANE[lane_detector<br/>v0.1]
    STOP[stop_line]
    LIGHT[traffic_light]
    OBS[obstacle_detector]
  end
  subgraph 판단
    PLAN[lane_planner<br/>어느 차로로 갈까]
    FOLLOW[lane_follower<br/>v0.1 퓨어 퍼슈트]
    PARK[parking<br/>주차 상태기계]
    MISSION[mission_manager<br/>최종 명령 선택]
  end
  subgraph 구동
    BRIDGE[serial_bridge<br/>v0.1]
    ARD[아두이노 메가<br/>조향 피드백 제어]
  end
  CAM1 --> LANE --> PLAN --> FOLLOW --> MISSION
  CAM1 --> STOP --> MISSION
  CAM2 --> LIGHT --> MISSION
  LIDAR --> OBS --> PLAN
  OBS --> MISSION
  BRIDGE -- 초음파 --> PARK --> MISSION
  LIDAR --> ODOM[rf2o<br/>이동 거리 추정] --> PARK
  BRIDGE -- 측면 초음파 --> PLAN
  MISSION --> BRIDGE <--> ARD
```

팀에서 이미 만든 v0.1 의 ROS 코드는 고치지 않았습니다(펌웨어는 조향 실측값을 읽는 부분만 수정, 4장). launch 파일에서 토픽 이름만 바꿔 사이에 새 모듈을 끼웠습니다.

- 원래: `lane/center` → lane_follower → `cmd/auto`
- 지금: `lane/center` → **lane_planner** → `lane/target` → lane_follower → `cmd/lane` → **mission_manager** → `cmd/auto`

## 2. 폴더와 담당 단위

| 위치 | 하는 일 | 상태 |
|---|---|---|
| `cle53_code_v0.1/.../arduino` | 펌웨어: 조향 피드백, 뒷바퀴, 초음파, 0.3초 워치독 | 기존 |
| `cle53_code_v0.1/.../cle53_driving` | 카메라, 차로 인식, 차로 따라가기, 시리얼, 키보드, 녹화 | 기존 |
| `src/cle53_interfaces` | 모듈 사이 메시지 형식 | 새로 만듦 |
| `src/cle53_perception` | 장애물(라이다), 신호등, 정지선 | 새로 만듦, 실제 센서 시험 전 |
| `src/cle53_planning` | 차로 선택(장애물 회피) | 새로 만듦, 실차 시험 전 |
| `src/cle53_parking` | 평행주차 상태기계 + 시뮬레이터 | 새로 만듦, 실차 시험 전 |
| `src/cle53_mission` | 경기 모드, 신호등 정지·출발, 최종 명령 선택 | 새로 만듦, 실차 시험 전 |
| `src/cle53_bringup` | 경기별 실행 파일과 설정 | 새로 만듦 |
| `calibration` | 실측값 한 파일(`vehicle.yaml`)과 설정 생성기 | 새로 만듦, 값은 모두 임시 |
| `rl/parking` | 주차 강화학습 환경과 학습 코드 | 환경과 학습 코드 실행만 확인, 실제 학습 전 |

각 패키지는 `core/`(ROS 없는 순수 파이썬 알고리즘)와 `*_node.py`(토픽 연결)로 나뉩니다. **알고리즘은 `core/`에 쓰고, 테스트는 노트북 없이 자기 컴퓨터에서도 돌릴 수 있습니다.**

## 3. 토픽

| 토픽 | 형식 | 보내는 쪽 → 받는 쪽 |
|---|---|---|
| `camera/image_raw`, `signal/image_raw` | Image | 카메라 → 인식 |
| `scan` | LaserScan | 라이다 드라이버 → obstacle_detector |
| `lane/center`, `lane/target` | Float32MultiArray `[신뢰도, 횡단보도, y시작, y끝, a, b, c]` | 인식 → 계획 → 추종 |
| `parking/odom` | Odometry (뒷바퀴 축 위치) | rf2o → 주차 |
| `perception/obstacles` | ObstacleArray | obstacle_detector → 계획, 미션 |
| `perception/traffic_light` | TrafficLight | traffic_light → 미션 |
| `perception/stop_line` | Float32 (m, 없으면 -1) | stop_line → 미션 |
| `plan/speed_scale` | Float32 (0~1) | 계획 → 미션 |
| `cmd/lane`, `cmd/parking`, `cmd/auto` | Int32MultiArray `[조향, 왼쪽, 오른쪽]` | 판단 → 미션 → 시리얼 |
| `vehicle/ultrasonic` | Int32MultiArray (cm 6개, S1~S6) | 시리얼 → 주차, 계획 |
| `auto/enable` | Bool | 키보드 `m` → 전체 |
| `mission/state`, `parking/state` | 디버깅용 | |

**좌표:** 주행 쪽은 x = 오른쪽(+), y = 앞범퍼에서 앞쪽(+). 조향은 -100(왼쪽 끝) ~ +100(오른쪽 끝). 주차 모듈 안에서만 X = 전진, Y = 왼쪽을 씁니다.

## 4. 조향 피드백

말씀하신 "출력 → 가변저항으로 읽기 → 다시 출력" 구조는 v0.1 펌웨어에 이미 있습니다. 노트북은 목표 조향만 보내고, 실제 피드백은 아두이노가 100Hz 안팎으로 돌립니다. USB 왕복 지연이 없어서 노트북에서 돌리는 것보다 떨림이 적습니다.

```
노트북: 목표 조향 -100~100 ──▶ 아두이노: 목표 pot 값으로 변환
                                 │  오차 = 목표 pot - 현재 pot(A0)
                                 ▼
                              PWM = KP × 오차 ──▶ MD3 ──▶ 조향모터 ──▶ 가변저항 ─┐
                                 ▲────────────────────────────────────────────────┘
```

**조향 실측 전에는 잠겨 있습니다.** 가변저항 값 300/512/700 은 임시값이라, 그대로 위치 제어를 하면 조향모터가 기계적 끝까지 밀릴 수 있습니다. 그래서 `vehicle.yaml` 의 조향 값이 `measured: true` 가 될 때까지 펌웨어가 조향 위치 제어를 하지 않습니다. 각도별로 여러 점을 재면 그 점들을 이어서 보정합니다.

## 5. 주행 계획 (토너먼트)

1. **차로 인식:** 차로 중심선을 바닥 좌표(m)의 2차식으로 구합니다.
2. **차로 선택:** 토너먼트는 항상 2차로. 중앙 점선을 밟으면 회당 10초 벌점이라 회피를 끕니다(`avoid=False`).
3. **추종:** 퓨어 퍼슈트. 앞 1.2m 지점을 향해 원을 그리듯 조향하고, 곡률이 크면 감속합니다.
4. **차선을 놓치면:** 직전 조향을 유지하고 저속으로 진행합니다(5초 정지 = 완주 실패).

**차선 모델 단계**

| 단계 | 방법 | 넘어가는 기준 |
|---|---|---|
| 1 | v0.1 OpenCV 흰 선 방식 | 바로 주행하며 영상 수집 |
| 2 | COCO 사전학습 **YOLO26n-seg** 를 우리 트랙 사진으로 추가 학습 | 녹화 영상에서 1단계보다 차선 놓침이 적을 때 |
| 3 | 1단계를 예비로 두고 2단계를 기본으로 | 실차 10바퀴 연속 성공 |

- 클래스는 v0.1 과 맞춰 `car, center_line, lane1, lane2, traffic_light`. 그래야 `lane_source:=yolo` 로 바로 바뀝니다.
- 사진은 500~1000장을 목표로 하되 조명, 좌우로 치우친 자세, 곡선, 횡단보도를 골고루 넣습니다(장수는 경험적 추정).
- YOLO26n-seg 는 매개변수 2.7M 이라 RTX 5060 에서 여유가 있을 것으로 봅니다. 실제 속도는 노트북에서 재야 합니다.

## 6. 미션 1: 장애물 회피 + 신호등

**장애물 회피**
- 라이다 점을 물체로 묶고, 차로 중심선과 비교해 **1차로 / 2차로 / 도로 밖**으로 나눕니다. 심판이나 벽은 도로 밖이라 무시됩니다.
- 지금 차로가 2.2m 안에서 막히고 옆 차로가 비어 있으면 차로 중심선을 90cm 옆으로 부드럽게 밀어 옮깁니다. 미션 1은 점선을 밟아도 벌점이 없습니다(4.4.2).
- 옮기려는 쪽 측면 초음파(S3/S4)에 가까운 물체가 있으면 기다립니다.
- 규정집 그림에서 배치 A는 2→1→2차로, B는 1→2→1차로로 **번갈아** 보입니다. 어느 배치든 센서로만 판단하므로 추첨 결과를 입력할 필요가 없습니다.
- **위험 지점:** 첫 장애물이 횡단보도 바로 뒤(그림상 약 2m)에 있습니다. 횡단보도에서는 차선 인식이 쉬므로 이 구간을 가장 먼저 시험해야 합니다.

**신호등**

`DRIVE → APPROACH(서행) → WAIT(정지) → CROSSING(출발) → DRIVE`

- 첫 통과 때는 초록불이라 그냥 지나가고, 한 바퀴 뒤 빨간불에 섭니다. 같은 규칙 하나로 처리됩니다.
- **빨간불이 확실할 때만 섭니다.** 못 읽었다고 서면 5초 정지로 미션 실패(c6)지만, 못 서면 벌점 50점(d4)입니다.
- 정차구역은 그림 비율로 약 1.46m 입니다. 차가 1.1m 라면 **앞뒤 여유가 합쳐서 약 36cm** 뿐이라 정지선 앞 18cm 를 목표로 합니다.
- v0.1 `lane_follower` 는 차선을 4초 넘게 못 보면 PWM 0 을 냅니다. 신호 대기 뒤 초록불에 못 나가는 문제가 생기므로 CROSSING 에서 최소 속도를 보장합니다.

## 7. 미션 2: 평행주차

그림상 IN → OUT 으로 가면 주차 칸은 **차의 왼쪽**입니다. 두 추첨 배치 모두 **"처음 만난 차 다음에 나오는 빈칸"이 목표**라서 규칙 하나로 둘 다 처리합니다.

`SEARCH → ALIGN → REVERSE_IN → REVERSE_OUT → (SHUTTLE) → CENTER → HOLD 7초 → EXIT → LEAVE → DONE`

- 좌우 바퀴 PWM 은 항상 같습니다(차동 회전 주차 금지, 4.5.3).
- **빈칸 찾기와 충돌 방지는 초음파, 이동 거리와 각도는 라이다**로 잽니다(2026-12-22 결정). 엔코더가 없어서 라이다 스캔을 이어 맞추는 rf2o 를 씁니다. 라이다가 끊기면 "PWM → 속도표" 추정으로 이어 갑니다.

**시뮬레이션 기준선** (조건마다 60회 중, 주차부터 OUT 까지 전부 성공한 횟수. 차 치수는 임시값)

| 오차 조건 | 반경 1.2m 속도표 | 반경 1.2m **라이다** | 반경 1.4m 속도표 | 반경 1.4m **라이다** |
|---|---|---|---|---|
| 오차 없음 | 60 | 60 | 60 | 53 |
| 속도 ±5% | 56 | 60 | 38 | 52 |
| 속도 ±10% | 40 | 60 | 23 | 48 |
| 회전 반경 ±10% | 60 | 57 | 42 | 40 |
| 조향 중립 ±1% | 55 | 60 | 56 | 51 |
| 조향 중립 ±3% | 23 | 60 | 28 | 56 |
| 모두 작게 (반경·속도 3%, 중립 1%) | 52 | 60 | 42 | 52 |
| 모두 크게 (반경·속도 10%, 중립 3%) | 17 | 59 | 21 | 42 |

읽는 법:
1. **라이다를 쓰면** 속도와 조향 중립 오차의 영향이 크게 줄어듭니다. 단, 라이다 추정 오차(위치 1cm, 각도 0.01rad, 거리 ±2%)는 가정이라 실차에서 다시 재야 합니다.
2. **회전 반경 1.4m 에서는 속도와 반경 오차가 없어도 라이다 쪽이 가끔 실패합니다.** 빈칸 여유가 작아 라이다 자체 오차만으로도 앞차에 닿기 때문입니다. 조향을 끝까지 써서 반경을 줄이는 것이 가장 효과가 큽니다.
3. rf2o 는 주변에 벽이나 물체가 보여야 잘 동작합니다. 경기장은 주변이 비어 있을 수 있으니 연습 주행 때 꼭 확인해야 합니다.

다시 돌리기: `cd src/cle53_parking && python3 -m cle53_parking.core.evaluate --lidar --radius 1.2 1.4` (`--lidar` 를 빼면 속도표만)

**강화학습은 "보정"으로 씁니다.** 기하 로직의 명령에 강화학습이 조향 ±40 과 속도 배율만 더합니다(잔차 강화학습). 처음부터 끝까지 학습시키는 것보다 안전하고, 실패해도 기하 로직으로 돌아갈 수 있습니다. 같은 문제 200개에서 기준선을 확실히 넘을 때만 차에 올립니다.

## 8. 오픈소스 조사

레포를 직접 받아 라이선스와 내용을 확인했습니다(2026-12-22).

**평행주차**

| 레포 | 내용 | 라이선스 | 판단 |
|---|---|---|---|
| [taka-rl/rl_aps](https://github.com/taka-rl/rl_aps) | PPO 로 평행·직각 주차 학습, 2026-10 갱신 | 없음 | **보상 설계 참고.** 라이선스가 없어 코드 복사는 안 됨 |
| [m-schier/CarEnv](https://github.com/m-schier/CarEnv) | 후진 평행주차 Gym 환경 + SAC 예제 | 없음 | 학습 구성 참고 |
| [jiamiya/HOPE](https://github.com/jiamiya/HOPE) | Reeds-Shepp + 강화학습 혼합([논문](https://arxiv.org/abs/2405.20579)) | GPL-3.0 | "기하 + 학습" 방식의 근거. 라이다 관측·실차 크기라 그대로는 못 씀 |
| [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) | Reeds-Shepp, Hybrid A* | MIT | 코드 사용 가능. 여러 번 왕복하는 주차가 필요하면 1순위 |
| [Auto-Parallel-Parking-Car](https://github.com/Samahussien7/Auto-Parallel-Parking-Car) | 아두이노 + 초음파 3개 | 없음 | 2륜 차동 차량이라 우리 규정에 안 맞음 |

우리 크기·센서에 바로 맞는 것은 없었습니다. 그래서 기하 로직과 환경은 새로 쓰고, 학습은 [Stable-Baselines3](https://github.com/DLR-RM/stable-baselines3) SAC 를 씁니다.

**차선**

| 모델 | 라이선스 | 판단 |
|---|---|---|
| [Ultralytics YOLO26n-seg](https://docs.ultralytics.com/models/yolo26/) | AGPL-3.0 | **추천.** 신호등·차까지 한 모델로, v0.1 과 바로 연결 |
| [TwinLiteNetPlus](https://github.com/chequanghuy/TwinLiteNetPlus) | MIT | 실제 도로(BDD100K)용. YOLO 가 부족할 때 비교 후보 |

**드라이버:** [sllidar_ros2](https://github.com/Slamtec/sllidar_ros2)(라이다가 RPLIDAR 계열일 때), [rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry) `ros2` 브랜치(GPL-3.0).

## 9. 실측할 값

모두 [`calibration/vehicle.yaml`](../calibration/vehicle.yaml) 에 임시값으로 들어 있습니다. 재는 순서와 방법은 [CALIBRATION.md](CALIBRATION.md)를 보세요.

## 10. 만드는 순서

1. **수동 주행:** 조향 pot 보정, 키보드 조종, 위 표의 값 재기
2. **토너먼트:** 차로 따라가기 2바퀴. 여기서 20팀 안에 들어야 미션에 나갈 수 있으니 **가장 많은 시간을 씁니다.** 동시에 영상 수집
3. **YOLO 차선 모델** 학습과 교체
4. **신호등 정지·출발**
5. **장애물 회피** (종이 상자로 시작)
6. **평행주차** 기하 로직 → 보정 → 필요하면 강화학습
7. **통합 연습:** 규정 시간과 정비 조건 그대로 모드별 10회씩

## 11. 정해야 할 것

팀이 정할 것
1. 라이다 모델명 (드라이버와 실행 설정이 달라짐)
2. 실측값 (전달 예정, `calibration/vehicle.yaml`)
3. v0.1 폴더를 `src/` 로 옮겨 하나로 합칠지 (지금은 기존 위치 유지)

주최측에 물어볼 것
1. 정차구역의 정확한 길이와, 차 전체가 들어가야 하는지
2. 경기 시작 전에 실행 모드(미션1/미션2)를 고르는 것이 허용되는지
3. 평행주차 기준 차량의 크기와 칸 안에서의 위치
