> **v0.2 통합 후보:** [README_INTEGRATION.md](README_INTEGRATION.md) 먼저 읽기. 아래 v0.1 실행 설명보다 새 안내가 우선합니다.

# SOAP — CLE53 자율주행차 코드 전체

팀 SOAP 의 모든 코드가 이 폴더 하나에 있습니다. `~/SOAP` 에 두고 씁니다.
이 폴더가 **ROS 2 워크스페이스**이면서 **git 저장소**이고, Claude Code 를 실행하는 곳입니다.

## 폴더 구조

```
SOAP/
├── README.md                 ← 지금 이 파일 (전체 안내)
├── CLAUDE.md                 ← Claude Code 가 세션마다 읽는 프로젝트 설명서
├── .gitignore                ← git 에 안 올릴 것 (빌드 결과, 점검 결과 사진 등)
│
├── src/cle53_driving/        ← ① 주행 코드 (ROS 2 패키지) ─ 노트북에서 실행
│   ├── README.md             │  설치·보정·실행 자세한 방법
│   ├── cle53_driving/        │
│   │   ├── camera_node.py         카메라 영상 → ROS 토픽
│   │   ├── lane_detector_node.py  영상에서 차선 찾기
│   │   ├── lane_follower_node.py  차선을 따라갈 조향·속도 계산
│   │   ├── serial_bridge_node.py  노트북 ↔ 아두이노 통신 (수동/자율 선택, 안전 정지)
│   │   ├── teleop_key_node.py     키보드 수동 조종 (w/s/a/d, space 정지, m 자율)
│   │   ├── recorder_node.py       주행 중 사진 저장 (학습·분석용)
│   │   ├── rosutil.py             노드들이 같이 쓰는 도우미
│   │   ├── core/                  ROS 없이 돌아가는 알고리즘 (시험하기 쉬움)
│   │   │   ├── birdeye.py         카메라 영상 → 위에서 본 바닥 그림
│   │   │   ├── lane.py            흰 선 찾기, 차로 중심 계산
│   │   │   ├── control.py         퓨어 퍼슈트 조향, 곡선 감속, 차선 놓침 처리
│   │   │   ├── protocol.py        아두이노와 주고받는 메시지 형식
│   │   │   └── config.py          설정 읽기
│   │   └── tools/
│   │       ├── calib_birdeye.py      위에서 본 시점 보정 (바닥 점 4개 클릭)
│   │       └── test_lane_offline.py  녹화 사진으로 차선 인식 시험
│   ├── config/params.yaml    │  모든 튜닝 값 ("실측" 항목은 직접 재서 넣기)
│   ├── config/99-cle53.rules │  /dev/arduino, /dev/lidar 이름 고정
│   └── launch/drive.launch.py│  주행에 필요한 노드를 한 번에 실행
│
├── arduino/                  ← ② 아두이노 스케치 ─ Arduino IDE 로 업로드
│   ├── cle53_drive/          │  주행 펌웨어 (평소에 올려 두는 것)
│   ├── steer_only/           │  조향 보정 (왼쪽·가운데·오른쪽 값을 EEPROM 에 저장)
│   ├── hw_check/             │  전체 하드웨어 점검용 (tools/hw_check.py 와 짝)
│   └── us_check/             │  초음파 6개만 확인
│
├── tools/                    ← ③ 점검 도구 ─ ROS 없이 python3 로 실행
│   ├── hw_check.py           │  전체 점검 (USB·초음파·조향·뒷바퀴·라이다·카메라)
│   ├── README_hw_check.md    │  hw_check 사용법
│   ├── lidar_view.py         │  라이다 실시간 화면, 정면 각도 찾기
│   ├── cam_check.py          │  카메라 2대 간단 확인 (짧은 코드)
│   └── cam_view.py           │  카메라 2대 자세히 (초점·USB 위치·격자)
│
└── print/                    ← ④ 3D 출력 파일 ─ Bambu Studio 로 열기
    ├── cle53_steer_holder_v4.3mf   조향 센서 홀더 + 이음쇠 (설정 포함, 홀더 서포트 켜짐)
    └── cle53_steer_holder_v4.stl   같은 모양 (설정 없음, 다른 슬라이서용)
```

## 처음 설치 (한 번만, 모두 터미널에 입력)

**1. 압축 풀기:** `SOAP.zip` 을 홈 폴더에 풀어서 `~/SOAP` 가 되게 합니다.
```bash
cd ~
unzip ~/Downloads/SOAP.zip
cd ~/SOAP
```

**2. git 시작:** 고친 코드가 잘못되면 되돌릴 수 있게 합니다.
```bash
git init && git add . && git commit -m "SOAP 코드 정리 (v0.1)"
```

**3. 주행 코드 빌드**
```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select cle53_driving
source install/setup.bash
```
새 터미널을 열 때마다 `source ~/SOAP/install/setup.bash` 가 필요합니다. 매번 치기 귀찮으면 한 번만:
```bash
echo "source ~/SOAP/install/setup.bash" >> ~/.bashrc
```

**4. 점검 도구에 필요한 것**
```bash
pip3 install pyserial opencv-python numpy
```

## 언제 무엇을 쓰나

| 하고 싶은 것 | 쓰는 것 |
|---|---|
| 하드웨어가 다 잘 연결됐나 | `arduino/hw_check` 업로드 → `python3 tools/hw_check.py` |
| 초음파만 빨리 확인 | `arduino/us_check` 업로드 → 시리얼 모니터 115200 |
| 조향 끝값 보정 | `arduino/steer_only` 업로드 → 시리얼 모니터 (d → R, C, L → w → p) |
| 라이다 보기·정면 각도 찾기 | `python3 tools/lidar_view.py` |
| 카메라 2대 보기 | `python3 tools/cam_check.py` (또는 `cam_view.py`) |
| **주행** | `arduino/cle53_drive` 업로드 → `ros2 launch cle53_driving drive.launch.py` + `ros2 run cle53_driving teleop_key_node` |
| 코드 고치기·새 기능 | `cd ~/SOAP && claude` (Claude Code) |

**점검용 스케치(hw_check, us_check, steer_only)를 올린 뒤에는 반드시 `cle53_drive` 를 다시 올려야 주행됩니다.**
steer_only 로 저장한 조향 보정값은 다른 스케치를 올려도 EEPROM 에 남아 있고, `cle53_drive` 가 켜질 때 자동으로 읽습니다.

## 하드웨어 요약 (자세한 건 CLAUDE.md)

- 뒷바퀴 좌 D2·D3·D4 / 우 D5·D6·D7 / 조향 D9·D22·D23 / 조향 센서 A0
- 초음파 S1 후방 대각 좌 D24/25 · S2 후방 대각 우 D26/27 · S3 좌측면 D28/29 · S4 우측면 D30/31 · S5 후면 좌 D32/33 · S6 후면 우 D34/35
- 아두이노 /dev/ttyACM0, 라이다 /dev/ttyUSB0, 카메라 C920 2대
- 배선도: https://claude.ai/artifact/TLByVDLLWMGVQ7jSk1qKE6 · 설계도: https://claude.ai/artifact/XLjiS4CvTQey2dAxyzs1t3

## 일정

공식 연습주행 2027-02-15(월) 14:00–17:00 · 코드 동결 2/19 · 본대회 2027-02-23(화)
