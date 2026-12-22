# 설치, 실행, 함께 작업하는 법

환경: Lenovo LOQ 15AHP11, Ubuntu 22.04, ROS 2 Humble

## 1. 처음 한 번

```bash
git clone https://github.com/SOAPmobility/autonomous-driving-competition.git ~/cle53
cd ~/cle53
git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git src/rf2o_laser_odometry   # 주차용 라이다 거리 추정
source /opt/ros/humble/setup.bash
sudo apt install -y libboost-dev python3-serial python3-opencv python3-pytest ros-humble-cv-bridge
colcon build --symlink-install        # 레포 맨 위에서. v0.1 과 새 패키지가 함께 빌드됨
source install/setup.bash
```

## 2. 실행

```bash
# 터미널 1: 경기 모드 선택 (tournament / mission1 / mission1_signal / mission2)
ros2 launch cle53_bringup competition.launch.py mode:=tournament
# 터미널 2: m = 출발, space = 정지
ros2 run cle53_driving teleop_key_node
# 터미널 3: 지금 어떤 단계인지 보기
ros2 topic echo /mission/state
```

미션 1과 미션 2는 라이다 드라이버를 따로 켜서 `/scan` 이 나와야 합니다.
라이다 없이 주차를 시험하려면 `lidar_odom:=false` 를 붙입니다.
조향 실측값을 넣기 전에는 조향이 움직이지 않는 것이 정상입니다([CALIBRATION.md](CALIBRATION.md)).
**처음에는 반드시 바퀴를 띄운 상태에서** 실행하세요.

## 3. 차 없이 시험

```bash
# 알고리즘 테스트 (ROS 필요 없음, 각자 컴퓨터에서 가능)
pip install pytest numpy opencv-python pyyaml
python3 -m pytest -q calibration
(cd cle53_code_v0.1/cle53_code/src/cle53_driving && python3 -m pytest -q test)
for p in parking planning mission perception; do (cd src/cle53_$p && python3 -m pytest -q test); done
(cd src/cle53_sim && PYTHONPATH=../cle53_parking python3 -m pytest -q test)   # EDU_REPO 설정 필요, 없으면 건너뜀

# 주차 성공률
cd src/cle53_parking && python3 -m cle53_parking.core.evaluate

# 강화학습
cd rl/parking && pip install -r requirements.txt && python env.py && python train.py
```

## 4. Gazebo 시뮬레이션으로 주행 확인

도로가 없어도 교육용 레포의 트랙에서 **실제로 쓰는 주행 모듈 그대로** 달려 보고 자동 채점합니다. 노트북 하나면 되고 차는 필요 없습니다.

```bash
# 처음 한 번
sudo apt install -y ros-humble-gazebo-ros-pkgs
git clone https://github.com/SKKUAutoLab/2027-Gyeonggi-AutoDriving-Competition.git ~/2027-Gyeonggi-AutoDriving-Competition
export EDU_REPO=~/2027-Gyeonggi-AutoDriving-Competition

ros2 launch cle53_sim sim.launch.py                            # 토너먼트: 2차로 2바퀴
ros2 launch cle53_sim sim.launch.py mode:=mission1 layout:=A laps:=1 base_pwm:=170   # 장애물 회피. layout 은 A 또는 B
ros2 launch cle53_sim sim.launch.py gui:=false                 # 화면 없이 빠르게
ros2 launch cle53_sim sim.launch.py start:=1055,664,2          # 트랙 그림의 이 위치에서 출발(문제 구간만 반복)
ros2 launch cle53_sim sim.launch.py extra_params:=내값.yaml    # 값을 바꿔 가며 비교
```

- 8초 뒤 자동으로 출발합니다. 끝나면 `~/cle53_sim_result/` 에 `result.json`(완주, 이탈, 충돌, 점선 침범, 랩타임)과 `path.png`(주행 궤적)가 생깁니다.
- 결과 뜻: `FINISHED` 완주, `OUT` 이탈, `COLLISION` 충돌, `STOPPED` 5초 정지, `TIMEOUT` 4분 초과, `RUNNING` 도중에 끔.
- YOLO 모델을 학습한 뒤에는 `lane_source:=yolo model:=best.pt` 로 같은 트랙에서 OpenCV 방식과 비교합니다.
- **믿어도 되는 것:** 차선 인식과 판단 로직의 오류, 회피 순서, 조향 방식의 비교.
- **믿으면 안 되는 것:** 실차의 PWM 값과 랩타임, 조향 지연, 조명과 바닥 반사. 시뮬레이터 트랙은 실제의 3.3배라 모든 길이를 환산해서 씁니다. 실차에서는 다시 맞춰야 합니다.

## 5. 여러 명이 노트북 한 대를 쓸 때

- **실차를 움직이는 사람은 한 번에 한 명.** 시리얼 포트는 하나라서 두 명이 동시에 켜면 명령이 섞입니다.
- 각자 자기 폴더에 clone 합니다(예: `~/cle53-민수`). 한 폴더를 같이 고치지 않습니다.
- 차를 쓰지 않는 사람은 ROS 통신이 섞이지 않게 번호를 다르게 둡니다: `export ROS_DOMAIN_ID=11` (사람마다 다른 번호)
- 원격 접속 중에는 네트워크가 끊길 수 있으니, 차 옆에 `space` 나 전원을 누를 사람이 항상 있어야 합니다.

## 6. git 작업 순서

```bash
git switch main && git pull
git switch -c parking-gap-fix         # 할 일마다 브랜치 하나
# 수정 → 테스트 통과 확인
git add src/cle53_parking && git commit -m "빈칸 판정 거리 조정"
git push -u origin parking-gap-fix    # GitHub 에서 Pull Request 를 만들고 다른 사람이 확인
```

영상, 사진, 학습된 모델(`.pt`)은 용량이 커서 git 에 올리지 않습니다(`.gitignore` 에 있음).
