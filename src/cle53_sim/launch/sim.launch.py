"""교육용 Gazebo 트랙에서 우리 주행 모듈을 돌리고 자동 채점한다.

  export EDU_REPO=~/2027-Gyeonggi-AutoDriving-Competition      # 교육용 레포를 받은 위치
  ros2 launch cle53_sim sim.launch.py                           # 토너먼트: 2차로 2바퀴
  ros2 launch cle53_sim sim.launch.py mode:=mission1 layout:=A  # 장애물 회피
  ros2 launch cle53_sim sim.launch.py gui:=false base_pwm:=160  # 화면 없이, 속도 바꿔서

결과: ~/cle53_sim_result/result.json, path.png
"""
import os
import tempfile

import cv2
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from cle53_sim.core.world import LAYOUTS, SCALE, START, Track, bev_params, make_world, patch_vehicle

CAM_PITCH, CAM_HEIGHT = 0.45, 0.70       # 차선 카메라: 아래로 약 26도, 실제 높이 0.70m


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    models = os.path.join(os.path.expanduser(arg('edu_repo')), 'src', 'simulation_pkg', 'models')
    texture = os.path.join(models, 'race_track', 'materials', 'textures', 'track.png')
    if not os.path.exists(texture):
        raise RuntimeError(f'교육용 레포를 찾을 수 없습니다: {models}\nedu_repo:=경로 또는 EDU_REPO 환경변수를 확인하세요')
    mode, layout = arg('mode'), arg('layout')
    avoid = mode == 'mission1'
    track = Track(cv2.imread(texture))
    work = tempfile.mkdtemp(prefix='cle53_sim_')

    def read(*parts):
        with open(os.path.join(*parts), encoding='utf-8') as fp:
            return fp.read()

    vehicle = patch_vehicle(read(models, 'prius_hybrid', 'model.sdf'), CAM_PITCH, CAM_HEIGHT * SCALE)
    start = START['M1' if avoid else 'T1']
    if arg('start'):
        start = tuple(int(v) for v in arg('start').split(','))
    start = track.lane_pose(*start)
    world = os.path.join(work, 'track.world')
    with open(world, 'w', encoding='utf-8') as fp:
        fp.write(make_world(read(models, '..', 'worlds', 'track.world'), vehicle, start,
                            [track.lane_pose(*o) for o in LAYOUTS[layout]]))

    image_pts, ground_pts = bev_params(0.6, 1.6, pitch=CAM_PITCH, cam_height=CAM_HEIGHT * SCALE)
    over = {'/**': {'ros__parameters': {'bev': {'image_pts': image_pts, 'ground_pts': ground_pts}}}}
    if arg('base_pwm'):
        over['/**']['ros__parameters']['control'] = {'base_pwm': int(arg('base_pwm'))}
    override = os.path.join(work, 'override.yaml')
    with open(override, 'w', encoding='utf-8') as fp:
        yaml.safe_dump(over, fp)

    def share(pkg, name):
        return os.path.join(get_package_share_directory(pkg), 'config', name)
    params = [share('cle53_driving', 'params.yaml'), share('cle53_bringup', 'mission.yaml'), share('cle53_sim', 'sim.yaml'),
              override]
    if arg('extra_params'):
        params.append(os.path.expanduser(arg('extra_params')))      # 조정값을 바꿔 가며 시험할 때

    def node(pkg, exe, extra=None, **kw):
        return Node(package=pkg, executable=exe, output='screen', parameters=params + [extra or {}], **kw)

    yolo = arg('lane_source') == 'yolo'
    referee = node('cle53_sim', 'referee_node', {
        'use_sim_time': True, 'texture': texture, 'laps': int(arg('laps')), 'allow_center': avoid, 'out_dir': arg('out_dir')})
    out = [
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', models + ':' + os.environ.get('GAZEBO_MODEL_PATH', '')),
        ExecuteProcess(cmd=['gazebo' if arg('gui') == 'true' else 'gzserver', world,
                            '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'], output='screen'),
        node('cle53_sim', 'sim_vehicle_node', {'auto_start_s': float(arg('auto_start_s'))}),
        node('cle53_driving', 'lane_detector_node', {'mode': 'region' if yolo else 'lines'}),
        node('cle53_planning', 'lane_planner_node', {'avoid': avoid}),
        node('cle53_driving', 'lane_follower_node',
             remappings=[('lane/center', 'lane/target'), ('cmd/auto', 'cmd/lane')]),
        node('cle53_mission', 'mission_manager_node', {'mode': mode}),
        referee,
    ]
    if avoid:
        out.append(node('cle53_perception', 'obstacle_detector_node'))
    if yolo:
        out.append(Node(package='camera_perception_pkg', executable='yolov8_node', output='log',
                        parameters=[{'model': arg('model'), 'device': arg('device')}]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('edu_repo', default_value=os.environ.get('EDU_REPO', '~/2027-Gyeonggi-AutoDriving-Competition')),
        DeclareLaunchArgument('mode', default_value='tournament', description='tournament 또는 mission1'),
        DeclareLaunchArgument('layout', default_value='none', description='장애물 배치 none, A, B'),
        DeclareLaunchArgument('laps', default_value='2'),
        DeclareLaunchArgument('base_pwm', default_value='', description='비우면 sim.yaml 값'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('auto_start_s', default_value='8.0', description='0 이면 키보드 m 으로 출발'),
        DeclareLaunchArgument('lane_source', default_value='opencv', description='opencv 또는 yolo'),
        DeclareLaunchArgument('model', default_value='best.pt'),
        DeclareLaunchArgument('device', default_value='cuda:0'),
        DeclareLaunchArgument('start', default_value='', description='출발 위치 "트랙그림x,트랙그림y,차로". 문제 구간만 다시 볼 때'),
        DeclareLaunchArgument('extra_params', default_value='', description='추가 설정 yaml'),
        DeclareLaunchArgument('out_dir', default_value='~/cle53_sim_result'),
        OpaqueFunction(function=setup),
    ])
