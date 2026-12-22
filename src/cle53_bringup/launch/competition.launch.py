"""경기 실행 파일 하나로 모드만 바꿔 쓴다.

  ros2 launch cle53_bringup competition.launch.py mode:=tournament
  ros2 launch cle53_bringup competition.launch.py mode:=mission1
  ros2 launch cle53_bringup competition.launch.py mode:=mission1_signal
  ros2 launch cle53_bringup competition.launch.py mode:=mission2

라이다 드라이버(sllidar_ros2 등)는 모델이 정해지면 여기에 추가한다. 지금은 따로 실행.
출발·정지 키는 다른 터미널에서:  ros2 run cle53_driving teleop_key_node   (m = 출발, space = 정지)
"""
import math
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODES = ('tournament', 'mission1', 'mission1_signal', 'mission2')


def lidar_odometry(mission_file, calib_file):
    """rf2o: scan 을 이어 맞춰 뒷바퀴 축(base_link)의 위치를 구한다. 바퀴 엔코더가 필요 없다."""
    def section(path, name):
        with open(path, encoding='utf-8') as fp:
            return yaml.safe_load(fp)[name]['ros__parameters']
    car = section(calib_file, 'parking_node')['car']
    lidar = dict(section(mission_file, 'obstacle_detector_node'), **section(calib_file, 'obstacle_detector_node'))
    x = car['wheelbase'] + car['front_overhang'] + lidar['mount_y']
    return [
        Node(package='tf2_ros', executable='static_transform_publisher', name='lidar_tf',
             arguments=['--x', str(x), '--y', str(-lidar['mount_x']), '--yaw', str(math.radians(lidar['mount_yaw_deg'])),
                        '--frame-id', 'base_link', '--child-frame-id', lidar['frame_id']]),
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node', name='rf2o_laser_odometry',
             output='screen', arguments=['--ros-args', '--log-level', 'warn'],
             parameters=[{'laser_scan_topic': 'scan', 'odom_topic': 'parking/odom', 'publish_tf': False,
                          'base_frame_id': 'base_link', 'odom_frame_id': 'odom', 'init_pose_from_topic': '',
                          'freq': 10.0}]),
    ]


def nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in MODES:
        raise RuntimeError(f'mode 는 {MODES} 중 하나여야 합니다: {mode}')
    base = LaunchConfiguration('base_params').perform(context)      # v0.1 설정
    extra = LaunchConfiguration('mission_params').perform(context)
    calib = LaunchConfiguration('calib_params').perform(context)       # 실측값(자동 생성)
    yolo = LaunchConfiguration('lane_source').perform(context) == 'yolo'

    def node(pkg, exe, params=None, **kw):
        return Node(package=pkg, executable=exe, output='screen', parameters=[base, extra, calib] + (params or []), **kw)

    out = [
        node('cle53_driving', 'serial_bridge_node'),
        node('cle53_mission', 'mission_manager_node', [{'mode': mode}]),
    ]
    if mode == 'mission2':
        out.append(node('cle53_parking', 'parking_node'))
        if LaunchConfiguration('lidar_odom').perform(context) == 'true':
            out += lidar_odometry(extra, calib)
        return out

    out += [
        node('cle53_driving', 'camera_node'),
        node('cle53_driving', 'lane_detector_node', [{'mode': 'region' if yolo else 'lines'}]),
        node('cle53_planning', 'lane_planner_node', [{'avoid': mode == 'mission1'}]),
        # v0.1 노드를 고치지 않고 토픽 이름만 바꿔 연결한다
        node('cle53_driving', 'lane_follower_node',
             remappings=[('lane/center', 'lane/target'), ('cmd/auto', 'cmd/lane')]),
    ]
    if yolo:
        out.append(Node(package='camera_perception_pkg', executable='yolov8_node', output='screen',
                        parameters=[{'model': LaunchConfiguration('model'), 'device': LaunchConfiguration('device')}]))
    if mode in ('mission1', 'mission1_signal'):
        out += [
            node('cle53_driving', 'camera_node', name='signal_camera_node'),
            node('cle53_perception', 'traffic_light_node'),
            node('cle53_perception', 'stop_line_node'),
        ]
    if mode == 'mission1':
        out.append(node('cle53_perception', 'obstacle_detector_node'))
    return out


def generate_launch_description():
    base = os.path.join(get_package_share_directory('cle53_driving'), 'config', 'params.yaml')
    extra = os.path.join(get_package_share_directory('cle53_bringup'), 'config', 'mission.yaml')
    calib = os.path.join(get_package_share_directory('cle53_bringup'), 'config', 'calibration.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('calib_params', default_value=calib),
        DeclareLaunchArgument('mode', default_value='tournament', description=', '.join(MODES)),
        DeclareLaunchArgument('base_params', default_value=base),
        DeclareLaunchArgument('mission_params', default_value=extra),
        DeclareLaunchArgument('lane_source', default_value='opencv', description='opencv 또는 yolo'),
        DeclareLaunchArgument('model', default_value='best.pt'),
        DeclareLaunchArgument('device', default_value='cuda:0'),
        DeclareLaunchArgument('lidar_odom', default_value='true', description='주차 때 라이다로 이동 거리 재기'),
        OpaqueFunction(function=nodes),
    ])
