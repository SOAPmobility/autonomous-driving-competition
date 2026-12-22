"""CLE53 통합 주행 런치 파일.

실행 예시:
  # 1) 차선 BEV 기본 주행 (OpenCV)
  ros2 launch bringup drive.launch.py

  # 2) 차선 + 라이다 장애물 연동 (sllidar_ros2 별도 또는 함께 실행)
  ros2 launch bringup drive.launch.py use_lidar:=true

  # 3) 차선 + 라이다 + 원거리 신호등 카메라 전체 통합
  ros2 launch bringup drive.launch.py use_lidar:=true use_traffic_light:=true

  # 4) 영상 녹화 포함
  ros2 launch bringup drive.launch.py record:=true

키보드 조종 및 자율주행 전환(m)은 별도 터미널에서 실행:
  ros2 run control teleop_key_node
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('bringup')
    default_params = os.path.join(share, 'config', 'params.yaml')

    params = LaunchConfiguration('params')
    lane_source = LaunchConfiguration('lane_source')
    use_lidar = LaunchConfiguration('use_lidar')
    use_traffic_light = LaunchConfiguration('use_traffic_light')

    args = [
        DeclareLaunchArgument('params', default_value=default_params, description='통합 파라미터 파일'),
        DeclareLaunchArgument('lane_source', default_value='opencv', description='opencv 또는 yolo'),
        DeclareLaunchArgument('model', default_value='best.pt', description='YOLO 모델(.pt)'),
        DeclareLaunchArgument('device', default_value='cpu', description='YOLO 장치(cpu/cuda:0)'),
        DeclareLaunchArgument('use_lidar', default_value='false', description='라이다 장애물 인식 사용'),
        DeclareLaunchArgument('use_traffic_light', default_value='false', description='신호등 카메라 인식 사용'),
        DeclareLaunchArgument('record', default_value='false', description='차선 카메라 영상 녹화'),
    ]

    mode = PythonExpression(["'region' if '", lane_source, "' == 'yolo' else 'lines'"])

    nodes = [
        # 차선 BEV 카메라 & 차선 인식
        Node(
            package='perception',
            executable='camera_node',
            name='lane_camera_node',
            parameters=[params],
            output='screen',
        ),
        Node(
            package='perception',
            executable='lane_detector_node',
            name='lane_detector_node',
            parameters=[params, {'mode': mode}],
            output='screen',
        ),

        # 원거리 신호등 카메라 & 신호등 인식 (선택)
        Node(
            package='perception',
            executable='camera_node',
            name='traffic_camera_node',
            parameters=[params],
            output='screen',
            condition=IfCondition(use_traffic_light),
        ),
        Node(
            package='perception',
            executable='traffic_light_node',
            name='traffic_light_node',
            parameters=[params],
            output='screen',
            condition=IfCondition(use_traffic_light),
        ),

        # 라이다 장애물 감지 (선택 - sllidar_node가 /scan 을 발행 중이어야 함)
        Node(
            package='perception',
            executable='lidar_obstacle_node',
            name='lidar_obstacle_node',
            parameters=[params],
            output='screen',
            condition=IfCondition(use_lidar),
        ),

        # 판단기 & 아두이노 시리얼 브리지
        Node(
            package='planning',
            executable='lane_follower_node',
            name='lane_follower_node',
            parameters=[params, {
                'use_lidar': ParameterValue(use_lidar, value_type=bool),
                'use_traffic_light': ParameterValue(use_traffic_light, value_type=bool),
            }],
            output='screen',
        ),
        Node(
            package='control',
            executable='serial_bridge_node',
            name='serial_bridge_node',
            parameters=[params],
            output='screen',
        ),

        # 영상 녹화 (선택)
        Node(
            package='perception',
            executable='recorder_node',
            name='recorder_node',
            parameters=[params],
            output='screen',
            condition=IfCondition(LaunchConfiguration('record')),
        ),

        # 주최측 YOLO 노드 (lane_source:=yolo 선택 시)
        Node(
            package='camera_perception_pkg',
            executable='yolov8_node',
            parameters=[{
                'model': LaunchConfiguration('model'),
                'device': LaunchConfiguration('device'),
            }],
            output='screen',
            condition=LaunchConfigurationEquals('lane_source', 'yolo'),
        ),
    ]

    return LaunchDescription(args + nodes)
