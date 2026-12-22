"""라이다 단독 테스트 런치: sllidar_ros2 드라이버 + lidar_obstacle_node.

사전 준비: ros2_ws/src/ 에 sllidar_ros2 를 clone 후 colcon build
실행 예시:
  ros2 launch bringup lidar.launch.py serial_port:=/dev/lidar serial_baudrate:=115200
  ros2 launch bringup lidar.launch.py view:=true    # 처리 결과 확인 화면 포함
  (A1/A2M8: 115200, A2M12/A3/S1: 256000, C1: 460800)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('bringup')
    default_params = os.path.join(share, 'config', 'params.yaml')

    params = LaunchConfiguration('params')
    serial_port = LaunchConfiguration('serial_port')
    serial_baudrate = LaunchConfiguration('serial_baudrate')
    frame_id = LaunchConfiguration('frame_id')

    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=default_params),
        DeclareLaunchArgument('serial_port', default_value='/dev/lidar'),
        DeclareLaunchArgument('serial_baudrate', default_value='115200'),
        DeclareLaunchArgument('frame_id', default_value='laser'),
        DeclareLaunchArgument('view', default_value='false', description='처리 결과 확인 화면 표시'),
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': serial_port,
                'serial_baudrate': ParameterValue(serial_baudrate, value_type=int),
                'frame_id': frame_id,
                'inverted': False,
                'angle_compensate': True,
            }],
            output='screen',
        ),
        Node(
            package='perception',
            executable='lidar_obstacle_node',
            name='lidar_obstacle_node',
            parameters=[params],
            output='screen',
        ),
        Node(
            package='perception',
            executable='lidar_viewer_node',
            name='lidar_viewer_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('view')),
        ),
    ])
