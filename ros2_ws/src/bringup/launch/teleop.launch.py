"""1단계: 아두이노 시리얼 브리지 단독 실행 (조향 보정 및 키보드 수동 주행 테스트용).

터미널 1: ros2 launch bringup teleop.launch.py
터미널 2: ros2 run control teleop_key_node
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('bringup')
    default_params = os.path.join(share, 'config', 'params.yaml')
    params = LaunchConfiguration('params')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=default_params),
        DeclareLaunchArgument('port', default_value='/dev/arduino',
                              description='아두이노 포트 (99-cle53.rules 가 만드는 고정 이름)'),
        Node(
            package='control',
            executable='serial_bridge_node',
            name='serial_bridge_node',
            parameters=[params, {'port': port}],
            output='screen',
        ),
    ])
