"""CLE53 주행 실행.

  ros2 launch cle53_driving drive.launch.py                       # OpenCV 흰 선 방식
  ros2 launch cle53_driving drive.launch.py lane_source:=yolo model:=/path/best.pt device:=cuda:0
  ros2 launch cle53_driving drive.launch.py record:=true          # 녹화 노드도 함께

키보드 조종·출발 키(m)는 다른 터미널에서:  ros2 run cle53_driving teleop_key_node
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('cle53_driving')
    default_params = os.path.join(share, 'config', 'params.yaml')
    params = LaunchConfiguration('params')
    lane_source = LaunchConfiguration('lane_source')

    args = [
        DeclareLaunchArgument('params', default_value=default_params, description='설정 파일'),
        DeclareLaunchArgument('lane_source', default_value='opencv', description='opencv 또는 yolo'),
        DeclareLaunchArgument('model', default_value='best.pt', description='YOLO 분할 모델(.pt)'),
        DeclareLaunchArgument('device', default_value='cpu', description='YOLO 실행 장치: cpu 또는 cuda:0'),
        DeclareLaunchArgument('record', default_value='false'),
    ]

    mode = PythonExpression(["'region' if '", lane_source, "' == 'yolo' else 'lines'"])

    nodes = [
        Node(package='cle53_driving', executable='camera_node', parameters=[params], output='screen'),
        Node(package='cle53_driving', executable='lane_detector_node', output='screen',
             parameters=[params, {'mode': mode}]),
        Node(package='cle53_driving', executable='lane_follower_node', parameters=[params], output='screen'),
        Node(package='cle53_driving', executable='serial_bridge_node', parameters=[params], output='screen'),
        Node(package='cle53_driving', executable='recorder_node', parameters=[params], output='screen',
             condition=IfCondition(LaunchConfiguration('record'))),
        # 주최측 저장소(camera_perception_pkg)의 YOLO 노드: camera/image_raw → detections
        Node(package='camera_perception_pkg', executable='yolov8_node', output='screen',
             parameters=[{'model': LaunchConfiguration('model'), 'device': LaunchConfiguration('device')}],
             condition=LaunchConfigurationEquals('lane_source', 'yolo')),
    ]
    return LaunchDescription(args + nodes)
