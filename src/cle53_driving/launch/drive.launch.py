"""SOAP 통합 bringup. 기본 모드는 모터 출력이 없는 센서/판단 미리보기."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('cle53_driving')
    defaults = {
        'params': os.path.join(share, 'config', 'params.yaml'),
        'lane_source': 'opencv', 'model': 'best.pt', 'device': 'cpu', 'record': 'false',
        'lane_camera': '/dev/video0', 'traffic_camera': '/dev/video2',
        'dual_camera': 'true', 'lidar_driver': 'true', 'lidar_port': '/dev/ttyUSB0',
        'arduino_port': '/dev/ttyACM0', 'motion_enable': 'false',
        'allow_avoidance': 'false', 'use_traffic_light': 'false',
        'lidar_offset_deg': '0.0',
    }
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    c = LaunchConfiguration
    b = lambda name: ParameterValue(c(name), value_type=bool)
    f = lambda name: ParameterValue(c(name), value_type=float)
    s = lambda name: ParameterValue(c(name), value_type=str)
    params = c('params')
    mode = PythonExpression(["'region' if '", c('lane_source'), "' == 'yolo' else 'lines'"])
    nodes = [
        Node(package='cle53_driving', executable='camera_node', name='camera_node',
             parameters=[params, {'device': s('lane_camera')}], output='screen'),
        Node(package='cle53_driving', executable='camera_node', name='traffic_camera_node',
             parameters=[params, {'device': s('traffic_camera'), 'topic': 'camera/traffic/image_raw',
                                  'frame_id': 'traffic_camera'}], output='screen', condition=IfCondition(c('dual_camera'))),
        Node(package='cle53_driving', executable='traffic_light_node', parameters=[params],
             condition=IfCondition(c('dual_camera')), output='screen'),
        Node(package='cle53_driving', executable='lane_detector_node',
             parameters=[params, {'mode': ParameterValue(mode, value_type=str)}], output='screen'),
        Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
             parameters=[{'channel_type': 'serial', 'serial_port': s('lidar_port'), 'serial_baudrate': 115200,
                          'frame_id': 'laser', 'angle_compensate': True, 'inverted': False}],
             output='screen', condition=IfCondition(c('lidar_driver'))),
        Node(package='cle53_driving', executable='lidar_obstacle_node',
             parameters=[params, {'angle_offset_deg': f('lidar_offset_deg')}], output='screen'),
        Node(package='cle53_driving', executable='lane_follower_node',
             parameters=[params, {'use_lidar': True, 'allow_avoidance': b('allow_avoidance'),
                                  'use_traffic_light': b('use_traffic_light')}], output='screen'),
        Node(package='cle53_driving', executable='serial_bridge_node',
             parameters=[params, {'port': s('arduino_port'), 'motion_enable': b('motion_enable'),
                                  'lidar_offset_deg': f('lidar_offset_deg')}], output='screen'),
        Node(package='cle53_driving', executable='recorder_node', parameters=[params],
             output='screen', condition=IfCondition(c('record'))),
        Node(package='camera_perception_pkg', executable='yolov8_node', output='screen',
             parameters=[{'model': s('model'), 'device': s('device')}],
             condition=LaunchConfigurationEquals('lane_source', 'yolo')),
    ]
    return LaunchDescription(args + nodes)
