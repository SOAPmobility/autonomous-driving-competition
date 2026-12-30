from glob import glob
from setuptools import setup, find_packages

package_name = 'cle53_driving'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CLE53 team',
    maintainer_email='team@example.com',
    description='CLE53 autonomous driving stack',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'camera_node = cle53_driving.camera_node:main',
            'lane_detector_node = cle53_driving.lane_detector_node:main',
            'lane_follower_node = cle53_driving.lane_follower_node:main',
            'serial_bridge_node = cle53_driving.serial_bridge_node:main',
            'teleop_key_node = cle53_driving.teleop_key_node:main',
            'recorder_node = cle53_driving.recorder_node:main',
            'lidar_obstacle_node = cle53_driving.lidar_obstacle_node:main',
            'traffic_light_node = cle53_driving.traffic_light_node:main',
            'calib_birdeye = cle53_driving.tools.calib_birdeye:main',
            'test_lane_offline = cle53_driving.tools.test_lane_offline:main',
        ],
    },
)
