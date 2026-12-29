from setuptools import setup, find_packages

package_name = 'perception'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CLE53 team',
    maintainer_email='team@example.com',
    description='CLE53 perception nodes (cameras, BEV lane, traffic light, LiDAR obstacles)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'camera_node = perception.camera_node:main',
            'lane_detector_node = perception.lane_detector_node:main',
            'traffic_light_node = perception.traffic_light_node:main',
            'lidar_obstacle_node = perception.lidar_obstacle_node:main',
            'lidar_viewer_node = perception.lidar_viewer_node:main',
            'recorder_node = perception.recorder_node:main',
            'calib_birdeye = perception.tools.calib_birdeye:main',
            'view_cameras = perception.tools.view_cameras:main',
        ],
    },
)
