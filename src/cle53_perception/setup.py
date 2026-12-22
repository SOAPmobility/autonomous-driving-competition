from setuptools import find_packages, setup

package_name = 'cle53_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CLE53 team',
    maintainer_email='team@example.com',
    description='라이다 장애물, 신호등, 정지선 인식',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'obstacle_detector_node = cle53_perception.obstacle_detector_node:main',
        'traffic_light_node = cle53_perception.traffic_light_node:main',
        'stop_line_node = cle53_perception.stop_line_node:main',
    ]},
)
