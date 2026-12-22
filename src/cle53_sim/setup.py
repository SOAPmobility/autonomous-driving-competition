from glob import glob
from setuptools import find_packages, setup

package_name = 'cle53_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CLE53 team',
    maintainer_email='team@example.com',
    description='교육용 Gazebo 트랙에서 우리 주행 모듈을 시험하는 연결 노드와 자동 심판',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'sim_vehicle_node = cle53_sim.sim_vehicle_node:main',
        'referee_node = cle53_sim.referee_node:main',
    ]},
)
