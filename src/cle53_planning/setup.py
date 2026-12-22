from setuptools import find_packages, setup

package_name = 'cle53_planning'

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
    description='장애물을 보고 차로를 고르는 주행 계획',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'lane_planner_node = cle53_planning.lane_planner_node:main',
    ]},
)
