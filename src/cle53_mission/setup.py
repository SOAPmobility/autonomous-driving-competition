from setuptools import find_packages, setup

package_name = 'cle53_mission'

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
    description='경기 모드별 상태기계와 최종 명령 선택',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'mission_manager_node = cle53_mission.mission_manager_node:main',
    ]},
)
