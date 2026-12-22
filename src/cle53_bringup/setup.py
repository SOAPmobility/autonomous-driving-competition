from glob import glob
from setuptools import setup

package_name = 'cle53_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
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
    description='경기별 실행 파일과 통합 설정',
    license='Apache-2.0',
)
