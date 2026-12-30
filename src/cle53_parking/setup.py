from setuptools import find_packages, setup

package_name = 'cle53_parking'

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
    description='초음파 평행주차 상태기계와 시뮬레이터',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'parking_node = cle53_parking.parking_node:main',
    ]},
)
