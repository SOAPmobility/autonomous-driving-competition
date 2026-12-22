from setuptools import setup, find_packages

package_name = 'control'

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
    description='CLE53 vehicle control and Arduino serial bridge',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'serial_bridge_node = control.serial_bridge_node:main',
            'teleop_key_node = control.teleop_key_node:main',
        ],
    },
)
