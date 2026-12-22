from setuptools import setup, find_packages

package_name = 'planning'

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
    description='CLE53 path planning and integrated driving behavior node',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lane_follower_node = planning.lane_follower_node:main',
            'test_lane_offline = planning.tools.test_lane_offline:main',
        ],
    },
)
