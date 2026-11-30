from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'drone_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='leeseungmin',
    maintainer_email='mysuni222222@gmail.com',
    description='PX4 offboard 자율비행 제어 노드',
    license='MIT',
    entry_points={
        'console_scripts': [
            'offboard_waypoint = drone_control.offboard_waypoint:main',
            'offboard_depth = drone_control.offboard_depth:main',
            'px4_to_rviz = drone_control.px4_to_rviz:main',
            'vio_to_px4 = drone_control.vio_to_px4:main',
        ],
    },
)
