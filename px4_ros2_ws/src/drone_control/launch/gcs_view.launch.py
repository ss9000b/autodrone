"""
지상국(GCS) 노트북용 원격 시각화 런치 파일.

라즈베리파이 4에서 구동 중인 드론의 상태(TF, 기체 위치, 이동 경로 등)를
동일한 Wi-Fi 네트워크에 연결된 개발용 노트북에서 모니터링할 때 사용합니다.
(라즈베리파이 4에는 GUI 부하가 전혀 걸리지 않습니다)

실행 (노트북 터미널에서):
    source setup_env.sh
    ros2 launch drone_control gcs_view.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('drone_control')
    rviz_config = os.path.join(pkg_share, 'rviz', 'drone.rviz')

    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_gcs',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
