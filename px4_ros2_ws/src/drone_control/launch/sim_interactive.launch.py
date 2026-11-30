"""
노트북 환경 시뮬레이션(Gazebo Sim + PX4 SITL)에서
대화형 매핑 및 2D Goal Pose 클릭 자율주행을 검증하는 런치 파일.

실행 방법:
    # 터미널 1 (Gazebo + PX4 SITL 기동)
    source setup_env.sh
    bash run_sim.sh

    # 터미널 2 (ROS 2 브리지, 오프보드 제어 노드, RViz2 기동)
    source setup_env.sh
    ros2 launch drone_control sim_interactive.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('drone_control')
    rviz_config = os.path.join(pkg_share, 'rviz', 'drone.rviz')

    takeoff_altitude = LaunchConfiguration('takeoff_altitude')

    return LaunchDescription([
        DeclareLaunchArgument(
            'takeoff_altitude',
            default_value='2.0',
            description='시뮬레이션 이륙 목표 고도 (m)'
        ),

        # 1. Gazebo Sim <-> ROS 2 깊이 카메라 브리지
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_ros_bridge',
            arguments=[
                '/camera@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/depth_camera@sensor_msgs/msg/Image[gz.msgs.Image',
                '/depth_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/depth_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            ],
            output='screen',
        ),

        # 2. Static TF
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_map_odom',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_base_camera',
            arguments=['0.1', '0', '0', '0', '0', '0', 'base_link', 'camera_link'],
        ),

        # 3. PX4 NED -> ROS 2 ENU 변환 및 자세/경로 퍼블리셔
        Node(
            package='drone_control',
            executable='px4_to_rviz',
            name='px4_to_rviz',
            output='screen',
        ),

        # 4. Offboard 깊이 매핑 및 A* 자율 경로 계획 제어 노드
        Node(
            package='drone_control',
            executable='offboard_depth',
            name='offboard_depth',
            output='screen',
            parameters=[{
                'mission': 'interactive',
                'takeoff_altitude': takeoff_altitude,
                'auto_arm': True,               # 시뮬레이션에서는 자동 시동
                'auto_spin_map': True,          # 이륙 후 360도 회전 주변 매핑
                'publish_grid_map': True,        # 2D 점유 격자 지도(/map) 실시간 발행
                'depth_topic': '/depth_camera',
                'camera_info_topic': '/depth_camera/camera_info',
                'publish_cloud': True,          # 노트북 환경이므로 RViz 3D 점 시각화 켬
                'scan_at_waypoints': False,
                'depth_max': 8.0,
                'safe_distance': 3.5,
                'corridor_half_width': 0.8,
            }],
        ),

        # 5. RViz2 시각화
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
