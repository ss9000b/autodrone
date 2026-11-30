"""
RViz2 시각화 + (선택) 자율비행 미션을 한 번에 띄웁니다.

    ros2 launch drone_control bringup.launch.py
    ros2 launch drone_control bringup.launch.py mission:=true
    ros2 launch drone_control bringup.launch.py mission:=true takeoff_altitude:=8.0
    ros2 launch drone_control bringup.launch.py rviz:=false

주의: 먼저 PX4 SITL 과 uXRCE-DDS Agent 가 떠 있어야 합니다.
      bash run_sim.sh
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('drone_control')
    rviz_config = os.path.join(pkg_share, 'rviz', 'drone.rviz')

    use_rviz = LaunchConfiguration('rviz')
    use_mission = LaunchConfiguration('mission')
    takeoff_altitude = LaunchConfiguration('takeoff_altitude')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='RViz2 를 함께 실행할지 여부'),
        DeclareLaunchArgument('mission', default_value='false',
                              description='waypoint 자율비행을 바로 시작할지 여부'),
        DeclareLaunchArgument('takeoff_altitude', default_value='5.0',
                              description='이륙 목표 고도 (m)'),

        # Gz ↔ ROS 2 브리지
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

        # Static TF: map -> odom
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_map_odom',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        ),

        Node(
            package='drone_control',
            executable='px4_to_rviz',
            name='px4_to_rviz',
            output='screen',
        ),

        Node(
            package='drone_control',
            executable='offboard_waypoint',
            name='offboard_waypoint',
            output='screen',
            parameters=[{'takeoff_altitude': takeoff_altitude}],
            condition=IfCondition(use_mission),
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
            condition=IfCondition(use_rviz),
        ),
    ])

