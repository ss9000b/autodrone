"""
실기체(Raspberry Pi 4 + Pixhawk 6C Mini + RealSense D435i) 전용 런치 파일.

실내(GPS 없음) 환경에서의 3D 매핑 및 D435i IMU 기반 VIO(Visual-Inertial Odometry)를
지원하며, 기지국 노트북(gcs_view.launch.py)의 RViz2에서 3D 장애물 맵(/drone/obstacle_map)과
2D 점유 격자 맵(/map)을 실시간으로 확인할 수 있습니다.

실행 예시:
    # 1. 기본 실행 (D435i IMU + VIO + 3D 매핑 시각화 + 수평 0도 장착)
    ros2 launch drone_control real_drone.launch.py

    # 2. 라즈베리파이 CPU 부하가 클 경우 VIO 끄고 야외 GPS 모드로 실행
    ros2 launch drone_control real_drone.launch.py enable_vio:=false

    # 3. 안전 호버링 시험 (1.5m 이륙 -> 10초 호버링 -> 자동 착륙)
    ros2 launch drone_control real_drone.launch.py mission:=hover
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mission = LaunchConfiguration('mission')
    takeoff_altitude = LaunchConfiguration('takeoff_altitude')
    max_altitude = LaunchConfiguration('max_altitude')
    camera_pitch_deg = LaunchConfiguration('camera_pitch_deg')
    hover_duration = LaunchConfiguration('hover_duration')
    avoid_distance = LaunchConfiguration('avoid_distance')
    auto_arm = LaunchConfiguration('auto_arm')
    auto_spin_map = LaunchConfiguration('auto_spin_map')
    start_camera = LaunchConfiguration('start_camera')
    initial_reset = LaunchConfiguration('initial_reset')
    enable_vio = LaunchConfiguration('enable_vio')
    enable_rtabmap_slam = LaunchConfiguration('enable_rtabmap_slam')
    publish_cloud = LaunchConfiguration('publish_cloud')
    depth_topic = LaunchConfiguration('depth_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    depth_profile = LaunchConfiguration('depth_profile')
    color_profile = LaunchConfiguration('color_profile')

    return LaunchDescription([
        # --- 런치 파라미터 정의 ---
        DeclareLaunchArgument(
            'mission',
            default_value='interactive',
            description='미션 모드 (interactive | hover | avoid | orbit | course)'
        ),
        DeclareLaunchArgument(
            'takeoff_altitude',
            default_value='1.5',
            description='안전 이륙 고도 (m)'
        ),
        DeclareLaunchArgument(
            'max_altitude',
            default_value='2.5',
            description='소프트웨어 최대 상승 고도 상한 (m)'
        ),
        DeclareLaunchArgument(
            'camera_pitch_deg',
            default_value='0.0',
            description='카메라 하향 장착 각도 (0.0=수평 장착 권장)'
        ),
        DeclareLaunchArgument(
            'auto_spin_map',
            default_value='true',
            description='interactive 모드 시 이륙 후 360도 회전 주변 매핑 자동 수행 여부'
        ),
        DeclareLaunchArgument(
            'hover_duration',
            default_value='10.0',
            description='hover 미션 시 제자리 유지 시간 (초)'
        ),
        DeclareLaunchArgument(
            'avoid_distance',
            default_value='5.0',
            description='avoid 미션 시 전진 목표 거리 (m)'
        ),
        DeclareLaunchArgument(
            'auto_arm',
            default_value='false',
            description='PX4 자동 시동/Offboard 전환 여부 (실기체 안전을 위해 기본 false 권장)'
        ),
        DeclareLaunchArgument(
            'start_camera',
            default_value='true',
            description='RealSense 카메라 노드를 함께 실행할지 여부'
        ),
        DeclareLaunchArgument(
            'initial_reset',
            default_value='false',
            description='기동 시 RealSense USB 하드웨어 리셋 수행 여부 (run_real.sh 의 reset_realsense.py 가 사전 수행)'
        ),
        DeclareLaunchArgument(
            'enable_vio',
            default_value='false',
            description='D435i RGB-D VIO 활성화 여부 (기본 false: USB 멈춤 없는 Depth 전용 안정 모드)'
        ),
        DeclareLaunchArgument(
            'enable_rtabmap_slam',
            default_value='false',
            description='RTAB-Map 루프클로저 3D SLAM(/cloud_map) 추가 실행 여부 (CPU 부하 주의)'
        ),
        DeclareLaunchArgument(
            'publish_cloud',
            default_value='true',
            description='기지국 RViz2용 3D 점군 맵(/drone/obstacle_map, /drone/obstacle_points) 발행 여부'
        ),
        DeclareLaunchArgument(
            'depth_topic',
            default_value='/camera/camera/depth/image_rect_raw',
            description='RealSense 깊이 영상 토픽'
        ),
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value='/camera/camera/depth/camera_info',
            description='RealSense 카메라 정보 토픽'
        ),
        DeclareLaunchArgument(
            'depth_profile',
            default_value='424x240x15',
            description='RealSense 깊이 해상도 및 FPS (라즈베리파이 4 권장: 424x240x15)'
        ),
        DeclareLaunchArgument(
            'color_profile',
            default_value='424x240x15',
            description='RealSense 컬러 해상도 및 FPS (VIO용, 라즈베리파이 4 권장: 424x240x15)'
        ),

        # --- 1. RealSense D435i 드라이버 노드 ---
        # namespace='' + name='camera' 로 설정하여 /camera/depth/..., /camera/imu 토픽을 생성
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='camera',
            parameters=[{
                'camera_name': 'camera',
                'initial_reset': ParameterValue(initial_reset, value_type=bool),
                'enable_color': ParameterValue(enable_vio, value_type=bool),
                'enable_depth': True,
                'enable_infra1': False,
                'enable_infra2': False,
                'enable_gyro': False,
                'enable_accel': False,
                'enable_sync': False,
                'unite_imu_method': 0,            # RSUSB HID IMU 멈춤 방지 (PX4 내장 IMU 사용)
                'pointcloud.enable': False,       # 드라이버 레벨 PointCloud는 끄고 offboard_depth에서 경량 생성
                'align_depth.enable': ParameterValue(enable_vio, value_type=bool),
                'depth_module.depth_profile': depth_profile,
                'rgb_camera.color_profile': color_profile,
                'clip_distance': 5.0,
            }],
            output='screen',
            condition=IfCondition(start_camera),
        ),

        # --- 2. D435i 내장 IMU 필터 + RGB-D VIO -> PX4 브리지 (실내 GPS 미사용 시) ---
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter',
            parameters=[{
                'use_mag': False,
                'publish_tf': False,
                'world_frame': 'enu',
            }],
            remappings=[
                ('/imu/data_raw', '/camera/camera/imu'),
                ('/imu/data', '/imu/data'),
            ],
            output='screen',
            condition=IfCondition(enable_vio),
        ),
        Node(
            package='rtabmap_odom',
            executable='rgbd_odometry',
            name='rgbd_odometry',
            parameters=[{
                'frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'publish_tf': False,              # TF는 px4_to_rviz가 발행 (충돌 방지)
                'wait_imu_to_init': False,
                'approx_sync': True,
                'Odom/Strategy': '1',             # Frame-to-Frame (라즈베리파이 CPU 절약)
                'Odom/GuessMotion': 'false',      # 제자리 회전 시 가짜 관성 이동 외삽 방지
                'Odom/ResetCountdown': '1',
                'Vis/MinInliers': '15',
                'Vis/MaxFeatures': '400',
            }],
            remappings=[
                ('rgb/image', '/camera/camera/color/image_raw'),
                ('depth/image', '/camera/camera/aligned_depth_to_color/image_raw'),
                ('rgb/camera_info', '/camera/camera/color/camera_info'),
                ('imu', '/imu/data'),
            ],
            output='screen',
            condition=IfCondition(enable_vio),
        ),
        Node(
            package='drone_control',
            executable='vio_to_px4',
            name='vio_to_px4',
            output='screen',
            condition=IfCondition(enable_vio),
        ),
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            parameters=[{
                'frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'subscribe_depth': True,
                'subscribe_rgb': True,
                'approx_sync': True,
                'publish_tf': False,
            }],
            remappings=[
                ('rgb/image', '/camera/camera/color/image_raw'),
                ('depth/image', '/camera/camera/aligned_depth_to_color/image_raw'),
                ('rgb/camera_info', '/camera/camera/color/camera_info'),
                ('odom', '/odom'),
            ],
            output='screen',
            condition=IfCondition(enable_rtabmap_slam),
        ),

        # --- 3. Static TF 브로드캐스터 ---
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_map_odom',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        ),
        # base_link -> camera_link (전방 10cm, 수평 0도 장착)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_base_camera',
            arguments=['0.1', '0', '0', '0', '0', '0', 'base_link', 'camera_link'],
        ),

        # --- 4. PX4 NED -> ROS 2 ENU 변환 및 자세/경로 퍼블리셔 ---
        Node(
            package='drone_control',
            executable='px4_to_rviz',
            name='px4_to_rviz',
            output='screen',
        ),

        # --- 5. Offboard 깊이 기반 3D 매핑 + 장애물 회피 제어 노드 ---
        Node(
            package='drone_control',
            executable='offboard_depth',
            name='offboard_depth',
            output='screen',
            parameters=[{
                'mission': mission,
                'takeoff_altitude': ParameterValue(takeoff_altitude, value_type=float),
                'max_altitude': ParameterValue(max_altitude, value_type=float),
                'hover_duration': ParameterValue(hover_duration, value_type=float),
                'avoid_distance': ParameterValue(avoid_distance, value_type=float),
                'auto_arm': ParameterValue(auto_arm, value_type=bool),
                'auto_spin_map': ParameterValue(auto_spin_map, value_type=bool),
                'publish_grid_map': True,
                'grid_resolution': 0.2,
                'grid_size': 30.0,
                'grid_inflation': 0.45,
                'camera_pitch_deg': ParameterValue(camera_pitch_deg, value_type=float),
                'depth_topic': depth_topic,
                'camera_info_topic': camera_info_topic,
                'publish_cloud': ParameterValue(publish_cloud, value_type=bool),
                'column_stride': 3,
                'row_stride': 3,
                'map_voxel': 0.10,
                'map_stride': 1,
                'map_max_points': 40000,
                'map_publish_period': 0.25,
                'overhead_enable': True,
                'ceiling_clearance': 0.7,
                'scan_at_waypoints': False,
                'depth_max': 5.0,
                'safe_distance': 3.5,
                'corridor_half_width': 0.8,
            }],
        ),
    ])
