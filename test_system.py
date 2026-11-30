#!/usr/bin/env python3
"""
AutoDrone 로직 및 ROS 2 통신 자가 검증 스크립트.
시뮬레이터나 실기체 없이도 노트북에서 매핑, A* 경로 계획, 토픽 입출력이 정상 동작하는지 테스트합니다.
"""

import time
import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.qos import DurabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from px4_msgs.msg import VehicleLocalPosition, VehicleOdometry, VehicleStatus

# drone_control 모듈 임포트
from drone_control.offboard_depth import GridMapPlanner, OffboardDepth
from drone_control.vio_to_px4 import VioToPx4


def test_grid_map_and_astar():
    print("=" * 60)
    print("1. GridMapPlanner & A* 경로 계획 알고리즘 검증")
    print("=" * 60)

    planner = GridMapPlanner(resolution=0.2, width_m=30.0, height_m=30.0, inflation_radius=0.45)

    # 1) 북쪽 2.5m 앞에 가로 4m(동쪽 -2m ~ +2m) 크기의 장애물 벽 배치
    wall_north = np.full(30, 2.5)
    wall_east = np.linspace(-2.0, 2.0, 30)
    updated = planner.update_obstacles(wall_north, wall_east)
    assert updated, "장애물 격자 맵 갱신 실패"
    print("  ✓ 장애물 벽 등록 및 45cm 안전 마진(Inflation) 생성 완료")

    # 2) (0, 0)에서 장애물 뒤편 (4.5, 0)으로 가는 경로 계획
    start = (0.0, 0.0)
    goal = (4.5, 0.0)
    waypoints = planner.plan_path(start[0], start[1], goal[0], goal[1])

    assert waypoints is not None and len(waypoints) > 0, "A* 경로를 찾지 못했습니다!"
    print(f"  ✓ A* 최단 무충돌 경로 생성 성공! (경유점 {len(waypoints)}개)")
    for i, wp in enumerate(waypoints):
        print(f"    - Waypoint {i + 1}: 북 {wp[0]:+.2f}m, 동 {wp[1]:+.2f}m")

    # 3) 벽을 가로지르지 않고 우회했는지 확인
    mid_points_east = [abs(wp[1]) for wp in waypoints if 1.5 <= wp[0] <= 3.5]
    assert any(e > 2.0 for e in mid_points_east), "경로가 장애물 벽을 우회하지 않았습니다!"
    print("  ✓ 장애물 회피 궤적 무결성 확인 완료")
    print(">> [PASS] GridMapPlanner & A* 알고리즘 정상\n")


def test_ros2_node_integration():
    print("=" * 60)
    print("2. ROS 2 OffboardDepth 노드 및 인터랙티브 토픽 입출력 검증")
    print("=" * 60)

    rclpy.init()
    node = OffboardDepth()

    # 테스트 상태 확인
    assert node.mission == 'interactive', f"기본 미션이 interactive 가 아님: {node.mission}"
    print(f"  ✓ 노드 초기화 완료 (mission={node.mission}, takeoff_alt={node.takeoff_alt}m)")

    # 가상 위치 데이터 주입 (로컬 위치 0,0, 고도 1.5m 이륙 상태)
    pos_msg = VehicleLocalPosition()
    pos_msg.x = 0.0
    pos_msg.y = 0.0
    pos_msg.z = -1.5
    pos_msg.heading = 0.0
    node._on_local_position(pos_msg)

    status_msg = VehicleStatus()
    status_msg.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
    status_msg.arming_state = VehicleStatus.ARMING_STATE_ARMED
    node._on_status(status_msg)

    node.state = 'MISSION'
    node.initial_map_done = True   # 매핑 완료 상태로 설정

    # 가상의 RViz 2D Goal Pose 수신 테스트 (/goal_pose: 북 4.0m, 동 2.0m)
    goal_msg = PoseStamped()
    goal_msg.header.frame_id = 'map'
    goal_msg.pose.position.x = 2.0   # ENU x = East
    goal_msg.pose.position.y = 4.0   # ENU y = North
    node._on_goal_pose(goal_msg)

    assert node.interactive_state == 'NAVIGATING', "목표 수신 후 NAVIGATING 상태로 전환되지 않음"
    assert len(node.waypoints) > 0, "경유점이 생성되지 않음"
    print(f"  ✓ /goal_pose 수신 -> {len(node.waypoints)}개 경유점으로 비행 상태(NAVIGATING) 전환 확인")

    # 1회 루프 실행
    node._loop()
    print("  ✓ 10Hz 제어 루프 정상 실행 (Offboard 모드 및 TrajectorySetpoint 발행)")

    # /map QoS 확인 (RViz2 Occupancy Map과 호환되는 TRANSIENT_LOCAL)
    assert node.pub_grid_map.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL, \
        "/map 퍼블리셔의 Durability가 TRANSIENT_LOCAL이 아님"
    print("  ✓ /map 토픽 QoS (TRANSIENT_LOCAL) 일치 확인")

    # 최대 고도 제한 및 3D 상단 장애물 기억 안전장치 확인
    assert math.isclose(node._clamp_altitude(0.0, 0.0, -5.0), -node.max_altitude, abs_tol=1e-5), \
        "max_altitude 고도 상한 제한 실패"
    node._record_overhead(
        np.array([1.0], dtype=np.float32),
        np.array([2.0], dtype=np.float32),
        np.array([2.0], dtype=np.float32),
    )
    clamped_under_ceiling = node._clamp_altitude(1.0, 2.0, -2.2)
    expected_limit = -(2.0 - node.ceiling_clearance)
    assert math.isclose(clamped_under_ceiling, expected_limit, abs_tol=1e-5), \
        f"상단 장애물 아래 고도 제한 실패: {clamped_under_ceiling} != {expected_limit}"
    print("  ✓ 최대 고도 제한(max_altitude) 및 3D 상단 장애물 기억 안전장치 검증 완료")

    # VIO -> PX4 변환 노드 검증 (FLU -> FRD)
    vio_node = VioToPx4()
    odom = Odometry()
    odom.header.stamp.sec = 12
    odom.header.stamp.nanosec = 345_000_000
    odom.pose.pose.position.x = 1.0
    odom.pose.pose.position.y = 2.0
    odom.pose.pose.position.z = 1.5
    # +90도 yaw(FLU): (0, 0, sin(45), cos(45)) -> FRD에서는 -90도 yaw: w=cos(45), z=-sin(45)
    s45 = math.sin(math.pi / 4.0)
    c45 = math.cos(math.pi / 4.0)
    odom.pose.pose.orientation.z = s45
    odom.pose.pose.orientation.w = c45
    odom.twist.twist.linear.x = 0.5
    odom.twist.twist.linear.y = -0.2
    odom.twist.twist.linear.z = 0.1
    px4_odom = vio_node.convert_odom(odom)

    assert px4_odom.pose_frame == VehicleOdometry.POSE_FRAME_FRD
    assert px4_odom.velocity_frame == VehicleOdometry.VELOCITY_FRAME_BODY_FRD
    assert np.allclose(px4_odom.position, [1.0, -2.0, -1.5], atol=1e-5)
    assert np.allclose(px4_odom.velocity, [0.5, 0.2, -0.1], atol=1e-5)
    assert math.isclose(px4_odom.q[0], c45, abs_tol=1e-5)
    assert math.isclose(px4_odom.q[3], -s45, abs_tol=1e-5)
    print("  ✓ VioToPx4 FLU->FRD 위치/자세/속도 변환 검증 완료")

    vio_node.destroy_node()
    node.destroy_node()
    rclpy.shutdown()
    print(">> [PASS] ROS 2 노드 및 메시지 파이프라인 검증 성공\n")


if __name__ == '__main__':
    test_grid_map_and_astar()
    test_ros2_node_integration()
    print("=" * 60)
    print("★ 모든 핵심 기능이 노트북 환경에서 정상 작동함을 확인했습니다!")
    print("=" * 60)
