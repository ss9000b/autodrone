#!/usr/bin/env python3
"""
PX4 Offboard 모드 자율비행 노드.

동작 순서:
  1. OffboardControlMode 를 2Hz 이상으로 계속 발행 (PX4 요구사항)
  2. 10회 이상 발행된 뒤 Offboard 모드 전환 + 시동(arm)
  3. 이륙 -> 미션 -> 착륙

미션 2가지 (`mission` 파라미터):
  orbit  기둥 둘레를 도는 원 궤도. 기둥 위치를 코드가 알고 있다.
  avoid  직선 목표로 가면서 라이다로 장애물을 실시간 회피한다(gap following).
         기둥 위치를 쓰지 않는다 — 모르는 장애물도 피한다.

좌표계 주의: PX4 는 NED 입니다. z 가 **음수**여야 위로 올라갑니다 (고도 3m = -3.0).
             이 파일의 좌표는 전부 PX4 로컬 NED 이고, Gazebo 월드 좌표가 아닙니다.
             변환 규칙은 CLAUDE.md 함정 10번을 보세요 (축 교환 + 원점 이동).

실행:
    ros2 run drone_control offboard_waypoint
    ros2 run drone_control offboard_waypoint --ros-args -p mission:=avoid
    ros2 run drone_control offboard_waypoint --ros-args -p takeoff_altitude:=8.0
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)


def wrap_pi(angle):
    """각도를 -pi ~ +pi 로 접는다.

    각도 비교는 반드시 이걸 거쳐야 한다. 안 그러면 +179도와 -179도가
    358도 차이로 계산돼서, 바로 옆 방향을 "정반대"로 판정한다.
    """
    return (angle + math.pi) % (2.0 * math.pi) - math.pi
def orbit_waypoints(center_x, center_y, radius, points, z):
    """기둥 중심을 한 바퀴 도는 waypoint 목록 (PX4 로컬 NED).

    원점에서 가장 가까운 원주 지점으로 진입해야 기둥을 가로지르지 않는다.
    진입 직전 감속용 중간점을 하나 두는데, 없으면 남은 관성이 전부 기둥
    방향이라 원주를 0.38m 파고든다.
    """
    entry = math.atan2(-center_y, -center_x)

    def point(angle, r):
        return (center_x + r * math.cos(angle),
                center_y + r * math.sin(angle),
                z)

    result = [point(entry, radius + 1.0), point(entry, radius)]
    for i in range(1, points + 1):
        result.append(point(entry + 2.0 * math.pi * i / points, radius))
    return result

class OffboardWaypoint(Node):

    def __init__(self):
        super().__init__('offboard_waypoint')

        # PX4 가 발행하는 토픽은 BEST_EFFORT + TRANSIENT_LOCAL 이어야 수신됩니다.
        # 이 QoS 가 안 맞으면 콜백이 아예 안 불려서 "왜 가만히 있지?" 상태가 됩니다.
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # --- 공통 ---
        self.declare_parameter('takeoff_altitude', 3.0)
        self.declare_parameter('accept_radius', 0.4)
        self.declare_parameter('accept_radius_z', 0.8)
        self.declare_parameter('arm_timeout', 30.0)
        self.declare_parameter('mission', 'orbit')          # 'orbit' | 'avoid' | 'course'

        # --- 회피(gap following) ---
        self.declare_parameter('safe_distance', 3.5)        # 이보다 가까우면 막힌 것
        self.declare_parameter('corridor_half_width', 1.0)  # 통로 반폭[m]
        self.declare_parameter('lookahead', 1.0)            # 당근 거리
        self.declare_parameter('steer_max_deg', 90.0)       # 좌우 최대 조향
        self.declare_parameter('steer_step_deg', 5.0)       # 후보 각도 간격
        self.declare_parameter('scan_min_range', 0.5)       # 이보다 가까우면 자기 기체
        self.declare_parameter('scan_timeout', 1.0)         # 스캔 끊김 판정
        self.declare_parameter('backoff_step', 1.0)         # 다 막혔을 때 물러날 거리

        # 아래 좌표는 전부 **PX4 로컬 NED**(북, 동)입니다. 월드 좌표가 아닙니다.
        #
        # PX4 로컬 원점은 월드 원점이 아니라 **기체가 시동을 건 지점**입니다.
        # SITL 은 기체를 Gazebo (1.01, 0.98) 에 스폰하므로
        # (PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_run.sh:130 하드코딩),
        # 월드 좌표를 PX4 좌표로 바꾸려면 축 교환 + 원점 이동을 **둘 다** 해야 합니다:
        #
        #     북 = (Gazebo y) - 0.98      동 = (Gazebo x) - 1.01
        #
        # my.world 의 기둥 Gazebo (5, 0) → PX4 (-0.98, 3.99).
        # 축 교환만 하고 원점을 빼먹어 (0, 5) 로 돌린 적이 있는데,
        # 1.41m 어긋난 원을 그려 기둥 표면 0.18m 까지 파고들었습니다.
        self.declare_parameter('orbit_center_north', -0.98)
        self.declare_parameter('orbit_center_east', 3.99)

        # 회피 시험용 직선 목표. 기둥이 경로 한가운데 오도록 기둥의 2배 지점.
        self.declare_parameter('avoid_goal_north', -1.96)
        self.declare_parameter('avoid_goal_east', 7.98)

        self.takeoff_alt = float(self.get_parameter('takeoff_altitude').value)
        self.accept_radius = float(self.get_parameter('accept_radius').value)
        self.accept_radius_z = float(
            self.get_parameter('accept_radius_z').value)
        self.arm_timeout = float(self.get_parameter('arm_timeout').value)
        self.mission = self.get_parameter('mission').value

        self.safe_distance = float(self.get_parameter('safe_distance').value)
        self.corridor_half_width = float(
            self.get_parameter('corridor_half_width').value)
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.steer_max = math.radians(
            float(self.get_parameter('steer_max_deg').value))
        self.steer_step = math.radians(
            float(self.get_parameter('steer_step_deg').value))
        self.scan_min_range = float(self.get_parameter('scan_min_range').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.backoff_step = float(self.get_parameter('backoff_step').value)

        self.center_x = float(self.get_parameter('orbit_center_north').value)
        self.center_y = float(self.get_parameter('orbit_center_east').value)
        self.avoid_goal = (
            float(self.get_parameter('avoid_goal_north').value),
            float(self.get_parameter('avoid_goal_east').value),
        )

        # --- 발행 ---
        self.pub_offboard_mode = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)

        # --- 구독 ---
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self._on_local_position, px4_qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status',
            self._on_status, px4_qos)
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, 10)

        self.local_pos = VehicleLocalPosition()
        self.status = VehicleStatus()
        self.setpoint_counter = 0
        self.scan = None
        self.scan_time = None    # 스캔 수신 시각 — 끊김 감지용
        self.avoid_side = 0      # 회피 방향 고정: +1 왼쪽 / -1 오른쪽 / 0 없음

        # 경로 (x=북, y=동, z=아래). 고도는 takeoff_alt 로 채웁니다.
        z = -float(self.takeoff_alt)

        if self.mission == 'course':
            # worlds/my.world 의 5구간 코스.
            # 월드는 Gazebo 좌표라 (북 = y - 0.98, 동 = x - 1.01) 로 바꾼 값입니다.
            #
            #   구간            Gazebo x    PX4(북, 동)     방식
            #   1 빨간 기둥        5       (-0.98, 3.99)   한 바퀴 선회
            #   2 주황 지그재그  11~17     ( 0.00, 17.99)  라이다 회피
            #   3 노란 기둥       21       ( 0.00, 21.99)  라이다 회피
            #   4 초록 통로     25~31      ( 0.00, 31.99)  라이다 회피
            #   5 ㄷ자 막힘     35~39      ( 0.00, 35.99)  직진 후 착륙
            self.waypoints = []
            self.waypoint_modes = []

            def add(points, mode):
                self.waypoints.extend(points)
                self.waypoint_modes.extend([mode] * len(points))

            # 1구간 — 기둥 한 바퀴
            add(orbit_waypoints(self.center_x, self.center_y, 2.5, 48, z),
                'orbit')

            # 2~4구간 — 라이다 회피로 통과.
            # 구간마다 통과 지점을 두는 이유: 목표를 멀리 하나만 두면
            # 틈으로 안 들어가고 장애물 전체를 우회해 버립니다.
            add([(0.0,  7.99, z),    # 기둥을 벗어나 중심선 복귀
                 (0.0, 17.99, z),    # 주황 지그재그 통과
                 (0.0, 21.99, z),    # 노란 기둥 틈 통과
                 (0.0, 31.99, z)],   # 초록 일자 통로 통과
                'avoid')

            # 5구간 — ㄷ자 안은 좌우가 다 막혀 회피 로직이 못 들어갑니다.
            # 착륙 지점은 아는 자리이므로 라이다를 끄고 직진합니다.
            add([(0.0, 35.99, z)], 'direct')

        elif self.mission == 'avoid':
            # 회피는 기둥 좌표를 쓰지 않습니다 — 위치를 모르는 채로 피해야 합니다.
            self.waypoints = [
                (self.avoid_goal[0], self.avoid_goal[1], z),
                (0.0, 0.0, z),
            ]
            self.waypoint_modes = ['avoid'] * len(self.waypoints)
        else:
            center_x = self.center_x         # 기둥 중심 (PX4 로컬 NED)
            center_y = self.center_y
            orbit_radius = 2.5               # 기둥 반지름 0.5m + 여유
            orbit_points = 48

            # 원점에서 가장 가까운 원주 지점으로 진입해야 기둥을 가로지르지 않습니다.
            entry_angle = math.atan2(-center_y, -center_x)

            def orbit_point(angle):
                return (
                    center_x + orbit_radius * math.cos(angle),
                    center_y + orbit_radius * math.sin(angle),
                    z,
                )

            def radial_point(angle, radius):
                return (
                    center_x + radius * math.cos(angle),
                    center_y + radius * math.sin(angle),
                    z,
                )

            self.waypoints = [
                (0.0, 0.0, z),
                radial_point(entry_angle, orbit_radius + 1.0),  # 감속용 — 한 번 멈춤
                orbit_point(entry_angle),                       # 진입점
            ]

            # 기둥 중심으로 정확히 한 바퀴
            for index in range(1, orbit_points + 1):
                self.waypoints.append(orbit_point(
                    entry_angle + 2.0 * math.pi * index / orbit_points))

            # 원 궤도 시작점으로 돌아온 뒤 착륙
            self.waypoints.append((0.0, 0.0, z))
            self.waypoint_modes = ['orbit'] * len(self.waypoints)
        self.wp_index = 0
        self.state = 'INIT'   # INIT -> TAKEOFF -> MISSION -> LAND -> DONE

        self.create_timer(0.1, self._loop)   # 10Hz
        self.get_logger().info(
            f'offboard_waypoint 시작 — 미션 {self.mission}, '
            f'이륙고도 {self.takeoff_alt}m, waypoint {len(self.waypoints)}개')

    # ------------------------------------------------------------------
    # 콜백
    # ------------------------------------------------------------------
    def _on_local_position(self, msg):
        self.local_pos = msg

    def _on_status(self, msg):
        self.status = msg

    def _on_scan(self, msg):
        self.scan = msg
        self.scan_time = self.get_clock().now()

        valid = []

        for index, distance in enumerate(msg.ranges):
            if (math.isfinite(distance)
                    and self.scan_min_range <= distance <= msg.range_max):
                angle = msg.angle_min + index * msg.angle_increment
                valid.append((distance, math.degrees(angle)))

        if valid:
            distance, angle_deg = min(valid)
            self.get_logger().info(
                f'라이다 최근접 물체: {distance:.2f}m, 각도 {angle_deg:.1f}도',
                throttle_duration_sec=1.0)

    # ------------------------------------------------------------------
    # 명령 헬퍼
    # ------------------------------------------------------------------
    def _send_command(self, command, **params):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = params.get('param1', 0.0)
        msg.param2 = params.get('param2', 0.0)
        msg.param7 = params.get('param7', 0.0)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._now_us()
        self.pub_command.publish(msg)

    def _now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def arm(self):
        self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                           param1=1.0)
        self.get_logger().info('시동(arm) 명령 전송')

    def engage_offboard(self):
        # param1=1(커스텀 모드), param2=6(OFFBOARD)
        self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                           param1=1.0, param2=6.0)
        self.get_logger().info('Offboard 모드 전환 명령 전송')

    def land(self):
        self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info('착륙 명령 전송')

    def _publish_offboard_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = self._now_us()
        self.pub_offboard_mode.publish(msg)

    def _publish_setpoint(self, x, y, z, yaw=0.0):
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.yaw = float(yaw)
        msg.timestamp = self._now_us()
        self.pub_setpoint.publish(msg)

    def _yaw_toward_center(self):
        """기둥 중심을 향하는 yaw[rad]. orbit 미션 전용.

        PX4 yaw 는 북쪽 기준, 동쪽 방향이 양수입니다.
        따라서 atan2(동쪽차, 북쪽차) 순서 — x/y 를 바꿔 넣으면 90도 틀어집니다.
        """
        return math.atan2(self.center_y - self.local_pos.y,
                          self.center_x - self.local_pos.x)

    # ------------------------------------------------------------------
    # 회피 (gap following)
    #
    # 장애물의 위치를 추정하지 않는다. 매 tick 스캔을 다시 보고 "지금 어느
    # 방향이 뚫려 있나"만 고른다. 예전 _insert_detour() 는 정면 거리 하나로
    # 기둥 위치를 추정해 우회 waypoint 를 미리 끼워넣고 그 뒤로는 라이다를
    # 보지 않는 open-loop 였고, 추정이 빗나가 실제로 충돌했다.
    # ------------------------------------------------------------------
    def _scan_usable(self):
        """스캔이 살아 있고 최신인가. 죽었으면 전진하지 않는다."""
        if self.scan is None or self.scan_time is None:
            return False

        age = (self.get_clock().now() - self.scan_time).nanoseconds / 1e9
        return age < self.scan_timeout

    def _valid_beams(self):
        """(각도[rad], 거리[m]) 중 쓸 만한 것만 넘긴다."""
        scan = self.scan

        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance):
                continue

            # scan_min_range 미만은 라이다가 자기 기체를 읽은 값이다.
            if distance < self.scan_min_range or distance > scan.range_max:
                continue

            angle = scan.angle_min + index * scan.angle_increment
            yield -angle, distance

    def _corridor_clear(self, angle_body):
        """angle_body 방향으로 뻗은 '통로'가 비어 있나.

        통로는 **각도가 아니라 폭(미터)** 으로 잡는다. 각도(콘)로 잡으면
        가까워질수록 덮는 폭이 좁아진다 — ±25도 콘은 0.8m 앞에서 좌우
        ±0.34m 밖에 못 본다. 그래서 바로 옆의 기둥이 판정에서 빠지고,
        시뮬레이션에서 기둥 표면 0.33m 까지 파고들었다.

        빔을 통로 좌표(forward, lateral)로 바꿔서 직사각형으로 판정한다.
        """
        for angle, distance in self._valid_beams():
            rel = wrap_pi(angle - angle_body)

            forward = distance * math.cos(rel)
            if forward <= 0.0 or forward > self.safe_distance:
                continue          # 뒤쪽이거나 아직 먼 것

            if abs(distance * math.sin(rel)) < self.corridor_half_width:
                return False

        return True

    def _nearest_obstacle_angle(self):
        """가장 가까운 장애물의 기체 기준 각도[rad]. 아무것도 없으면 0(정면)."""
        nearest = math.inf
        nearest_angle = 0.0

        for angle, distance in self._valid_beams():
            if distance < nearest:
                nearest = distance
                nearest_angle = angle

        return nearest_angle

    def _choose_direction(self, desired_body):
        """목표에서 가장 적게 벗어나면서 뚫려 있는 방향. 없으면 None."""
        if self._corridor_clear(desired_body):
            self.avoid_side = 0
            return desired_body

        offsets = []
        count = int(self.steer_max / self.steer_step)
        for i in range(1, count + 1):
            offsets.append(i * self.steer_step)
            offsets.append(-i * self.steer_step)

        # 이미 한쪽으로 피하는 중이면 그쪽을 먼저 본다.
        # 이 정렬이 없으면 좌우 후보가 번갈아 뽑혀 기체가 제자리에서 떤다.
        if self.avoid_side:
            offsets.sort(
                key=lambda a: (0 if a * self.avoid_side > 0 else 1, abs(a)))

        for offset in offsets:
            candidate = desired_body + offset

            # 뒤로는 가지 않는다 — 라이다로 확인한 방향만 신뢰한다.
            if abs(candidate) > self.steer_max:
                continue

            if self._corridor_clear(candidate):
                self.avoid_side = 1 if offset > 0 else -1
                return candidate

        return None

    def _fly_avoiding(self, target):
        """목표로 가되 막히면 뚫린 쪽으로 우회한다.

        target 은 바꾸지 않는다. 매 tick setpoint 방향만 다시 고른다.

        **yaw 는 조향 방향이 아니라 목표 방향에 고정한다.** 라이다가 360도라
        기수를 돌릴 이유가 없고, 조향에 묶으면
        조향 -> yaw -> 기수 회전 -> desired_body 변화 -> 조향 으로 되먹임이
        생긴다. 실제로 기수 명령이 4초 만에 35도~172도를 오가며 진동했고,
        그 사이 기둥 3.05m -> 0.70m 로 빨려 들어가 접촉했다.
        """
        x = self.local_pos.x
        y = self.local_pos.y
        z = target[2]
        heading = float(self.local_pos.heading)

        goal_bearing = math.atan2(target[1] - y, target[0] - x)
        goal_distance = math.hypot(target[0] - x, target[1] - y)

        # 라이다가 죽었거나 끊겼으면 전진하지 않는다. 실기체에서 특히 중요.
        if not self._scan_usable():
            self._publish_setpoint(x, y, z, yaw=heading)
            self.get_logger().warn('라이다 스캔 없음/끊김 — 정지',
                                   throttle_duration_sec=2.0)
            return

        desired_body = wrap_pi(goal_bearing - heading)

        # 목표가 뒤에 있으면 제자리에서 기수부터 돌린다.
        # 안 보이는 방향으로 움직이면 안 된다.
        if abs(desired_body) > self.steer_max:
            self._publish_setpoint(x, y, z, yaw=goal_bearing)
            return

        chosen = self._choose_direction(desired_body)

        if chosen is None:
            # 좌우가 다 막혔다. 그 자리에 서 있으면 관성/바람으로 계속 밀려
            # 들어가므로, 가장 가까운 장애물 반대쪽으로 물러난다.
            back = wrap_pi(self._nearest_obstacle_angle() + math.pi)
            world_back = wrap_pi(heading + back)

            self._publish_setpoint(x + self.backoff_step * math.cos(world_back),
                                   y + self.backoff_step * math.sin(world_back),
                                   z, yaw=goal_bearing)
            self.get_logger().warn('전방 좌우 모두 막힘 — 후퇴',
                                   throttle_duration_sec=2.0)
            return

        # 고른 방향으로 lookahead 앞에 "당근"을 놓고 따라간다.
        world_dir = wrap_pi(heading + chosen)
        step = min(self.lookahead, goal_distance)

        self._publish_setpoint(x + step * math.cos(world_dir),
                               y + step * math.sin(world_dir),
                               z,
                               yaw=goal_bearing)

        if chosen != desired_body:
            self.get_logger().info(
                f'회피 — 목표 {math.degrees(desired_body):+.0f}도 → '
                f'조향 {math.degrees(chosen):+.0f}도, '
                f'남은거리 {goal_distance:.1f}m',
                throttle_duration_sec=1.0)

    # ------------------------------------------------------------------
    # 메인 루프
    # ------------------------------------------------------------------
    def _loop(self):
        # Offboard 하트비트는 어떤 상태에서도 끊기면 안 됩니다.
        self._publish_offboard_mode()

        if self.state == 'INIT':
            self._publish_setpoint(0.0, 0.0, -float(self.takeoff_alt))
            self.setpoint_counter += 1

            # PX4 는 Offboard 전환 전에 setpoint 스트림이 먼저 들어와 있길 요구합니다.
            if self.setpoint_counter < 10:
                return

            # 브리지(XRCE Agent)가 /fmu/in/vehicle_command 구독을 아직 못 잡았으면
            # 발행한 명령이 아무 에러 없이 그냥 버려집니다. 매칭될 때까지 기다립니다.
            if self.pub_command.get_subscription_count() == 0:
                self.get_logger().warn(
                    '브리지가 /fmu/in/vehicle_command 를 아직 구독하지 않았습니다 — 대기 중',
                    throttle_duration_sec=2.0)
                return

            in_offboard = (
                self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)
            armed = (
                self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED)

            if in_offboard and armed:
                self.get_logger().info('Offboard + 시동 확인 — 이륙 시작')
                self.state = 'TAKEOFF'
                return

            # 명령을 한 번만 쏘면 유실됐을 때 조용히 실패합니다.
            # 상태가 확인될 때까지 1초 간격으로 재시도하고, 안 되면 포기합니다.
            if self.setpoint_counter % 10 == 0:
                if not in_offboard:
                    self.engage_offboard()
                if not armed:
                    self.arm()

            if self.setpoint_counter * 0.1 > self.arm_timeout:
                self.get_logger().error(
                    f'{self.arm_timeout:.0f}초 안에 Offboard/시동에 실패했습니다 '
                    f'(nav_state={self.status.nav_state}, '
                    f'arming_state={self.status.arming_state}). '
                    'QGroundControl 메시지에서 거부 사유를 확인하세요.')
                self.state = 'ABORT'
            return

        if self.state == 'ABORT':
            raise SystemExit(1)

        if self.state == 'TAKEOFF':
            target = (0.0, 0.0, -float(self.takeoff_alt))
            self._publish_setpoint(*target)
            if self._reached(target):
                self.get_logger().info('이륙 완료 — 미션 시작')
                self.state = 'MISSION'
            return

        if self.state == 'MISSION':
            target = self.waypoints[self.wp_index]
            mode = self.waypoint_modes[self.wp_index]

            if mode == 'avoid':
                self._fly_avoiding(target)
            elif mode == 'orbit':
                self._publish_setpoint(*target, yaw=self._yaw_toward_center())
            else:
                # 'direct' — 라이다를 보지 않고 그대로 간다.
                # 아는 자리로만 쓸 것. 모르는 공간에 쓰면 그냥 박는다.
                self._publish_setpoint(
                    *target,
                    yaw=math.atan2(target[1] - self.local_pos.y,
                                   target[0] - self.local_pos.x))

            if self._reached(target):
                self.get_logger().info(
                    f'waypoint {self.wp_index + 1}/{len(self.waypoints)} '
                    f'[{mode}] 도달 {target}')
                self.wp_index += 1
                self.avoid_side = 0   # 구간이 바뀌면 회피 방향 고정을 푼다

                if self.wp_index >= len(self.waypoints):
                    self.state = 'LAND'
                    self.land()
            return

        if self.state == 'LAND':
            # 착륙은 PX4 내장 모드가 처리하므로 setpoint 를 더 보내지 않습니다.
            if self.status.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
                self.get_logger().info('착륙 및 시동 해제 완료')
                self.state = 'DONE'
            return

        if self.state == 'DONE':
            # 타이머 콜백 안에서 rclpy.shutdown() 을 부르면 spin 이 안 빠져나와
            # 노드가 그대로 매달립니다. SystemExit 는 spin 밖으로 전파됩니다.
            raise SystemExit(0)

    def _reached(self, target):
        """수평/수직 도달 판정을 분리한다.

        3D 거리 하나로 판정하면 고도 오차가 수평 여유를 통째로 잡아먹는다.
        실제로 이륙 오버슛(고도 +0.43m)이 accept_radius 0.4m 를 넘겨서
        수평으로 8cm 앞까지 가고도 11초간 공중에 멈춘 적이 있다.
        """
        dx = self.local_pos.x - target[0]
        dy = self.local_pos.y - target[1]
        dz = self.local_pos.z - target[2]

        horizontal = math.sqrt(dx * dx + dy * dy)
        return (horizontal < self.accept_radius
                and abs(dz) < self.accept_radius_z)


def main(args=None):
    rclpy.init(args=args)
    node = OffboardWaypoint()
    code = 0
    try:
        rclpy.spin(node)
    except SystemExit as e:
        code = e.code or 0
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C / SIGTERM — 트레이스백 없이 조용히 종료합니다.
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    main()
