#!/usr/bin/env python3
"""
PX4 Offboard 자율비행 — **깊이 카메라(RealSense D435/D455) 판**.

`offboard_waypoint.py`(라이다판)를 카메라로 옮긴 것입니다. 원본은 그대로 두세요.
미션 구성과 waypoint 좌표는 같으므로 두 센서의 결과를 직접 비교할 수 있습니다.

시뮬은 `iris_depth_camera` 로 띄웁니다:

    bash run_sim.sh iris_depth_camera
    ros2 run drone_control offboard_depth --ros-args -p mission:=course

────────────────────────────────────────────────────────────────────────
센서만 바뀐 게 아닙니다 — 라이다 360도 vs 카메라 전방 86도
────────────────────────────────────────────────────────────────────────
시야가 좁아지면서 제어 로직 세 군데가 달라져야 합니다. 라이다판 코드를
그대로 가져오면 **안 보이는 방향으로 움직이는** 코드가 됩니다.

  1. **기수를 목표와 진행방향의 한가운데에 둡니다.**

         진행 방향 = 목표방위 + offset      (최대 ±75도)
         기수(yaw) = 목표방위 + offset/2

     둘 다 기수에서 |offset|/2 만큼 떨어지므로 **가는 곳과 가려는 곳이
     동시에 화면 안**에 들어옵니다. 기수를 목표에만 고정하면 우회 한계가
     반시야(±38도)에 묶여 슬라럼 벽을 못 돕니다 — 두 번째 주황 벽을
     북쪽으로 돌려면 약 50도가 필요합니다. 반대로 기수를 진행 방향에만
     묶으면 조향→기수→조향 되먹임으로 진동합니다.

  2. 후보는 **본 적 있는 방향**만 씁니다(`_observed`). 점이 없는 것과
     안 본 것은 다릅니다. 구분하지 않으면 한 번도 향한 적 없는 쪽을
     "비었다"고 판단해 그대로 날아갑니다. 안 본 쪽이 남아 있으면
     **이동하기 전에 기수부터 돌려서 봅니다.**

  3. 다 막혔을 때 라이다판은 "최근접 장애물 반대쪽"으로 물러났습니다.
     뒤가 안 보이는 카메라로 그러면 안 됩니다. 대신 **지나온 자리
     (breadcrumb)로 되돌아갑니다.** 방금 통과한 지점이라 비어 있는 게
     확실한 유일한 방향입니다.

  4. **본 것을 기억합니다.** 이게 없으면 화면을 벗어나는 순간 장애물이
     사라집니다. 합성 테스트에서 세 가지 증상이 전부 여기서 나왔습니다:
       - 기둥 정면 5m: 회피하다 기둥이 ±43도 밖으로 나가자 "비었다"로
         판정해 코너를 깎음. 최소 1.08m(표면 0.58m). 라이다판은 1.57m.
       - 기둥 정면 3m 에서 시작: 좌우가 안 보여 영구 교착(90초 정지).
       - 기둥 틈 3.0m: 후퇴만 반복하며 통과 실패.
     본 점을 **월드 NED 로 저장**해두고 매 tick 기체 좌표로 되돌려 씁니다.
     기수를 돌리면 기억이 넓어지므로 **회전 + 기억 = 넓은 시야** 가 됩니다.
     움직이는 장애물은 잔상이 남습니다 — `memory_seconds` 가 그 수명입니다.

yaw 는 조향이 아니라 **목표 방향**에 묶습니다(라이다판과 동일).
조향에 묶으면 조향→yaw→기수회전→desired_body 변화→조향 되먹임으로
진동합니다. 라이다판에서 실제로 기수가 4초 만에 35~172도를 오갔습니다.
목표에 묶어두면 부수효과로 **조향 ±30도가 반시야 43도 안에 들어와서**
날아가는 방향이 항상 화면 안에 있습니다.

────────────────────────────────────────────────────────────────────────
좌표 규약 (CLAUDE.md 함정 11번이 여기서 또 나올 자리)
────────────────────────────────────────────────────────────────────────
ROS 깊이영상은 **optical frame** — x 오른쪽, y 아래, z 앞.

    앞   Z = depth[v, u]
    오른 X = Z * (u - cx) / fx        ← u 가 클수록 오른쪽
    아래 Y = Z * (v - cy) / fy

PX4 body 는 FRD(앞-오른-아래)라 **부호가 그대로 맞습니다.** 라이다(FLU)와
달리 뒤집지 않습니다. 뒤집으면 거울상으로 판단해 장애물 쪽으로 조향합니다.
합성 영상 테스트로는 이 부호를 못 잡습니다 — 만드는 쪽과 쓰는 쪽이 같은
규약이면 자기 자신과만 일치하기 때문입니다. **실제 영상으로 대조하세요.**
`_on_depth` 가 찍는 `카메라 최근접 물체: N도` 부호가 실제 장애물 방향과
맞는지 보면 됩니다(오른쪽 장애물 = +).

빔은 기체 자세로 **수평 정렬**한 뒤 씁니다. 안 하면 기체가 기울 때
지면이 밴드에 들어와 "정면이 막혔다"가 되고, 뱅크 중에는 반대로 옆의
장애물을 놓칩니다.

좌표계 주의: PX4 는 NED. 고도 3m = z -3.0. 이 파일의 좌표는 전부 PX4
로컬 NED 이고 Gazebo 월드 좌표가 아닙니다(CLAUDE.md 함정 10번).
"""

import heapq
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, MapMetaData, Odometry, Path
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)


class GridMapPlanner:
    """2D 점유 격자 지도(Occupancy Grid) 작성 및 A* 최단 무충돌 경로 생성기."""

    def __init__(self, resolution=0.2, width_m=30.0, height_m=30.0, inflation_radius=0.45):
        self.res = float(resolution)
        self.cols = int(width_m / self.res)
        self.rows = int(height_m / self.res)
        self.ox = float(width_m / 2.0)   # East 방향 원점 오프셋 (m)
        self.oy = float(height_m / 2.0)  # North 방향 원점 오프셋 (m)
        self.inflation_cells = max(1, int(math.ceil(inflation_radius / self.res)))

        # 0: 빈 공간(Free), 100: 점유/인플레이션(Lethal Obstacle), -1: 미탐색
        self.grid = np.zeros((self.rows, self.cols), dtype=np.int8)
        self.occupied_raw = np.zeros((self.rows, self.cols), dtype=bool)

    def world_to_grid(self, north, east):
        c = int((east + self.ox) / self.res)
        r = int((north + self.oy) / self.res)
        return c, r

    def grid_to_world(self, c, r):
        east = c * self.res - self.ox + 0.5 * self.res
        north = r * self.res - self.oy + 0.5 * self.res
        return north, east

    def is_in_bounds(self, c, r):
        return 0 <= c < self.cols and 0 <= r < self.rows

    def update_obstacles(self, norths, easts):
        """D435i에서 감지된 장애물 좌표(PX4 NED)를 받아 격자 맵을 갱신하고 안전 마진을 인플레이션."""
        if norths.size == 0:
            return False

        cols = np.floor((easts + self.ox) / self.res).astype(int)
        rows = np.floor((norths + self.oy) / self.res).astype(int)

        valid = (cols >= 0) & (cols < self.cols) & (rows >= 0) & (rows < self.rows)
        cols = cols[valid]
        rows = rows[valid]

        updated = False
        for c, r in zip(cols, rows):
            if not self.occupied_raw[r, c]:
                self.occupied_raw[r, c] = True
                updated = True
                self.grid[r, c] = 100
                r_min = max(0, r - self.inflation_cells)
                r_max = min(self.rows, r + self.inflation_cells + 1)
                c_min = max(0, c - self.inflation_cells)
                c_max = min(self.cols, c + self.inflation_cells + 1)
                for ir in range(r_min, r_max):
                    for ic in range(c_min, c_max):
                        if (ir - r) ** 2 + (ic - c) ** 2 <= self.inflation_cells ** 2:
                            if self.grid[ir, ic] < 55:
                                self.grid[ir, ic] = 55
        return updated

    def plan_path(self, start_north, start_east, goal_north, goal_east):
        """A* 알고리즘으로 현재 드론 위치에서 목표 지점까지의 최단 무충돌 경로를 탐색."""
        sc, sr = self.world_to_grid(start_north, start_east)
        gc, gr = self.world_to_grid(goal_north, goal_east)

        if not self.is_in_bounds(sc, sr) or not self.is_in_bounds(gc, gr):
            return None

        # 목표 지점이 장애물 내부/경계선인 경우 가장 가까운 빈 셀로 목표 보정
        if self.grid[gr, gc] >= 50:
            best_dist, best_c, best_r = float('inf'), gc, gr
            search_r = self.inflation_cells + 4
            for dr in range(-search_r, search_r + 1):
                for dc in range(-search_r, search_r + 1):
                    nc, nr = gc + dc, gr + dr
                    if self.is_in_bounds(nc, nr) and self.grid[nr, nc] < 50:
                        d = math.hypot(dr, dc)
                        if d < best_dist:
                            best_dist, best_c, best_r = d, nc, nr
            if best_dist < float('inf'):
                gc, gr = best_c, best_r
            else:
                return None

        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (-1, -1, 1.414)
        ]

        open_set = []
        heapq.heappush(open_set, (0.0, (sc, sr)))
        came_from = {}
        g_score = {(sc, sr): 0.0}

        found = False
        while open_set:
            _, current = heapq.heappop(open_set)
            cc, cr = current

            if (cc, cr) == (gc, gr):
                found = True
                break

            for dc, dr, cost in neighbors:
                nc, nr = cc + dc, cr + dr
                if not self.is_in_bounds(nc, nr) or self.grid[nr, nc] >= 50:
                    continue

                tentative_g = g_score[current] + cost
                neighbor = (nc, nr)
                if tentative_g < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + math.hypot(nc - gc, nr - gr)
                    heapq.heappush(open_set, (f_score, neighbor))

        if not found:
            return None

        # 경로 역추적
        cells = [(gc, gr)]
        curr = (gc, gr)
        while curr in came_from:
            curr = came_from[curr]
            cells.append(curr)
        cells.reverse()

        # 시야선(Line-of-Sight) 체크로 불필요한 경유점 단순화(Smoothing)
        return self._simplify_path(cells)

    def _line_of_sight(self, c1, r1, c2, r2):
        """Bresenham 알고리즘을 통한 장애물 직진 가능 여부 판정."""
        dc, dr = abs(c2 - c1), abs(r2 - r1)
        sc = 1 if c1 < c2 else -1
        sr = 1 if r1 < r2 else -1
        err = dc - dr
        c, r = c1, r1
        while True:
            if not self.is_in_bounds(c, r) or self.grid[r, c] >= 50:
                return False
            if c == c2 and r == r2:
                break
            e2 = 2 * err
            if e2 > -dr:
                err -= dr
                c += sc
            if e2 < dc:
                err += dc
                r += sr
        return True

    def _simplify_path(self, cells):
        if len(cells) <= 2:
            return [self.grid_to_world(c, r) for c, r in cells]

        simplified = [cells[0]]
        i = 0
        while i < len(cells) - 1:
            next_i = i + 1
            for j in range(len(cells) - 1, i, -1):
                if self._line_of_sight(cells[i][0], cells[i][1], cells[j][0], cells[j][1]):
                    next_i = j
                    break
            simplified.append(cells[next_i])
            i = next_i

        return [self.grid_to_world(c, r) for c, r in simplified]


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


class OffboardDepth(Node):

    def __init__(self):
        super().__init__('offboard_depth')

        # PX4 가 발행하는 토픽은 BEST_EFFORT + TRANSIENT_LOCAL 이어야 수신됩니다.
        # 이 QoS 가 안 맞으면 콜백이 아예 안 불려서 "왜 가만히 있지?" 상태가 됩니다.
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # --- 공통 ---
        self.declare_parameter('takeoff_altitude', 1.5)     # 실기체 안전 기본 1.5m
        self.declare_parameter('accept_radius', 0.4)
        self.declare_parameter('accept_radius_z', 0.8)
        self.declare_parameter('arm_timeout', 30.0)
        self.declare_parameter('mission', 'interactive')    # 'interactive' | 'hover' | 'avoid' | 'orbit' | 'course'
        self.declare_parameter('auto_arm', False)           # 실기체 안전을 위해 기본 수동(조종기) 전환
        self.declare_parameter('stationary_until_armed', True)   # True: 시동 전 실내 지상 테스트 시 드리프트 방지용 원점(0,0,0) 고정
        self.declare_parameter('hover_duration', 10.0)      # hover 미션 호버링 시간[s]
        self.declare_parameter('avoid_distance', 5.0)       # avoid 미션 전진 거리[m]

        # --- 격자 지도(Occupancy Grid) 및 A* 자율 경로 계획 ---
        self.declare_parameter('publish_grid_map', True)    # /map 발행 여부
        self.declare_parameter('grid_resolution', 0.2)      # 격자 해상도[m] (0.2m = 20cm)
        self.declare_parameter('grid_size', 30.0)           # 격자 맵 한 변의 크기[m]
        self.declare_parameter('grid_inflation', 0.45)      # 기체 반경(F330) 감안한 장애물 안전 마진[m]
        self.declare_parameter('auto_spin_map', True)       # 이륙 직후 360도 회전 주변 매핑 수행 여부

        # --- 깊이 카메라 ---
        # 시뮬(gazebo_ros_camera)과 실제 RealSense 의 토픽 이름이 다르므로
        # 파라미터로 뺍니다. 실기체 RealSense D435i 기본 토픽:
        #   /camera/depth/image_rect_raw (또는 /camera/camera/depth/image_rect_raw)
        self.declare_parameter('depth_topic', '/camera/depth/image_rect_raw')
        self.declare_parameter('camera_info_topic', '/camera/depth/camera_info')
        self.declare_parameter('depth_min', 0.15)     # D435i 최소 스테레오 인식 거리 (~15~20cm)
        self.declare_parameter('depth_max', 5.0)      # 실환경 D435i 신뢰 거리[m]
        self.declare_parameter('camera_pitch_deg', 0.0)   # 카메라 하향 장착 각도 (0도=수평, 양수=하향)
        self.declare_parameter('band_half_height', 0.8)   # 수평 밴드 반높이[m]
        self.declare_parameter('column_stride', 3)    # 열 솎아내기 (3 -> 141x80 3D 형상 유지)
        self.declare_parameter('row_stride', 3)       # 행 솎아내기
        self.declare_parameter('min_hit_pixels', 3)   # 이만큼 모여야 장애물로 인정
        self.declare_parameter('memory_seconds', 3.0)   # 본 것을 기억하는 시간. 0 이면 끔

        # --- 상단(천장) 사각지대 안전장치 ---
        self.declare_parameter('max_altitude', 2.5)        # 소프트웨어 최대 상승 고도 상한[m]
        self.declare_parameter('min_altitude', 0.5)        # 상단 회피 제한 시 최소 안전 고도[m]
        self.declare_parameter('ceiling_clearance', 0.7)   # 기억된 상단 장애물 아래 최소 여유[m]
        self.declare_parameter('overhead_cell_size', 0.4)  # 상단 장애물 기억 격자 크기[m]
        self.declare_parameter('overhead_enable', True)    # 3D 상단 장애물 기억 안전장치 사용 여부

        # --- RViz2 시각화 ---
        # 라즈베리파이 4 CPU 절약을 위해 실기체에서는 기본 False
        self.declare_parameter('publish_cloud', False)
        self.declare_parameter('cloud_frame', 'map')     # px4_to_rviz 와 동일
        self.declare_parameter('map_voxel', 0.25)        # 누적 지도 격자[m]
        self.declare_parameter('map_max_points', 300000)
        self.declare_parameter('map_publish_period', 1.0)

        # --- 제자리 스캔 (고도 x 기수) ---
        # 실기체에서는 불필요한 배터리 소모 및 모터 부하 방지를 위해 기본 False
        self.declare_parameter('scan_at_waypoints', False)  # 구간마다 훑을지
        self.declare_parameter('scan_altitudes', [1.5, 3.0, 4.5])  # 훑을 고도[m]
        self.declare_parameter('scan_yaw_steps', 4)       # 한 고도에서 볼 방향 수
        self.declare_parameter('scan_yaw_span_deg', 360.0)
        self.declare_parameter('scan_settle', 1.5)        # 자리마다 머무는 시간[s]
        self.declare_parameter('scan_accept_z', 0.3)      # 고도 도달 판정[m]

        # 지도에 담을 높이 범위. PX4 로컬 원점(=이륙 지점) 기준, 위가 +.
        # 바닥을 안 빼면 점의 절반이 지면입니다(고도 3m 에서 앞 5.4m 지면이 보입니다).
        self.declare_parameter('map_height_min', 0.3)
        self.declare_parameter('map_height_max', 6.0)
        self.declare_parameter('map_stride', 2)            # 지도용 추가 솎아내기
        self.declare_parameter('camera_offset_x', 0.1)     # 기체 원점 → 카메라[m]

        # --- 회피(gap following) ---
        # safe_distance 가 라이다판(3.5)보다 큽니다. 조향 한계가 시야에 묶여
        # 있어서(±38도) **일찍 틀지 않으면 각도가 모자랍니다.** 정면 기둥까지
        # D 일 때 통로 반폭 W 를 확보하려면 대략 asin(W/D) 이상 틀어야 하는데,
        # D=2.5, W=1.0 이면 35도라 이미 한계 밖입니다. D=4.5 면 13도로 충분합니다.
        self.declare_parameter('safe_distance', 4.5)        # 이보다 가까우면 막힌 것
        self.declare_parameter('corridor_half_width', 1.0)  # 통로 반폭[m]
        self.declare_parameter('lookahead', 1.0)            # 당근 거리

        # 목표 방위에서 얼마나 크게 우회할 수 있나. 기수를 `offset/2` 에 두므로
        # 반시야(43도)의 2배 근처가 상한입니다 — 75/2 = 37.5도.
        # 슬라럼 벽을 돌아나가려면 50도쯤 필요해서 40도로는 모자랍니다.
        self.declare_parameter('max_detour_deg', 75.0)
        self.declare_parameter('steer_step_deg', 5.0)       # 후보 각도 간격
        self.declare_parameter('depth_timeout', 1.0)        # 영상 끊김 판정
        self.declare_parameter('fov_margin_deg', 5.0)       # 화면 가장자리 여유
        self.declare_parameter('backoff_step', 1.0)         # 되돌아갈 최소 거리
        self.declare_parameter('breadcrumb_period', 0.2)    # 지나온 자리 기록 간격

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
        self.auto_arm = bool(self.get_parameter('auto_arm').value)
        self.stationary_until_armed = bool(
            self.get_parameter('stationary_until_armed').value)
        self.hover_duration = float(self.get_parameter('hover_duration').value)
        self.avoid_distance = float(self.get_parameter('avoid_distance').value)
        self.hover_start_time = None

        depth_topic = self.get_parameter('depth_topic').value
        info_topic = self.get_parameter('camera_info_topic').value
        self.depth_min = float(self.get_parameter('depth_min').value)
        self.depth_max = float(self.get_parameter('depth_max').value)
        self.camera_pitch = math.radians(
            float(self.get_parameter('camera_pitch_deg').value))
        self.band_half_height = float(
            self.get_parameter('band_half_height').value)
        self.column_stride = max(1, int(self.get_parameter('column_stride').value))
        self.row_stride = max(1, int(self.get_parameter('row_stride').value))
        self.min_hit_pixels = max(1, int(self.get_parameter('min_hit_pixels').value))
        self.memory_seconds = float(self.get_parameter('memory_seconds').value)
        self.max_altitude = float(self.get_parameter('max_altitude').value)
        self.min_altitude = float(self.get_parameter('min_altitude').value)
        self.ceiling_clearance = float(self.get_parameter('ceiling_clearance').value)
        self.overhead_cell_size = max(0.1, float(self.get_parameter('overhead_cell_size').value))
        self.overhead_enable = bool(self.get_parameter('overhead_enable').value)
        self.overhead_cells = {}

        if self.takeoff_alt > self.max_altitude:
            self.get_logger().warn(
                f'이륙 고도({self.takeoff_alt:.2f}m)가 max_altitude({self.max_altitude:.2f}m)보다 커서 '
                f'{self.max_altitude:.2f}m 로 제한합니다.')
            self.takeoff_alt = self.max_altitude

        self.publish_cloud = bool(self.get_parameter('publish_cloud').value)
        self.cloud_frame = self.get_parameter('cloud_frame').value
        self.map_voxel = float(self.get_parameter('map_voxel').value)
        self.map_max_points = int(self.get_parameter('map_max_points').value)
        self.map_publish_period = float(
            self.get_parameter('map_publish_period').value)

        self.scan_at_waypoints = bool(
            self.get_parameter('scan_at_waypoints').value)
        self.scan_altitudes = [abs(float(a)) for a in
                               self.get_parameter('scan_altitudes').value]
        self.scan_yaw_steps = max(
            1, int(self.get_parameter('scan_yaw_steps').value))
        self.scan_yaw_span = math.radians(
            float(self.get_parameter('scan_yaw_span_deg').value))
        self.scan_settle = float(self.get_parameter('scan_settle').value)
        self.scan_accept_z = float(self.get_parameter('scan_accept_z').value)

        self.map_height_min = float(self.get_parameter('map_height_min').value)
        self.map_height_max = float(self.get_parameter('map_height_max').value)
        self.map_stride = max(1, int(self.get_parameter('map_stride').value))
        self.camera_offset_x = float(self.get_parameter('camera_offset_x').value)

        # 스캔 진행 상태. scan_plan 은 스캔에 들어가는 순간 짜고, 끝나면 다시
        # None 으로 돌려서 다음 스캔 지점에서 새로 짭니다.
        self.scan_plan = None        # [(z, yaw), ...]
        self.scan_index = 0
        self.scan_hold_since = None

        self.safe_distance = float(self.get_parameter('safe_distance').value)
        self.corridor_half_width = float(
            self.get_parameter('corridor_half_width').value)
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.max_detour = math.radians(
            float(self.get_parameter('max_detour_deg').value))
        self.steer_step = math.radians(
            float(self.get_parameter('steer_step_deg').value))
        self.depth_timeout = float(self.get_parameter('depth_timeout').value)
        self.fov_margin = math.radians(
            float(self.get_parameter('fov_margin_deg').value))
        self.backoff_step = float(self.get_parameter('backoff_step').value)
        self.breadcrumb_period = float(
            self.get_parameter('breadcrumb_period').value)

        self.center_x = float(self.get_parameter('orbit_center_north').value)
        self.center_y = float(self.get_parameter('orbit_center_east').value)
        self.avoid_goal = (
            float(self.get_parameter('avoid_goal_north').value),
            float(self.get_parameter('avoid_goal_east').value),
        )

        # 격자 맵 플래너 초기화
        self.publish_grid_map = bool(self.get_parameter('publish_grid_map').value)
        grid_res = float(self.get_parameter('grid_resolution').value)
        grid_size = float(self.get_parameter('grid_size').value)
        grid_infl = float(self.get_parameter('grid_inflation').value)
        self.auto_spin_map = bool(self.get_parameter('auto_spin_map').value)
        self.grid_planner = GridMapPlanner(
            resolution=grid_res, width_m=grid_size, height_m=grid_size, inflation_radius=grid_infl)

        # --- 발행 ---
        self.pub_offboard_mode = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.pub_setpoint = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.pub_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.pub_points = self.create_publisher(
            PointCloud2, '/drone/obstacle_points', 1)
        self.pub_map = self.create_publisher(
            PointCloud2, '/drone/obstacle_map', 1)
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub_grid_map = self.create_publisher(
            OccupancyGrid, '/map', map_qos)
        self.pub_planned_path = self.create_publisher(
            Path, '/drone/planned_path', 10)

        # --- 구독 ---
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self._on_local_position, px4_qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status',
            self._on_status, px4_qos)
        self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude',
            self._on_attitude, px4_qos)
        self.create_subscription(
            Image, depth_topic, self._on_depth, 10)
        self.create_subscription(
            CameraInfo, info_topic, self._on_camera_info, 10)
        # /camera/depth/... 와 /camera/camera/depth/... 양쪽 네임스페이스 모두 호환 구독
        alt_depth = (
            '/camera/depth/image_rect_raw'
            if depth_topic.startswith('/camera/camera/')
            else '/camera/camera/depth/image_rect_raw'
        )
        alt_info = (
            '/camera/depth/camera_info'
            if info_topic.startswith('/camera/camera/')
            else '/camera/camera/depth/camera_info'
        )
        if alt_depth != depth_topic:
            self.create_subscription(Image, alt_depth, self._on_depth, 10)
        if alt_info != info_topic:
            self.create_subscription(CameraInfo, alt_info, self._on_camera_info, 10)
        self.create_subscription(
            PoseStamped, '/goal_pose', self._on_goal_pose, 10)
        self.create_subscription(
            Odometry, '/odom', self._on_vio_odom, 10)

        self.local_pos = VehicleLocalPosition()
        self.status = VehicleStatus()
        self.setpoint_counter = 0

        # 카메라 내부 파라미터 — CameraInfo 를 받기 전에는 회피하지 않습니다.
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None
        self.half_fov = None
        self.usable_fov = math.radians(38.0)   # CameraInfo 오면 덮어씁니다
        self.pixel_grid = None      # (열 인덱스, 행 인덱스) 캐시

        # 수평 밴드에서 뽑은 장애물 점들 (기체 기준 수평면, 앞/오른쪽[m]).
        # 현재 프레임 + 기억을 합쳐 매 프레임 다시 만듭니다.
        self.obstacle_forward = None
        self.obstacle_right = None
        self.depth_time = None

        # 누적 지도 — 기억(3초)은 제어용이라 금방 지워지므로, 보기용으로
        # 따로 쌓습니다. 복셀 격자로 중복만 걸러 무한정 커지지 않게 합니다.
        self.map_voxels = set()
        self.map_north = []
        self.map_east = []
        self.map_up = []
        self.map_time = None
        self.map_full_warned = False

        # 기억: (시각, 그때의 기수, 그때의 고도, 북 배열, 동 배열). 월드 NED 로 저장해야
        # 기체가 움직이거나 돌아도 같은 자리를 가리킵니다.
        # 기수를 같이 남기는 이유: **어느 방향을 봤는지**를 알아야 합니다.
        # 점이 없다는 것은 "비었다"일 수도 "안 봤다"일 수도 있는데,
        # 둘을 구분하지 못하면 안 본 쪽으로 태연히 날아갑니다.
        self.memory = deque()

        self.roll = 0.0
        self.pitch = 0.0
        self.att_yaw = 0.0
        self.att_received = False
        self.vio_pos_ned = [0.0, 0.0, 0.0]
        self.vio_received = False
        self.last_raw_odom = None

        self.avoid_side = 0      # 회피 방향 고정: +1 오른쪽 / -1 왼쪽 / 0 없음

        # 지나온 자리 — 다 막혔을 때 되돌아갈 곳. 뚫려 있을 때만 기록합니다.
        self.breadcrumbs = deque(maxlen=200)
        self.last_breadcrumb = None

        # 경로 (x=북, y=동, z=아래). 고도는 takeoff_alt 로 채웁니다.
        z = -float(self.takeoff_alt)

        self.initial_map_done = False
        self.spin_yaw_start = None
        self.spin_yaw_progress = 0.0
        self.interactive_state = 'IDLE'   # 'IDLE' | 'NAVIGATING'
        self.hover_pos = (0.0, 0.0, z)
        self.grid_map_publish_time = None

        if self.mission == 'interactive':
            # 지상국 RViz2 연동 모드: 주변 360도 매핑 후 2D Goal Pose 클릭 시 A* 최단경로 자율 이동
            self.waypoints = [(0.0, 0.0, z)]
            self.waypoint_modes = ['direct']
        elif self.mission == 'hover':
            # 실기체 1차 시험용: 이륙 후 일정 시간 호버링하고 안전 착륙
            self.waypoints = [(0.0, 0.0, z)]
            self.waypoint_modes = ['direct']
        elif self.mission == 'avoid':
            # 실기체 회피 시험: 지정 거리(기본 5m) 전진 중 장애물 회피 후 원점 복귀
            self.waypoints = [
                (self.avoid_distance, 0.0, z),
                (0.0, 0.0, z),
            ]
            self.waypoint_modes = ['avoid', 'avoid']
        elif self.mission == 'course':
            # worlds/my.world 의 5구간 코스.
            # 월드는 Gazebo 좌표라 (북 = y - 0.98, 동 = x - 1.01) 로 바꾼 값입니다.
            #
            #   구간            Gazebo x    PX4(북, 동)     방식
            #   1 빨간 기둥        5       (-0.98, 3.99)   한 바퀴 선회
            #   2 주황 지그재그  11~17     ( 0.00, 17.99)  카메라 회피
            #   3 노란 기둥       21       ( 0.00, 21.99)  카메라 회피
            #   4 초록 통로     25~31      ( 0.00, 31.99)  카메라 회피
            #   5 ㄷ자 막힘     35~39      ( 0.00, 35.99)  직진 후 착륙
            self.waypoints = []
            self.waypoint_modes = []

            def add(points, mode):
                self.waypoints.extend(points)
                self.waypoint_modes.extend([mode] * len(points))

            # 1구간 — 기둥 한 바퀴
            add(orbit_waypoints(self.center_x, self.center_y, 2.5, 48, z),
                'orbit')

            # 2~4구간 — 카메라 회피로 통과.
            # 구간마다 통과 지점을 두는 이유: 목표를 멀리 하나만 두면
            # 틈으로 안 들어가고 장애물 전체를 우회해 버립니다.
            passes = [(0.0,  7.99, z),    # 기둥을 벗어나 중심선 복귀
                      (0.0, 17.99, z),    # 주황 지그재그 통과
                      (0.0, 21.99, z),    # 노란 기둥 틈 통과
                      (0.0, 31.99, z)]    # 초록 일자 통로 통과

            for point in passes:
                add([point], 'avoid')
                # 도착한 자리에서 제자리 스캔. **같은 좌표를 한 번 더** 넣습니다.
                # 'avoid' 가 도착으로 끝나고 'scan' 이 그 자리를 이어받습니다.
                if self.scan_at_waypoints:
                    add([point], 'scan')

            # 5구간 — ㄷ자 안은 좌우가 다 막혀 회피 로직이 못 들어갑니다.
            # 착륙 지점은 아는 자리이므로 카메라를 보지 않고 직진합니다.
            add([(0.0, 35.99, z)], 'direct')

        else:  # orbit
            self.waypoints = orbit_waypoints(
                self.center_x, self.center_y, 2.5, 48, z)
            self.waypoints.insert(0, (0.0, 0.0, z))
            self.waypoints.append((0.0, 0.0, z))
            self.waypoint_modes = ['orbit'] * len(self.waypoints)

        self.wp_index = 0
        self.state = 'INIT'   # INIT -> TAKEOFF -> MISSION -> LAND -> DONE

        self.create_timer(0.1, self._loop)   # 10Hz
        self.get_logger().info(
            f'offboard_depth 시작 — 미션 {self.mission}, '
            f'이륙고도 {self.takeoff_alt}m, waypoint {len(self.waypoints)}개, '
            f'깊이 토픽 {depth_topic}')

    # ------------------------------------------------------------------
    # 콜백
    # ------------------------------------------------------------------
    def _is_armed(self):
        return self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def _pos_x(self):
        if self.stationary_until_armed and not self._is_armed():
            return 0.0
        if self.vio_received:
            return self.vio_pos_ned[0]
        v = float(self.local_pos.x)
        if getattr(self.local_pos, 'xy_valid', True) and math.isfinite(v):
            return v
        return 0.0

    def _pos_y(self):
        if self.stationary_until_armed and not self._is_armed():
            return 0.0
        if self.vio_received:
            return self.vio_pos_ned[1]
        v = float(self.local_pos.y)
        if getattr(self.local_pos, 'xy_valid', True) and math.isfinite(v):
            return v
        return 0.0

    def _pos_z(self):
        if not self._is_armed():
            # 시동 전(손으로 들고 걸어 다니며 매핑할 때)에는 고도 드리프트로 벽이 바닥 필터에 잘리지 않도록 z=0 고정
            return 0.0
        v = float(self.local_pos.z)
        if getattr(self.local_pos, 'z_valid', True) and math.isfinite(v):
            return v
        if self.vio_received:
            return self.vio_pos_ned[2]
        return 0.0

    def _heading(self):
        if self.att_received:
            return self.att_yaw
        h = float(self.local_pos.heading)
        if math.isfinite(h) and (getattr(self.local_pos, 'xy_valid', True) and abs(h) > 1e-6):
            return h
        return self.att_yaw if self.vio_received else 0.0

    def _on_vio_odom(self, msg: Odometry):
        """카메라 VIO(/odom, FLU)에서 보행/비행 이동 변위 및 자세 보조 수신.

        제자리 회전 시 시차(Parallax)로 인한 가짜 위치 이동과 트래킹 리셋 순간이동을 제거하면서,
        모터가 꺼진 상태에서도 드론을 손에 들고 걸어 다니며 매핑할 수 있도록 변위를 누적합니다.
        """
        px = float(msg.pose.pose.position.x)
        py = float(msg.pose.pose.position.y)
        pz = float(msg.pose.pose.position.z)
        qx = float(msg.pose.pose.orientation.x)
        qy = float(msg.pose.pose.orientation.y)
        qz = float(msg.pose.pose.orientation.z)
        qw = float(msg.pose.pose.orientation.w)
        if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(pz)
                and math.isfinite(qx) and math.isfinite(qy)
                and math.isfinite(qz) and math.isfinite(qw)):
            return

        odom_yaw = math.atan2(2.0 * (qw * qz + qx * qy),
                              1.0 - 2.0 * (qy * qy + qz * qz))
        y_frd, z_frd = -qy, -qz
        vio_yaw_ned = math.atan2(2.0 * (qw * z_frd + qx * y_frd),
                                 1.0 - 2.0 * (y_frd * y_frd + z_frd * z_frd))

        if not self.att_received:
            # 카메라 단독 VIO 테스트 시에는 중력 센서 기준이 없어 pitch/roll 이 누적 드리프트하므로
            # 수평(roll=0, pitch=0)을 유지하고 yaw 회전만 추출하여 장애물이 바닥 필터에 잘리지 않게 함
            self.roll = 0.0
            self.pitch = 0.0
            self.att_yaw = vio_yaw_ned

        curr_heading = self._heading() if self.att_received else vio_yaw_ned
        if self.last_raw_odom is None:
            self.last_raw_odom = (px, py, pz, odom_yaw, curr_heading)
            self.vio_received = True
            return

        prev_px, prev_py, prev_pz, prev_odom_yaw, prev_heading = self.last_raw_odom
        dx_o = px - prev_px
        dy_o = py - prev_py
        dz_o = pz - prev_pz
        step_xy = math.hypot(dx_o, dy_o)
        dyaw = abs(wrap_pi(curr_heading - prev_heading))
        self.last_raw_odom = (px, py, pz, odom_yaw, curr_heading)
        self.vio_received = True

        # 1) 트래킹 리셋 점프(>0.30m/frame) 및 정지 노이즈(<8mm/frame) 제거
        # 2) 제자리 빠른 회전(프레임당 >1.5도 회전 중 <4.5cm 시차 흔들림) 억제
        if 0.008 <= step_xy <= 0.30 and not (dyaw > math.radians(1.5) and step_xy < 0.045):
            c_o, s_o = math.cos(prev_odom_yaw), math.sin(prev_odom_yaw)
            df = dx_o * c_o + dy_o * s_o
            dr = dx_o * s_o - dy_o * c_o
            c_h, s_h = math.cos(curr_heading), math.sin(curr_heading)
            self.vio_pos_ned[0] += df * c_h - dr * s_h
            self.vio_pos_ned[1] += df * s_h + dr * c_h
            if self._is_armed() and math.isfinite(dz_o) and abs(dz_o) <= 0.25:
                self.vio_pos_ned[2] -= dz_o

    def _on_local_position(self, msg):
        self.local_pos = msg

    def _on_status(self, msg):
        self.status = msg

    def _on_attitude(self, msg):
        """자세 쿼터니언에서 roll/pitch/yaw 를 뽑는다.

        빔을 수평 정렬하는 데 씁니다. 또한 실내(GPS/VIO 없음)에서
        local_pos.heading 이 NaN 일 때 att_yaw 를 사용하여 드론 회전 시
        3D 점군과 2D 지도가 정상적으로 회전하며 매핑되도록 합니다.
        """
        w, x, y, zq = (float(msg.q[0]), float(msg.q[1]),
                       float(msg.q[2]), float(msg.q[3]))
        if not (math.isfinite(w) and math.isfinite(x) and math.isfinite(y) and math.isfinite(zq)):
            return

        self.roll = math.atan2(2.0 * (w * x + y * zq),
                               1.0 - 2.0 * (x * x + y * y))
        self.pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - zq * x))))
        self.att_yaw = math.atan2(2.0 * (w * zq + x * y),
                                  1.0 - 2.0 * (y * y + zq * zq))
        self.att_received = True

    def _on_camera_info(self, msg):
        """내부 파라미터. 한 번만 받아도 되지만 계속 갱신해도 무해합니다."""
        fx = float(msg.k[0])
        fy = float(msg.k[4])

        if fx <= 0.0 or fy <= 0.0:
            return

        first = self.fx is None

        self.fx = fx
        self.fy = fy
        self.cx = float(msg.k[2])
        self.cy = float(msg.k[5])
        self.half_fov = math.atan2(max(self.cx, msg.width - self.cx), fx)

        # 쓸 수 있는 반시야. 가장자리는 왜곡/노이즈가 크므로 여유를 뺍니다.
        self.usable_fov = max(math.radians(5.0), self.half_fov - self.fov_margin)

        # 기수를 `목표방위 + offset/2` 에 두므로 우회 각도의 절반이 시야
        # 안에 들어와야 합니다. 넘으면 가는 곳이 화면 밖이 됩니다.
        limit = 2.0 * self.usable_fov
        if self.max_detour > limit:
            self.max_detour = limit

        if first:
            self.get_logger().info(
                f'카메라 정보 수신 — {msg.width}x{msg.height}, '
                f'fx={fx:.1f}, 수평시야 {math.degrees(2 * self.half_fov):.1f}도, '
                f'우회한계 ±{math.degrees(self.max_detour):.0f}도')

    def _on_goal_pose(self, msg):
        """RViz2 상단 '2D Goal Pose' 버튼으로 목표 지점을 클릭했을 때 호출.

        A* 알고리즘으로 안전 무충돌 경로를 계획하고 자율 비행을 시작합니다.
        """
        # RViz2 ENU -> PX4 NED 변환 (ENU x=동, y=북 / NED x=북, y=동)
        goal_east = float(msg.pose.position.x)
        goal_north = float(msg.pose.position.y)
        z = -float(self.takeoff_alt)

        self.get_logger().info(
            f'새로운 목표 지점 수신: [북 {goal_north:+.2f}m, 동 {goal_east:+.2f}m] '
            f'-> A* 최단 무충돌 경로 계획 중...')

        curr_north = self._pos_x()
        curr_east = self._pos_y()

        path = self.grid_planner.plan_path(curr_north, curr_east, goal_north, goal_east)

        if not path or len(path) == 0:
            self.get_logger().warn(
                f'목표 지점({goal_north:.1f}, {goal_east:.1f})까지 도달 가능한 무충돌 경로가 없습니다. '
                '(장애물로 가로막혔거나 탐색 범위를 벗어남)')
            return

        # RViz2 Planned Path 표시용 토픽 발행
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        for pt in path:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(pt[1])   # ENU x = East
            ps.pose.position.y = float(pt[0])   # ENU y = North
            ps.pose.position.z = float(self.takeoff_alt)
            path_msg.poses.append(ps)
        self.pub_planned_path.publish(path_msg)

        # 경로를 웨이포인트 목록으로 등록하고 비행 모드 전환
        self.waypoints = [(pt[0], pt[1], z) for pt in path]
        self.waypoint_modes = ['avoid'] * len(self.waypoints)
        self.wp_index = 0
        self.interactive_state = 'NAVIGATING'
        self.get_logger().info(
            f'★ A* 경로 생성 성공 ({len(self.waypoints)}개 경유점)! '
            f'장애물을 회피하며 목표 지점으로 자율 비행을 시작합니다.')

    def _publish_grid_map_msg(self, now):
        """2D Occupancy Grid Map을 /map 토픽으로 주기적으로 발행 (2Hz)."""
        if not self.publish_grid_map:
            return

        if self.grid_map_publish_time is not None:
            if (now - self.grid_map_publish_time).nanoseconds / 1e9 < 0.5:
                return

        self.grid_map_publish_time = now

        msg = OccupancyGrid()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = self.grid_planner.res
        msg.info.width = self.grid_planner.cols
        msg.info.height = self.grid_planner.rows
        msg.info.origin.position.x = -self.grid_planner.ox
        msg.info.origin.position.y = -self.grid_planner.oy
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0

        msg.data = self.grid_planner.grid.flatten().tolist()
        self.pub_grid_map.publish(msg)

    def _decode_depth(self, msg):
        """깊이영상을 미터 단위 2차원 배열로. 지원 못 하면 None.

        32FC1 : 미터, 값 없음 = NaN/inf   (Gazebo, RealSense 정렬 후)
        16UC1 : 밀리미터, 값 없음 = 0     (실제 RealSense 기본)
        """
        if msg.encoding == '32FC1':
            dtype, scale = np.float32, 1.0
        elif msg.encoding in ('16UC1', 'mono16'):
            dtype, scale = np.uint16, 0.001
        else:
            self.get_logger().error(
                f'지원하지 않는 깊이 인코딩: {msg.encoding}',
                throttle_duration_sec=5.0)
            return None

        if msg.is_bigendian:
            dtype = np.dtype(dtype).newbyteorder('>')

        flat = np.frombuffer(msg.data, dtype=dtype)
        stride = msg.step // np.dtype(dtype).itemsize

        if stride <= 0 or flat.size < msg.height * stride:
            return None

        image = flat[:msg.height * stride].reshape(msg.height, stride)
        image = image[:, :msg.width].astype(np.float32)

        if scale != 1.0:
            image = image * scale
            # 16UC1 은 0 이 "값 없음" 입니다. 0m 로 두면 코앞에 벽이 있는
            # 셈이 되어 영원히 후퇴합니다.
            image[image <= 0.0] = np.nan

        return image

    def _remember(self, now, forward, right):
        """이번 프레임의 점들을 **월드 NED** 로 바꿔 기억에 넣는다.

        기체 좌표로 저장하면 기체가 움직이거나 도는 순간 전부 틀어진다.
        월드로 저장해야 화면 밖으로 나간 기둥이 제자리에 남는다.
        """
        if self.memory_seconds <= 0.0:
            self.memory.clear()

        heading = self._heading()
        c, s = math.cos(heading), math.sin(heading)

        px, py, pz = self._pos_x(), self._pos_y(), self._pos_z()
        north = px + forward * c - right * s
        east = py + forward * s + right * c

        # 고도는 프레임당 하나만 담습니다. 점들은 수평 밴드에서 뽑은
        # 것이라 세로 정보가 이미 없습니다 — 보기용으로 "이 높이에서 봤다"
        # 를 표시하는 값입니다.
        up = -pz
        self.memory.append((now, heading, up, north, east))

        while self.memory:
            age = (now - self.memory[0][0]).nanoseconds / 1e9
            if age <= self.memory_seconds:
                break
            self.memory.popleft()

        return north, east, up

    def _observed(self, world_dir):
        """그 방향을 최근에 **본 적이 있나.**

        점이 없는 것과 안 본 것은 다르다. 이 구분이 없으면 카메라가 한 번도
        향한 적 없는 쪽을 "비었다"고 판단해 그대로 날아간다.
        """
        for entry in self.memory:
            if abs(wrap_pi(world_dir - entry[1])) <= self.usable_fov:
                return True

        return False

    def _make_cloud(self, north, east, up):
        """PX4 NED 점들을 RViz2 용 PointCloud2 로.

        **RViz 는 ENU 입니다** — x=동, y=북, z=위. NED 를 그대로 넣으면
        지도가 90도 돌아가고 땅속에 박힙니다(px4_to_rviz.py 와 같은 이유).
        """
        count = int(north.size)

        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.cloud_frame
        msg.height = 1
        msg.width = count
        msg.fields = [
            PointField(name='x', offset=0,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,
                       datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,
                       datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * count
        msg.is_dense = True

        data = np.empty((count, 3), dtype=np.float32)
        data[:, 0] = east          # ENU x
        data[:, 1] = north         # ENU y
        data[:, 2] = up            # ENU z
        msg.data = data.tobytes()

        return msg

    def _clear_current_fov_from_map(self):
        """현재 카메라 시야각(FOV) 안쪽에 남아 있던 옛날 누적 점(사람 움직임 잔상 등)을 지운다."""
        if not self.map_north:
            return
        heading = self._heading()
        c_h, s_h = math.cos(heading), math.sin(heading)
        px, py = self._pos_x(), self._pos_y()
        half = self.half_fov if self.half_fov is not None else math.radians(43.0)
        tan_fov = math.tan(max(math.radians(20.0), half * 0.98))

        mn = np.asarray(self.map_north, dtype=np.float32)
        me = np.asarray(self.map_east, dtype=np.float32)
        mu = np.asarray(self.map_up, dtype=np.float32)
        dn = mn - px
        de = me - py
        f_old = dn * c_h + de * s_h
        r_old = -dn * s_h + de * c_h

        in_fov = (f_old > 0.05) & (f_old <= self.depth_max) & (np.abs(r_old) <= f_old * tan_fov)
        if not np.any(in_fov):
            return

        keep = ~in_fov
        mn_k, me_k, mu_k = mn[keep], me[keep], mu[keep]
        self.map_north = mn_k.tolist()
        self.map_east = me_k.tolist()
        self.map_up = mu_k.tolist()
        if self.map_north:
            voxel = self.map_voxel
            kept_keys = np.stack([
                np.round(mn_k / voxel),
                np.round(me_k / voxel),
                np.round(mu_k / voxel),
            ], axis=1).astype(np.int32)
            self.map_voxels = set(map(tuple, kept_keys))
        else:
            self.map_voxels.clear()

    def _accumulate_map(self, north, east, up):
        """누적 지도에 새 점을 넣는다. 같은 복셀은 한 번만.

        `up` 은 이제 **점마다 다른 배열**입니다. 예전엔 "그때의 기체 고도"
        스칼라 하나여서, 고도를 아무리 훑어도 단면만 여러 장 쌓였습니다.
        """
        if north.size == 0:
            return

        voxel = self.map_voxel
        if len(self.map_north) >= self.map_max_points:
            # 가득 찼을 때 영구 중단하지 않고 가장 오래된 10% 점들을 비워 최신 장애물이 계속 저장되도록 유지
            drop = max(1, self.map_max_points // 10)
            del self.map_north[:drop]
            del self.map_east[:drop]
            del self.map_up[:drop]
            if self.map_north:
                kept_keys = np.stack([
                    np.round(np.asarray(self.map_north, dtype=np.float32) / voxel),
                    np.round(np.asarray(self.map_east, dtype=np.float32) / voxel),
                    np.round(np.asarray(self.map_up, dtype=np.float32) / voxel),
                ], axis=1).astype(np.int32)
                self.map_voxels = set(map(tuple, kept_keys))
            else:
                self.map_voxels.clear()

        keys = np.stack([np.round(north / voxel),
                         np.round(east / voxel),
                         np.round(up / voxel)],
                        axis=1).astype(np.int32)

        for i, key in enumerate(map(tuple, keys)):
            if key in self.map_voxels:
                continue
            self.map_voxels.add(key)
            self.map_north.append(float(north[i]))
            self.map_east.append(float(east[i]))
            self.map_up.append(float(up[i]))

    def _publish_clouds(self, now, map_world):
        """실시간 정면 3D 점군(주황색)과 시야 밖 누적 3D 배경 지도(파란색)를 분리하여 내보낸다.

        - 현재 카메라가 보고 있는 정면 시야(FOV)는 파란 잔상을 지우고 **주황색(/drone/obstacle_points)**으로만 표시하여,
          카메라 앞에서 사람이나 손이 움직일 때 파란 잔상에 가려지지 않고 실시간으로 또렷하게 보이게 합니다.
        - 드론을 회전시켜 카메라 시야 밖으로 넘어간 영역은 **파란색(/drone/obstacle_map)**으로 공간에 남아
          360도 주변 장애물 지도를 유지합니다.
        """
        if not self.publish_cloud:
            return

        # 1) 현재 카메라가 바라보는 시야각(FOV) 안의 옛날 파란 잔상 점들을 먼저 지움
        self._clear_current_fov_from_map()

        # 2) 현재 카메라 정면의 실시간 3D 입체 화면은 주황색(/drone/obstacle_points)으로 즉시 발행
        if map_world is not None:
            self.pub_points.publish(self._make_cloud(*map_world))
        elif self.memory:
            self.pub_points.publish(self._make_cloud(
                np.concatenate([e[3] for e in self.memory]),
                np.concatenate([e[4] for e in self.memory]),
                np.concatenate([np.full(e[3].shape, e[2], dtype=np.float32)
                                for e in self.memory])))

        # 3) 시야 밖의 저장된 배경 지도(/drone/obstacle_map, 파란색)를 주기적으로 발행한 뒤,
        #    이번 프레임의 점들을 누적 맵에 저장(고개를 돌리면 파란색으로 남도록)
        if (self.map_time is None
                or (now - self.map_time).nanoseconds / 1e9
                >= self.map_publish_period):
            self.map_time = now
            self.pub_map.publish(self._make_cloud(
                np.asarray(self.map_north, dtype=np.float32),
                np.asarray(self.map_east, dtype=np.float32),
                np.asarray(self.map_up, dtype=np.float32)))

        if map_world is not None:
            self._accumulate_map(*map_world)

    def _recall(self, now):
        """기억을 지금 기체 좌표(수평면, 앞/오른쪽)로 되돌린다."""
        if not self.memory:
            return (np.empty(0, dtype=np.float32),
                    np.empty(0, dtype=np.float32))

        north = np.concatenate([entry[3] for entry in self.memory])
        east = np.concatenate([entry[4] for entry in self.memory])

        heading = self._heading()
        c, s = math.cos(heading), math.sin(heading)

        dn = north - self._pos_x()
        de = east - self._pos_y()

        return (dn * c + de * s, -dn * s + de * c)

    def _on_depth(self, msg):
        """깊이영상 → 기체 수평면의 장애물 점들.

        열마다 가장 가까운 점 하나만 남깁니다. 막는 것은 언제나 최근접
        점이므로 이게 보수적인 선택입니다. **지도는 이 축약을 쓰지 않습니다**
        (`_map_points`) — 축약하면 세로 정보가 사라져 3D 가 안 됩니다.
        """
        if self.fx is None:
            self.get_logger().warn('CameraInfo 대기 중 — 회피 불가',
                                   throttle_duration_sec=5.0)
            return

        image = self._decode_depth(msg)
        if image is None:
            return

        # 픽셀 좌표 격자는 영상 크기가 그대로면 다시 만들 필요가 없습니다.
        shape = (msg.width, msg.height)
        if self.pixel_grid is None or self.pixel_grid[0] != shape:
            us = np.arange(0, msg.width, self.column_stride, dtype=np.float32)
            vs = np.arange(0, msg.height, self.row_stride, dtype=np.float32)
            self.pixel_grid = (shape, us[None, :], vs[:, None])

        _, us, vs = self.pixel_grid
        depth = image[::self.row_stride, ::self.column_stride]

        # optical frame 좌표계
        z_opt = depth                                # 광축 방향 (카메라 정면)
        x_opt = (us - self.cx) / self.fx * depth     # 오른쪽 +
        y_opt = (vs - self.cy) / self.fy * depth     # 아래 +

        # 카메라 하향 각도(camera_pitch: 45도 기울임 장착)를 반영하여 기체 FRD 바디 좌표계로 변환
        c_cam = math.cos(self.camera_pitch)
        s_cam = math.sin(self.camera_pitch)

        forward = z_opt * c_cam - y_opt * s_cam
        right = x_opt
        down = z_opt * s_cam + y_opt * c_cam

        # 기체 기울기를 빼서 수평 정렬 — p_level = Ry(pitch) Rx(roll) p_body
        # 단, 시동(Arm) 전 손으로 잡고 움직이는 지상 테스트 시에는 손의 수평 가속도가
        # IMU roll/pitch 기울기로 오인되어 점군이 관성처럼 출렁이는 것을 막기 위해 수평(0,0)으로 고정합니다.
        if self.stationary_until_armed and not self._is_armed():
            use_roll, use_pitch = 0.0, 0.0
        else:
            use_roll, use_pitch = self.roll, self.pitch
        cr, sr = math.cos(use_roll), math.sin(use_roll)
        cp, sp = math.cos(use_pitch), math.sin(use_pitch)

        f_level = cp * forward + sp * sr * right + sp * cr * down
        r_level = cr * right - sr * down
        d_level = -sp * forward + cp * sr * right + cp * cr * down

        # ── 지도 경로 — 제어가 축약하기 **전에** 갈라냅니다 ──────────────
        map_world = self._map_points(f_level, r_level, d_level, depth)
        if map_world is not None and self.overhead_enable:
            self._record_overhead(*map_world)

        # ── 제어 경로 ────────────────────────────────────────────────
        # 지면(바닥) 오인 방지: 점의 지면 기준 고도(up_level)가 map_height_min 미만이면 바닥이므로 장애물에서 제외.
        # 단, 지상/책상 위 테스트(현재 고도 < 0.5m) 시에는 local_pos.z 가 0m 부근이므로
        # 카메라 정면(d_level ≈ 0) 벽이 잘리지 않도록 기준 고도를 최소 map_height_min + 0.25m 로 보정합니다.
        curr_alt = -self._pos_z()
        effective_alt = curr_alt if curr_alt >= 0.8 else max(curr_alt, self.map_height_min + 0.65)
        up_level = effective_alt - d_level
        valid = (np.isfinite(depth)
                 & (depth >= self.depth_min)
                 & (depth <= self.depth_max)
                 & (np.abs(d_level) < self.band_half_height)
                 & (up_level >= self.map_height_min))

        # 열마다 최근접 점. 유효하지 않은 칸은 inf 로 밀어냅니다.
        horizontal = np.hypot(f_level, r_level)
        horizontal = np.where(valid, horizontal, np.inf)

        rows = np.argmin(horizontal, axis=0)
        columns = np.arange(horizontal.shape[1])
        nearest = horizontal[rows, columns]

        keep = np.isfinite(nearest)
        if np.count_nonzero(keep) < self.min_hit_pixels:
            # 아무것도 안 보이는 것도 정상입니다(빈 하늘). 빈 배열로 둡니다.
            frame_forward = np.empty(0, dtype=np.float32)
            frame_right = np.empty(0, dtype=np.float32)
        else:
            frame_forward = f_level[rows, columns][keep]
            frame_right = r_level[rows, columns][keep]

        now = self.get_clock().now()
        self.depth_time = now
        n_pts, e_pts, _ = self._remember(now, frame_forward, frame_right)
        self.obstacle_forward, self.obstacle_right = self._recall(now)

        if self.publish_grid_map and frame_forward.size > 0:
            self.grid_planner.update_obstacles(n_pts, e_pts)

        self._publish_clouds(now, map_world)

        if self.obstacle_forward.size:
            index = int(np.argmin(np.hypot(self.obstacle_forward,
                                           self.obstacle_right)))

            distance = float(math.hypot(self.obstacle_forward[index],
                                        self.obstacle_right[index]))
            angle = math.degrees(math.atan2(self.obstacle_right[index],
                                            self.obstacle_forward[index]))
            self.get_logger().info(
                f'카메라 최근접 물체: {distance:.2f}m, 각도 {angle:+.1f}도 '
                f'(+오른쪽)', throttle_duration_sec=1.0)

    def _map_points(self, f_level, r_level, d_level, depth):
        """지도용 점 — 밴드도 열최근접도 거치지 않은 원본 프레임.

        제어용과 갈라놓는 이유가 전부입니다. 제어 경로는 (1) 수평 밴드로
        자르고 (2) 열마다 최근접 하나만 남기고 (3) 높이를 기체 고도 하나로
        뭉갭니다. 셋 다 회피에는 옳지만 **세로 정보를 완전히 버립니다.**
        여기서는 점마다 실제 높이를 계산해서 그대로 담습니다.
        """
        if not self.publish_cloud and not self.overhead_enable:
            return None

        s = self.map_stride if self.publish_cloud else max(self.map_stride, 4)
        f = f_level[::s, ::s]
        r = r_level[::s, ::s]
        d = d_level[::s, ::s]
        z = depth[::s, ::s]

        # 카메라가 기체 원점보다 앞에 달려 있습니다
        # (iris_depth_camera.sdf 의 <pose>0.1 0 0</pose>, 실기체 D435 도 마찬가지).
        # 8/12 지상 부호 검증에서 계산 3.98 vs 실측 3.88 로 나타난 그 0.1m 입니다.
        f = f + self.camera_offset_x

        # 점의 실제 고도. d_level 은 **아래가 +** 라 빼야 위가 됩니다.
        # 지상 테스트(고도 < 0.8m) 시에는 카메라 기준 높이를 1.1m 로 두어
        # 카메라 앞 사람(하반신~상반신~머리)과 사물의 3D 입체 형상이 잘리지 않고 온전히 보이도록 합니다.
        curr_alt = -self._pos_z()
        if curr_alt >= 0.8:
            effective_alt = curr_alt
            min_h = self.map_height_min
        else:
            effective_alt = max(curr_alt, 1.1)
            min_h = 0.05
        up = effective_alt - d

        ok = (np.isfinite(z)
              & (z >= self.depth_min)
              & (z <= self.depth_max)
              & (up >= min_h)
              & (up <= self.map_height_max))

        if not np.any(ok):
            return None

        f, r, up = f[ok], r[ok], up[ok]

        heading = self._heading()
        c, sn = math.cos(heading), math.sin(heading)

        px, py = self._pos_x(), self._pos_y()
        return (px + f * c - r * sn,
                py + f * sn + r * c,
                up)

    def _record_overhead(self, north, east, up):
        """기체 비행 고도 위에 있는 장애물(천장/처마 등)의 최저 높이를 격자에 기억한다."""
        curr_alt = max(0.0, -float(self._pos_z()))
        min_overhead_up = max(self.takeoff_alt + 0.2, curr_alt + 0.25)
        mask = up >= min_overhead_up
        if not np.any(mask):
            return

        cell = self.overhead_cell_size
        cns = np.round(north[mask] / cell).astype(np.int32)
        ces = np.round(east[mask] / cell).astype(np.int32)
        ups = up[mask]

        for cn, ce, u in zip(cns.tolist(), ces.tolist(), ups.tolist()):
            key = (cn, ce)
            prev = self.overhead_cells.get(key)
            if prev is None or u < prev:
                self.overhead_cells[key] = u

    def _clamp_altitude(self, x, y, z):
        """최대 고도 제한(max_altitude) 및 기억된 상단 장애물 아래로 고도를 안전 제한."""
        req_alt = -float(z)
        safe_alt = min(req_alt, self.max_altitude)

        if self.overhead_enable and self.overhead_cells:
            cell = self.overhead_cell_size
            min_ceiling = float('inf')
            for px, py in ((float(x), float(y)),
                           (float(self._pos_x()), float(self._pos_y()))):
                key = (int(round(px / cell)), int(round(py / cell)))
                c_up = self.overhead_cells.get(key)
                if c_up is not None and c_up < min_ceiling:
                    min_ceiling = c_up

            if min_ceiling < float('inf'):
                ceiling_limit = max(self.min_altitude, min_ceiling - self.ceiling_clearance)
                if safe_alt > ceiling_limit:
                    self.get_logger().warn(
                        f'상단 장애물({min_ceiling:.2f}m) 기억으로 고도 제한: '
                        f'{safe_alt:.2f}m -> {ceiling_limit:.2f}m',
                        throttle_duration_sec=2.0)
                    safe_alt = ceiling_limit

        if req_alt > self.max_altitude:
            self.get_logger().warn(
                f'max_altitude({self.max_altitude:.2f}m) 초과 요청 차단: '
                f'{req_alt:.2f}m -> {safe_alt:.2f}m',
                throttle_duration_sec=2.0)

        return -safe_alt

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
        clamped_z = self._clamp_altitude(x, y, z)
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(clamped_z)]
        msg.yaw = float(yaw)
        msg.timestamp = self._now_us()
        self.pub_setpoint.publish(msg)

    def _yaw_toward_center(self):
        """기둥 중심을 향하는 yaw[rad]. orbit 미션 전용.

        PX4 yaw 는 북쪽 기준, 동쪽 방향이 양수입니다.
        따라서 atan2(동쪽차, 북쪽차) 순서 — x/y 를 바꿔 넣으면 90도 틀어집니다.
        """
        return math.atan2(self.center_y - self._pos_y(),
                          self.center_x - self._pos_x())

    def _do_scan(self, target):
        """제자리에서 고도 x 기수를 훑는다. 다 끝났으면 True.

        고도만 흔들어서는 안 됩니다. 시야가 86도라 앞면 한 장만 두꺼워질
        뿐이라, 각 고도에서 기수를 한 바퀴 돌려야 '주변 전부'가 됩니다.

        층마다 기수 순서를 뒤집어 지그재그로 돕니다. 매 층 같은 방향부터
        시작하면 층이 바뀔 때마다 한 바퀴를 되감느라 시간을 다 씁니다.
        """
        if self.scan_plan is None:
            base = math.atan2(target[1] - self._pos_y(),
                              target[0] - self._pos_x())
            steps = self.scan_yaw_steps
            yaws = [wrap_pi(base + self.scan_yaw_span * i / steps)
                    for i in range(steps)]

            self.scan_plan = []
            for k, alt in enumerate(self.scan_altitudes):
                order = yaws if k % 2 == 0 else list(reversed(yaws))
                # NED — 고도 alt 는 z = -alt.
                self.scan_plan.extend((-alt, y) for y in order)

            self.scan_index = 0
            self.scan_hold_since = None
            self.get_logger().info(
                f'스캔 시작 ({target[0]:.1f}, {target[1]:.1f}) — '
                f'{len(self.scan_altitudes)}고도 x {steps}방향 '
                f'= {len(self.scan_plan)}자리')

        z, yaw = self.scan_plan[self.scan_index]
        self._publish_setpoint(target[0], target[1], z, yaw=yaw)

        if not self._depth_usable():
            self.get_logger().warn('스캔 중 깊이 영상 없음/끊김',
                                   throttle_duration_sec=2.0)

        # 고도와 기수가 **둘 다** 자리 잡은 뒤부터 머무는 시간을 셉니다.
        # 회전 중에 세면 흐릿한 프레임이 그대로 지도에 들어갑니다.
        settled = (abs(self._pos_z() - z) < self.scan_accept_z
                   and abs(wrap_pi(self._heading() - yaw))
                   < math.radians(10.0))

        now = self.get_clock().now()

        if not settled:
            self.scan_hold_since = None
            return False

        if self.scan_hold_since is None:
            self.scan_hold_since = now
            return False

        if (now - self.scan_hold_since).nanoseconds / 1e9 < self.scan_settle:
            return False

        self.scan_index += 1
        self.scan_hold_since = None
        self.get_logger().info(
            f'스캔 {self.scan_index}/{len(self.scan_plan)} — '
            f'고도 {-z:.1f}m 기수 {math.degrees(yaw):+.0f}도, '
            f'지도 {len(self.map_north)}점')

        if self.scan_index >= len(self.scan_plan):
            self.scan_plan = None
            return True

        return False

    # ------------------------------------------------------------------
    # 회피 (gap following)
    #
    # 장애물의 위치를 추정하지 않는다. 매 tick 영상을 다시 보고 "지금 어느
    # 방향이 뚫려 있나"만 고른다. 목표 waypoint 는 바꾸지 않고 setpoint
    # 방향만 고르므로, 모르는 장애물에도 그대로 동작한다.
    # ------------------------------------------------------------------
    def _depth_usable(self):
        """영상이 살아 있고 최신인가. 죽었으면 전진하지 않는다."""
        if self.obstacle_forward is None or self.depth_time is None:
            return False

        age = (self.get_clock().now() - self.depth_time).nanoseconds / 1e9
        return age < self.depth_timeout

    def _corridor_clear(self, angle_body):
        """angle_body 방향으로 뻗은 '통로'가 비어 있나.

        통로는 **각도가 아니라 폭(미터)** 으로 잡는다. 각도(콘)로 잡으면
        가까워질수록 덮는 폭이 좁아진다 — ±25도 콘은 0.8m 앞에서 좌우
        ±0.34m 밖에 못 본다. 그래서 바로 옆의 기둥이 판정에서 빠진다.

        점을 통로 좌표(forward, lateral)로 돌려서 직사각형으로 판정한다.
        """
        if self.obstacle_forward is None or self.obstacle_forward.size == 0:
            return True

        c = math.cos(angle_body)
        s = math.sin(angle_body)

        forward = self.obstacle_forward * c + self.obstacle_right * s
        lateral = -self.obstacle_forward * s + self.obstacle_right * c

        blocked = ((forward > 0.0)
                   & (forward <= self.safe_distance)
                   & (np.abs(lateral) < self.corridor_half_width))

        return not bool(np.any(blocked))

    def _candidate_offsets(self):
        """목표 방위 기준 우회 각도 후보. 작은 것부터, 피하던 쪽 먼저."""
        offsets = [0.0]
        count = int(self.max_detour / self.steer_step)
        for i in range(1, count + 1):
            offsets.append(i * self.steer_step)
            offsets.append(-i * self.steer_step)

        # 이미 한쪽으로 피하는 중이면 그쪽을 먼저 본다.
        # 이 정렬이 없으면 좌우 후보가 번갈아 뽑혀 기체가 제자리에서 떤다.
        if self.avoid_side:
            offsets.sort(
                key=lambda a: (0 if a * self.avoid_side >= 0 else 1, abs(a)))

        return offsets

    def _choose_offset(self, goal_bearing, heading):
        """목표 방위에서 얼마나 틀지 고른다. 없으면 None.

        **월드 방위 기준으로 고른다.** 기체 기준으로 고르면 기수가 돌 때마다
        후보가 통째로 흔들려서 조향→기수→조향 되먹임이 생긴다(라이다판에서
        기수가 4초 만에 35~172도를 오갔다). 목표 방위는 기수와 무관하므로
        여기에 묶어두면 그 고리가 끊긴다.

        후보가 되려면 두 가지가 필요하다:
          - **본 적 있는 방향** (`_observed`) — 안 본 쪽은 '비었다'가 아니다
          - 통로가 비어 있음 (`_corridor_clear`, 기억 포함)
        """
        for offset in self._candidate_offsets():
            world_dir = wrap_pi(goal_bearing + offset)

            if not self._observed(world_dir):
                continue

            if self._corridor_clear(wrap_pi(world_dir - heading)):
                self.avoid_side = 0 if offset == 0.0 else (
                    1 if offset > 0.0 else -1)
                return offset

        return None

    def _unseen_offset(self, goal_bearing):
        """아직 안 본 방향 중 목표에서 가장 가까운 것. 다 봤으면 None."""
        for offset in self._candidate_offsets():
            world_dir = wrap_pi(goal_bearing + offset)
            if not self._observed(world_dir):
                return offset

        return None

    def _record_breadcrumb(self):
        """뚫려 있을 때만 지나온 자리를 남긴다.

        막힌 뒤의 위치까지 기록하면 되돌아갈 곳이 막힌 자리가 되어버린다.
        """
        now = self.get_clock().now()

        if (self.last_breadcrumb is not None
                and (now - self.last_breadcrumb).nanoseconds / 1e9
                < self.breadcrumb_period):
            return

        self.breadcrumbs.append((self._pos_x(), self._pos_y()))
        self.last_breadcrumb = now

    def _backoff_target(self):
        """되돌아갈 지점. 지나온 자리 중 backoff_step 이상 떨어진 최신 지점.

        라이다판은 '최근접 장애물 반대쪽'으로 물러났다. 360도라 그쪽이
        비었는지 볼 수 있었기 때문이다. 카메라는 뒤를 못 보므로,
        **방금 지나와서 비어 있는 게 확실한 자리**로만 물러난다.
        """
        x = self._pos_x()
        y = self._pos_y()

        for point in reversed(self.breadcrumbs):
            if math.hypot(point[0] - x, point[1] - y) >= self.backoff_step:
                return point

        return None

    def _fly_avoiding(self, target):
        """목표로 가되 막히면 뚫린 쪽으로 우회한다.

        target 은 바꾸지 않는다. 매 tick setpoint 방향만 다시 고른다.

        **기수는 목표와 진행방향의 한가운데에 둔다.**

            진행 방향 = 목표방위 + offset
            기수(yaw) = 목표방위 + offset/2

        둘 다 기수에서 `|offset|/2` 만큼 떨어지므로, 우회 한계를 반시야의
        2배(±75도)로 잡으면 **가는 곳과 가려는 곳이 동시에 화면 안**에
        들어온다. 기수를 목표에만 고정하면 큰 우회를 할 때 진행 방향이
        화면 밖으로 나가고(±38도가 한계), 슬라럼 벽을 못 돈다.
        기수를 진행 방향에만 묶으면 조향→기수→조향 되먹임으로 진동한다
        (라이다판에서 기수가 4초 만에 35~172도를 오갔다). 절반이 답이다.
        """
        x = self._pos_x()
        y = self._pos_y()
        z = target[2]
        heading = self._heading()

        goal_bearing = math.atan2(target[1] - y, target[0] - x)
        goal_distance = math.hypot(target[0] - x, target[1] - y)

        # 영상이 죽었거나 끊겼으면 전진하지 않는다. 실기체에서 특히 중요.
        if not self._depth_usable():
            self._publish_setpoint(x, y, z, yaw=heading)
            self.get_logger().warn('깊이 영상 없음/끊김 — 정지',
                                   throttle_duration_sec=2.0)
            return

        offset = self._choose_offset(goal_bearing, heading)

        if offset is None:
            # 갈 곳이 없다. 먼저 **안 본 쪽이 남았는지** 확인한다.
            # 제자리 회전은 안전하므로, 이동하기 전에 눈부터 돌린다.
            unseen = self._unseen_offset(goal_bearing)

            if unseen is not None:
                self._publish_setpoint(
                    x, y, z, yaw=wrap_pi(goal_bearing + unseen))
                self.get_logger().info(
                    f'막힘 — 아직 안 본 {math.degrees(unseen):+.0f}도 쪽을 '
                    f'보려고 선회', throttle_duration_sec=2.0)
                return
            # 좌우가 다 막혔다. 그 자리에 서 있으면 관성/바람으로 계속 밀려
            # 들어가므로 지나온 자리로 물러난다.
            back = self._backoff_target()

            if back is None:
                # 다 봤는데 다 막혔고 되돌아갈 기록도 없다. 뒤가 안 보이는
                # 상태에서 아무 데나 물러나는 것보다 정지가 낫다.
                self._publish_setpoint(x, y, z, yaw=goal_bearing)
                self.get_logger().warn(
                    '±%.0f도 전부 막힘 — 되돌아갈 기록도 없어 정지'
                    % math.degrees(self.max_detour),
                    throttle_duration_sec=2.0)
                return

            self._publish_setpoint(back[0], back[1], z, yaw=goal_bearing)
            self.get_logger().warn(
                f'±{math.degrees(self.max_detour):.0f}도 전부 막힘 — '
                f'지나온 자리로 후퇴 ({back[0]:.1f}, {back[1]:.1f})',
                throttle_duration_sec=2.0)
            return

        self._record_breadcrumb()

        # 고른 방향으로 lookahead 앞에 "당근"을 놓고 따라간다.
        world_dir = wrap_pi(goal_bearing + offset)
        step = min(self.lookahead, goal_distance)

        self._publish_setpoint(x + step * math.cos(world_dir),
                               y + step * math.sin(world_dir),
                               z,
                               yaw=wrap_pi(goal_bearing + 0.5 * offset))

        if offset != 0.0:
            self.get_logger().info(
                f'회피 — 우회 {math.degrees(offset):+.0f}도 '
                f'(기수 {math.degrees(0.5 * offset):+.0f}도), '
                f'남은거리 {goal_distance:.1f}m',
                throttle_duration_sec=1.0)

    # ------------------------------------------------------------------
    # 메인 루프
    # ------------------------------------------------------------------
    def _loop(self):
        now = self.get_clock().now()
        # Offboard 하트비트는 어떤 상태에서도 끊기면 안 됩니다.
        self._publish_offboard_mode()
        self._publish_grid_map_msg(now)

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

            if self.auto_arm:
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
            else:
                # 실기체 안전 모드: 조종기(RC) 스위치로 사용자가 직접 시동 및 Offboard 전환
                if self.setpoint_counter % 20 == 0:
                    self.get_logger().info(
                        '조종기(RC)로 시동(Arm) 및 Offboard 모드 전환 대기 중... '
                        f'(현재 armed={armed}, offboard={in_offboard})',
                        throttle_duration_sec=3.0)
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
            if self.mission == 'interactive':
                # 1) 이륙 직후 360도 초기 회전 매핑
                if self.auto_spin_map and not self.initial_map_done:
                    if self.spin_yaw_start is None:
                        self.spin_yaw_start = self._heading()
                        self.spin_yaw_progress = 0.0
                        self.get_logger().info('주변 360도 초기 매핑 회전 시작 (약 15초 소요)...')

                    self.spin_yaw_progress += 0.04  # 10Hz 에서 약 0.4 rad/s (초당 약 23도씩 부드럽게 회전)
                    yaw = wrap_pi(self.spin_yaw_start + self.spin_yaw_progress)
                    target = (0.0, 0.0, -float(self.takeoff_alt))
                    self._publish_setpoint(*target, yaw=yaw)

                    if self.spin_yaw_progress >= 2.0 * math.pi:
                        self.initial_map_done = True
                        self.interactive_state = 'IDLE'
                        self.hover_pos = target
                        self.get_logger().info(
                            '★ 주변 360도 매핑 완료! 이제 지상국 RViz2 상단의 "2D Goal Pose" 버튼을 눌러 지도 위 원하는 목적지를 클릭하세요.')
                    return

                # 2) 사용자가 RViz2에서 클릭하여 계획된 경로 자율 비행
                if self.interactive_state == 'NAVIGATING':
                    target = self.waypoints[self.wp_index]
                    self._fly_avoiding(target)
                    if self._reached(target):
                        self.get_logger().info(
                            f'경유점 {self.wp_index + 1}/{len(self.waypoints)} 통과: {target}')
                        self.wp_index += 1
                        self.avoid_side = 0
                        if self.wp_index >= len(self.waypoints):
                            self.interactive_state = 'IDLE'
                            self.hover_pos = (target[0], target[1], -float(self.takeoff_alt))
                            self.get_logger().info(
                                '★ 최종 목적지 도착 완료! 현재 위치에서 안전 호버링 중입니다. '
                                '(다음 목적지를 RViz2에서 클릭하세요)')
                    return

                # 3) 대기 상태: 현재 위치에서 제자리 호버링 및 실시간 매핑 유지
                target = self.hover_pos
                self._publish_setpoint(target[0], target[1], target[2], yaw=self._heading())
                return

            if self.mission == 'hover':
                now = self.get_clock().now()
                if self.hover_start_time is None:
                    self.hover_start_time = now
                    self.get_logger().info(
                        f'호버링 시작 — {self.hover_duration:.1f}초 유지 후 자동 착륙합니다.')

                elapsed = (now - self.hover_start_time).nanoseconds / 1e9
                target = (0.0, 0.0, -float(self.takeoff_alt))
                self._publish_setpoint(*target, yaw=self._heading())

                if elapsed >= self.hover_duration:
                    self.get_logger().info(
                        f'호버링 완료 ({elapsed:.1f}초 경과) — 착륙 명령 전송')
                    self.state = 'LAND'
                    self.land()
                return
            target = self.waypoints[self.wp_index]
            mode = self.waypoint_modes[self.wp_index]

            if mode == 'scan':
                # 아직 못 왔으면 회피로 접근. 도착 판정은 **수평만** 봅니다 —
                # 스캔이 고도를 바꾸므로 z 를 보면 영원히 도착하지 않습니다.
                if not self._reached(target, z_tolerance=float('inf')):
                    self._fly_avoiding(target)
                    return
                if not self._do_scan(target):
                    return
                done = True
            elif mode == 'avoid':
                self._fly_avoiding(target)
                done = self._reached(target)
            elif mode == 'orbit':
                self._publish_setpoint(*target, yaw=self._yaw_toward_center())
                done = self._reached(target)
            else:
                # 'direct' — 카메라를 보지 않고 그대로 간다.
                # 아는 자리로만 쓸 것. 모르는 공간에 쓰면 그냥 박는다.
                self._publish_setpoint(
                    *target,
                    yaw=math.atan2(target[1] - self._pos_y(),
                                   target[0] - self._pos_x()))
                done = self._reached(target)

            if done:
                self.get_logger().info(
                    f'waypoint {self.wp_index + 1}/{len(self.waypoints)} '
                    f'[{mode}] 완료 {target}')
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

    def _reached(self, target, z_tolerance=None):
        """수평/수직 도달 판정을 분리한다.

        3D 거리 하나로 판정하면 고도 오차가 수평 여유를 통째로 잡아먹는다.
        실제로 이륙 오버슛(고도 +0.43m)이 accept_radius 0.4m 를 넘겨서
        수평으로 8cm 앞까지 가고도 11초간 공중에 멈춘 적이 있다.

        `z_tolerance` 를 inf 로 주면 **수평만** 본다. 스캔이 고도를 바꾸는
        동안 도착 판정을 하려면 이게 필요하다.
        """
        dx = self._pos_x() - target[0]
        dy = self._pos_y() - target[1]
        dz = self._pos_z() - target[2]

        limit = self.accept_radius_z if z_tolerance is None else z_tolerance

        horizontal = math.sqrt(dx * dx + dy * dy)
        return horizontal < self.accept_radius and abs(dz) < limit


def main(args=None):
    rclpy.init(args=args)
    node = OffboardDepth()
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
