#!/usr/bin/env python3
"""
PX4 상태를 RViz2 에서 볼 수 있게 변환해주는 브리지 노드.

  /fmu/out/vehicle_local_position  ->  TF (map -> base_link) + nav_msgs/Path
  /fmu/out/vehicle_attitude        ->  TF 회전

PX4 는 NED(북-동-지) / FRD(전-우-하) 를 쓰고 RViz 는 ENU(동-북-천) / FLU 를
쓰기 때문에 좌표 변환이 필요합니다. 이걸 빼먹으면 RViz 에서 드론이
90도 돌아가 있거나 땅속으로 파고드는 것처럼 보입니다.

실행:
    ros2 run drone_control px4_to_rviz
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from px4_msgs.msg import VehicleLocalPosition, VehicleAttitude, VehicleStatus

# mavros 와 동일한 정적 회전.  (x, y, z, w) 순서.
Q_NED_TO_ENU = (0.7071067811865476, 0.7071067811865476, 0.0, 0.0)
Q_FRD_TO_FLU = (1.0, 0.0, 0.0, 0.0)


def quat_mul(a, b):
    """쿼터니언 곱. 입력/출력 모두 (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


class Px4ToRviz(Node):

    def __init__(self):
        super().__init__('px4_to_rviz')

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.declare_parameter('path_max_len', 2000)
        self.declare_parameter('stationary_until_armed', True)
        self.path_max_len = self.get_parameter('path_max_len').value
        self.stationary_until_armed = bool(
            self.get_parameter('stationary_until_armed').value)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.pub_path = self.create_publisher(Path, '/drone/path', 10)
        self.pub_pose = self.create_publisher(PoseStamped, '/drone/pose', 10)
        self.pub_imu = self.create_publisher(Imu, '/imu/data', 10)

        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self._on_position, px4_qos)
        self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude',
            self._on_attitude, px4_qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status',
            self._on_status, px4_qos)
        self.create_subscription(
            Odometry, '/odom',
            self._on_vio_odom, 10)

        self.path = Path()
        self.path.header.frame_id = 'map'
        self.orientation = (0.0, 0.0, 0.0, 1.0)   # (x, y, z, w)
        self.last_enu = [0.0, 0.0, 0.0]           # [east, north, up]
        self.px4_active = False
        self.vio_active = False
        self.armed = False
        self.att_yaw_ned = 0.0
        self.last_raw_odom = None

        # Pixhawk 미연결 초기 상태에서도 map -> base_link TF 와 /drone/pose 가 항상 표시되도록 주기 발행
        self.create_timer(0.2, self._on_timer)

        self.get_logger().info('px4_to_rviz 시작 — RViz2 에서 Fixed Frame 을 "map" 으로 두세요')

    def _on_timer(self):
        self._publish_pose_and_tf(append_path=False)

    def _publish_pose_and_tf(self, append_path=False):
        east, north, up = self.last_enu
        stamp = self.get_clock().now().to_msg()
        qx, qy, qz, qw = self.orientation

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = east
        tf.transform.translation.y = north
        tf.transform.translation.z = up
        tf.transform.rotation.x = qx
        tf.transform.rotation.y = qy
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.position.x = east
        pose.pose.position.y = north
        pose.pose.position.z = up
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self.pub_pose.publish(pose)

        if append_path:
            self.path.header.stamp = stamp
            self.path.poses.append(pose)
            if len(self.path.poses) > self.path_max_len:
                self.path.poses.pop(0)
            self.pub_path.publish(self.path)

    @staticmethod
    def _wrap_pi(angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def _on_attitude(self, msg):
        # PX4 의 q 는 (w, x, y, z) 순서입니다.
        w, x, y, z = float(msg.q[0]), float(msg.q[1]), float(msg.q[2]), float(msg.q[3])
        if not (w == w and x == x and y == y and z == z):
            return
        self.px4_active = True
        self.att_yaw_ned = math.atan2(2.0 * (w * z + x * y),
                                      1.0 - 2.0 * (y * y + z * z))
        if self.stationary_until_armed and not self.armed:
            # 시동 전 지상 테스트 시 손 가속도로 인한 roll/pitch 관성 흔들림을 제거하고 수평 Yaw 회전만 표현
            half_yaw = 0.5 * self.att_yaw_ned
            q_ned_frd = (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))
            self.last_enu = [0.0, 0.0, 0.0]
        else:
            q_ned_frd = (x, y, z, w)
        self.orientation = quat_mul(quat_mul(Q_NED_TO_ENU, q_ned_frd), Q_FRD_TO_FLU)

        # rgbd_odometry 가 회전과 이동을 구분할 수 있도록 Pixhawk IMU 자세를 /imu/data 로 공급
        imu_msg = Imu()
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'base_link'
        imu_msg.orientation.x = self.orientation[0]
        imu_msg.orientation.y = self.orientation[1]
        imu_msg.orientation.z = self.orientation[2]
        imu_msg.orientation.w = self.orientation[3]
        imu_msg.orientation_covariance[0] = 0.01
        imu_msg.orientation_covariance[4] = 0.01
        imu_msg.orientation_covariance[8] = 0.01
        self.pub_imu.publish(imu_msg)

        # 실내(GPS/VIO 미사용) 상태에서도 드론 회전이 RViz2에 즉시 반영되도록 발행
        self._publish_pose_and_tf(append_path=False)

    def _on_status(self, msg: VehicleStatus):
        self.armed = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        if self.stationary_until_armed and not self.armed:
            self.last_enu = [0.0, 0.0, 0.0]

    def _on_vio_odom(self, msg: Odometry):
        """카메라 VIO(/odom, 초기 FLU)로부터 손으로 들고 이동하는 보행 변위 및 자세를 수신.

        제자리 회전 시 시차(Parallax)로 인한 가짜 이동과 트래킹 리셋 순간이동을 필터링하고,
        모터 시동(Arm) 전에도 드론을 들고 걸어 다니며 실내 매핑을 할 수 있게 지원합니다.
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
        curr_heading = self.att_yaw_ned if self.px4_active else vio_yaw_ned
        self.vio_active = True

        moved = False
        if self.stationary_until_armed and not self.armed:
            self.last_enu = [0.0, 0.0, 0.0]
        else:
            if self.last_raw_odom is None:
                self.last_raw_odom = (px, py, pz, odom_yaw, curr_heading)
            else:
                prev_px, prev_py, prev_pz, prev_odom_yaw, prev_heading = self.last_raw_odom
                dx_o = px - prev_px
                dy_o = py - prev_py
                dz_o = pz - prev_pz
                step_xy = math.hypot(dx_o, dy_o)
                dyaw = abs(self._wrap_pi(curr_heading - prev_heading))
                self.last_raw_odom = (px, py, pz, odom_yaw, curr_heading)

                # 1) 리셋 점프(>0.30m/frame) 및 정지 노이즈(<8mm/frame) 제거
                # 2) 제자리 빠른 회전(프레임당 >1.5도 회전 중 <4.5cm 시차 흔들림) 억제
                if 0.008 <= step_xy <= 0.30 and not (dyaw > math.radians(1.5) and step_xy < 0.045):
                    c_o, s_o = math.cos(prev_odom_yaw), math.sin(prev_odom_yaw)
                    df = dx_o * c_o + dy_o * s_o
                    dr = dx_o * s_o - dy_o * c_o
                    c_h, s_h = math.cos(curr_heading), math.sin(curr_heading)
                    d_north = df * c_h - dr * s_h
                    d_east = df * s_h + dr * c_h
                    self.last_enu[0] += d_east
                    self.last_enu[1] += d_north
                    if self.armed and math.isfinite(dz_o) and abs(dz_o) <= 0.25:
                        self.last_enu[2] += dz_o
                    moved = True

        if not self.px4_active:
            q_flu = (qx, qy, qz, qw)
            q_frd = quat_mul(quat_mul(Q_FRD_TO_FLU, q_flu), Q_FRD_TO_FLU)
            self.orientation = quat_mul(quat_mul(Q_NED_TO_ENU, q_frd), Q_FRD_TO_FLU)

        self._publish_pose_and_tf(append_path=moved)

    def _on_position(self, msg):
        if self.stationary_until_armed and not self.armed:
            self.last_enu = [0.0, 0.0, 0.0]
            self._publish_pose_and_tf(append_path=False)
            return

        # VIO(/odom) 보행/실내 위치 추적이 활성화되어 있으면 VIO 변위 필터를 우선 사용하고,
        # 야외 GPS(VIO 미사용)일 때만 PX4 local_position(xy_valid)을 사용합니다.
        if not self.vio_active and msg.xy_valid and (msg.x == msg.x) and (msg.y == msg.y):
            self.last_enu[0] = float(msg.y)   # east
            self.last_enu[1] = float(msg.x)   # north
        if self.armed and msg.z_valid and (msg.z == msg.z):
            self.last_enu[2] = -float(msg.z)  # up

        self._publish_pose_and_tf(append_path=bool(not self.vio_active and msg.xy_valid))


def main(args=None):
    rclpy.init(args=args)
    node = Px4ToRviz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
