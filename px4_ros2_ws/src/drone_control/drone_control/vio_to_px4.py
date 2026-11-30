#!/usr/bin/env python3
"""
ROS 2 VIO(Visual-Inertial Odometry) -> PX4 VehicleOdometry 브리지 노드.

실내(GPS 미수신) 비행 시 D435i(RGB-D + 내장 IMU)로부터 rtabmap_odom(rgbd_odometry)이
계산한 `/odom` (nav_msgs/Odometry, 초기 자세 기준 FLU/Up)을 PX4 EKF2가 요구하는
FRD/Down 좌표계(`px4_msgs/VehicleOdometry`)로 변환해 `/fmu/in/vehicle_visual_odometry`로 발행합니다.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry

from drone_control.px4_to_rviz import Q_FRD_TO_FLU, quat_mul


class VioToPx4(Node):
    """`/odom` 을 PX4 `/fmu/in/vehicle_visual_odometry` 로 변환 발행하는 노드."""

    def __init__(self):
        super().__init__('vio_to_px4')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('px4_odom_topic', '/fmu/in/vehicle_visual_odometry')
        self.declare_parameter('min_pos_variance', 0.01)
        self.declare_parameter('min_ori_variance', 0.01)
        self.declare_parameter('min_vel_variance', 0.05)

        odom_topic = self.get_parameter('odom_topic').value
        px4_odom_topic = self.get_parameter('px4_odom_topic').value
        self.min_pos_var = float(self.get_parameter('min_pos_variance').value)
        self.min_ori_var = float(self.get_parameter('min_ori_variance').value)
        self.min_vel_var = float(self.get_parameter('min_vel_variance').value)

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.pub_odom = self.create_publisher(VehicleOdometry, px4_odom_topic, px4_qos)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)

        self.reset_counter = 0
        self.last_pos = None
        self.msg_count = 0

        self.get_logger().info(
            f'vio_to_px4 시작 — {odom_topic} -> {px4_odom_topic}')

    @staticmethod
    def _extract_diag_var(cov, idxs, min_val):
        vals = []
        for idx in idxs:
            v = float(cov[idx])
            if not math.isfinite(v) or v <= 0.0:
                vals.append(min_val)
            else:
                vals.append(max(min_val, v))
        return vals

    def convert_odom(self, msg: Odometry) -> VehicleOdometry:
        """ROS Odometry (FLU world-fixed / body FLU) -> PX4 VehicleOdometry (FRD)."""
        out = VehicleOdometry()
        now_us = int(self.get_clock().now().nanoseconds / 1000)
        sample_us = int(msg.header.stamp.sec) * 1_000_000 + int(msg.header.stamp.nanosec) // 1000
        out.timestamp = now_us
        out.timestamp_sample = sample_us if sample_us > 0 else now_us

        # rgbd_odometry (wait_imu_to_init=True) odom 좌표계는 초기 기수 기준 FLU(앞/좌/위)
        # -> PX4 POSE_FRAME_FRD(앞/우/아래) 변환
        px = float(msg.pose.pose.position.x)
        py = float(msg.pose.pose.position.y)
        pz = float(msg.pose.pose.position.z)

        pos_valid = math.isfinite(px) and math.isfinite(py) and math.isfinite(pz)
        out.pose_frame = VehicleOdometry.POSE_FRAME_FRD

        if pos_valid:
            out.position = [px, -py, -pz]
            if self.last_pos is not None:
                jump = math.sqrt(
                    (px - self.last_pos[0]) ** 2
                    + (py - self.last_pos[1]) ** 2
                    + (pz - self.last_pos[2]) ** 2
                )
                if jump > 1.0:
                    self.reset_counter = (self.reset_counter + 1) % 256
            self.last_pos = (px, py, pz)
            out.quality = 100
        else:
            out.position = [float('nan'), float('nan'), float('nan')]
            out.quality = 0

        # 자세 쿼터니언: ROS (x, y, z, w) -> PX4 FRD [w, x, y, z]
        qx = float(msg.pose.pose.orientation.x)
        qy = float(msg.pose.pose.orientation.y)
        qz = float(msg.pose.pose.orientation.z)
        qw = float(msg.pose.pose.orientation.w)
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)

        if math.isfinite(norm) and norm > 1e-6:
            q_flu = (qx / norm, qy / norm, qz / norm, qw / norm)
            q_frd = quat_mul(quat_mul(Q_FRD_TO_FLU, q_flu), Q_FRD_TO_FLU)
            if q_frd[3] < 0.0:
                q_frd = (-q_frd[0], -q_frd[1], -q_frd[2], -q_frd[3])
            # quat_mul 결과는 (x, y, z, w) -> PX4 는 [w, x, y, z]
            out.q = [float(q_frd[3]), float(q_frd[0]), float(q_frd[1]), float(q_frd[2])]
        else:
            out.q = [float('nan'), float('nan'), float('nan'), float('nan')]

        # 속도: child_frame_id(base_link FLU) -> PX4 BODY_FRD
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        vz = float(msg.twist.twist.linear.z)
        out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD

        if math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vz):
            out.velocity = [vx, -vy, -vz]
        else:
            out.velocity = [float('nan'), float('nan'), float('nan')]

        wx = float(msg.twist.twist.angular.x)
        wy = float(msg.twist.twist.angular.y)
        wz = float(msg.twist.twist.angular.z)
        if math.isfinite(wx) and math.isfinite(wy) and math.isfinite(wz):
            out.angular_velocity = [wx, -wy, -wz]
        else:
            out.angular_velocity = [float('nan'), float('nan'), float('nan')]

        out.position_variance = self._extract_diag_var(
            msg.pose.covariance, (0, 7, 14), self.min_pos_var)
        out.orientation_variance = self._extract_diag_var(
            msg.pose.covariance, (21, 28, 35), self.min_ori_var)
        out.velocity_variance = self._extract_diag_var(
            msg.twist.covariance, (0, 7, 14), self.min_vel_var)
        out.reset_counter = self.reset_counter
        return out

    def _on_odom(self, msg: Odometry):
        px4_msg = self.convert_odom(msg)
        self.pub_odom.publish(px4_msg)
        self.msg_count += 1
        if self.msg_count == 1:
            self.get_logger().info('첫 VIO 오도메트리 수신 및 PX4 전송 시작')


def main(args=None):
    rclpy.init(args=args)
    node = VioToPx4()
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
