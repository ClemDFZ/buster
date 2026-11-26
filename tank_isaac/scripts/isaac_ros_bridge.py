#!/usr/bin/env python3
"""ROS-side contract adapter for Isaac Sim.

Isaac publishes /tank/odom_gt, /tank/joint_states and optionally /tank/imu.
This node is the Mega stand-in: noisy wheel odometry, wheel speeds and IMU.
Ground truth stays on /odom_gt. Only odom_mux publishes /odom.
"""
from __future__ import annotations

import math
import random
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

from tank_isaac.contract import (
    integrate_planar,
    mecanum_wheel_speeds,
    pose_error,
    quat_xyzw_from_yaw,
    slipped_body_velocity,
)


def _yaw_from_quat(q: Quaternion) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _stamp_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class IsaacRosBridge(Node):
    def __init__(self) -> None:
        super().__init__("tank_isaac_ros_bridge")
        self.declare_parameter("cmd_timeout_s", 0.25)
        self.declare_parameter("max_vx", 0.6)
        self.declare_parameter("max_vy", 0.6)
        self.declare_parameter("max_wz", 1.5)
        self.declare_parameter("wheel_slip", 0.02)
        self.declare_parameter("wheel_noise_std", 0.005)
        self.declare_parameter("gyro_bias", 0.0)
        self.declare_parameter("gyro_noise_std", 0.002)
        self.declare_parameter("accel_noise_std", 0.05)
        self.declare_parameter("seed", 1)

        self.timeout = float(self.get_parameter("cmd_timeout_s").value)
        self.limits = (
            float(self.get_parameter("max_vx").value),
            float(self.get_parameter("max_vy").value),
            float(self.get_parameter("max_wz").value),
        )
        self._slip = float(self.get_parameter("wheel_slip").value)
        self._wheel_noise = float(self.get_parameter("wheel_noise_std").value)
        self._gyro_bias = float(self.get_parameter("gyro_bias").value)
        self._gyro_noise = float(self.get_parameter("gyro_noise_std").value)
        self._accel_noise = float(self.get_parameter("accel_noise_std").value)
        self._rng = random.Random(int(self.get_parameter("seed").value))

        self.pub = self.create_publisher(Twist, "/tank/cmd_vel_limited", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Odometry, "/tank/odom_gt", self.on_odom, 10)
        self.create_subscription(JointState, "/tank/joint_states", self.on_joints, 10)
        self.create_subscription(Imu, "/tank/imu", self.on_tank_imu, 10)

        self.odom_pub = self.create_publisher(Odometry, "/odom_gt", 10)
        self.wheel_pub = self.create_publisher(Odometry, "/odom_wheel", 10)
        self.twist_pub = self.create_publisher(Odometry, "/wheel/odom", 10)
        self.omega_pub = self.create_publisher(Float32MultiArray, "/mega/wheel_omega", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu/data_raw", 10)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.pantilt_pub = self.create_publisher(JointState, "/pantilt/joint_states", 10)
        self.path_pub = self.create_publisher(Path, "/path/gt", 10)
        self.err_pub = self.create_publisher(Float32MultiArray, "/slam_gt_error", 10)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._last_cmd = time.monotonic()
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._last_gt_t = None
        self._last_gt = None
        self._tank_imu = None
        self._tank_imu_mono = 0.0
        self._path_pts = []
        self._last_path_mono = 0.0
        self.create_timer(0.05, self.watchdog)
        self.create_timer(0.2, self.publish_slam_error)

    def on_cmd(self, msg: Twist) -> None:
        out = Twist()
        out.linear.x = max(-self.limits[0], min(self.limits[0], msg.linear.x))
        out.linear.y = max(-self.limits[1], min(self.limits[1], msg.linear.y))
        out.angular.z = max(-self.limits[2], min(self.limits[2], msg.angular.z))
        self.pub.publish(out)
        self._last_cmd = time.monotonic()

    def watchdog(self) -> None:
        # Wall clock, not /clock: the sim runs slower than real time, so a sim-time
        # timeout fired between every command and interleaved zeros into the drive.
        if time.monotonic() - self._last_cmd > self.timeout:
            self.pub.publish(Twist())

    def on_tank_imu(self, msg: Imu) -> None:
        self._tank_imu = msg
        self._tank_imu_mono = time.monotonic()

    def on_odom(self, msg: Odometry) -> None:
        self._last_gt = msg
        self.odom_pub.publish(msg)
        self._append_path(msg)
        self._integrate_wheels(msg)
        self._publish_imu(msg)

    def _integrate_wheels(self, msg: Odometry) -> None:
        stamp_t = _stamp_sec(msg.header.stamp)
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        wz = float(msg.twist.twist.angular.z)
        vx_m, vy_m, wz_m = slipped_body_velocity(
            vx, vy, wz, self._slip, self._wheel_noise, self._rng
        )
        if self._last_gt_t is not None:
            dt = stamp_t - self._last_gt_t
            if 0.0 < dt < 0.5:
                self._x, self._y, self._yaw = integrate_planar(
                    self._x, self._y, self._yaw, vx_m, vy_m, wz_m, dt
                )
        self._last_gt_t = stamp_t

        qx, qy, qz, qw = quat_xyzw_from_yaw(self._yaw)
        wheel = Odometry()
        wheel.header.stamp = msg.header.stamp
        wheel.header.frame_id = "odom"
        wheel.child_frame_id = "base_footprint"
        wheel.pose.pose.position.x = self._x
        wheel.pose.pose.position.y = self._y
        wheel.pose.pose.orientation.x = qx
        wheel.pose.pose.orientation.y = qy
        wheel.pose.pose.orientation.z = qz
        wheel.pose.pose.orientation.w = qw
        wheel.twist.twist.linear.x = vx_m
        wheel.twist.twist.linear.y = vy_m
        wheel.twist.twist.angular.z = wz_m
        self.wheel_pub.publish(wheel)

        twist_only = Odometry()
        twist_only.header = wheel.header
        twist_only.child_frame_id = wheel.child_frame_id
        twist_only.twist = wheel.twist
        self.twist_pub.publish(twist_only)

        speeds = mecanum_wheel_speeds(vx_m, vy_m, wz_m)
        omega = Float32MultiArray()
        omega.data = [float(value) for value in speeds]
        self.omega_pub.publish(omega)
        self._measured = (vx_m, vy_m, wz_m)

    def _publish_imu(self, msg: Odometry) -> None:
        imu = Imu()
        imu.header.stamp = msg.header.stamp
        imu.header.frame_id = "mpu_link"
        fresh = self._tank_imu is not None and (time.monotonic() - self._tank_imu_mono) < 0.2
        if fresh:
            src = self._tank_imu
            imu.orientation = src.orientation
            imu.angular_velocity.x = src.angular_velocity.x + self._rng.gauss(0.0, self._gyro_noise)
            imu.angular_velocity.y = src.angular_velocity.y + self._rng.gauss(0.0, self._gyro_noise)
            imu.angular_velocity.z = (
                src.angular_velocity.z + self._gyro_bias + self._rng.gauss(0.0, self._gyro_noise)
            )
            imu.linear_acceleration.x = src.linear_acceleration.x + self._rng.gauss(0.0, self._accel_noise)
            imu.linear_acceleration.y = src.linear_acceleration.y + self._rng.gauss(0.0, self._accel_noise)
            imu.linear_acceleration.z = src.linear_acceleration.z + self._rng.gauss(0.0, self._accel_noise)
        else:
            qx, qy, qz, qw = quat_xyzw_from_yaw(self._yaw)
            imu.orientation.x = qx
            imu.orientation.y = qy
            imu.orientation.z = qz
            imu.orientation.w = qw
            _vx, _vy, wz_m = getattr(self, "_measured", (0.0, 0.0, 0.0))
            imu.angular_velocity.z = wz_m + self._gyro_bias + self._rng.gauss(0.0, self._gyro_noise)
            imu.linear_acceleration.x = self._rng.gauss(0.0, self._accel_noise)
            imu.linear_acceleration.y = self._rng.gauss(0.0, self._accel_noise)
            imu.linear_acceleration.z = 9.80665 + self._rng.gauss(0.0, self._accel_noise)
        imu.orientation_covariance[0] = 0.02
        imu.orientation_covariance[4] = 0.02
        imu.orientation_covariance[8] = 0.05
        self.imu_pub.publish(imu)

    def _append_path(self, msg: Odometry) -> None:
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        if self._path_pts:
            lx, ly, _q = self._path_pts[-1]
            if (x - lx) ** 2 + (y - ly) ** 2 < 0.02 ** 2:
                return
        self._path_pts.append((x, y, msg.pose.pose.orientation))
        if len(self._path_pts) > 2000:
            self._path_pts = self._path_pts[-2000:]
        now = time.monotonic()
        if now - self._last_path_mono < 0.2:
            return
        self._last_path_mono = now
        path = Path()
        path.header.stamp = msg.header.stamp
        path.header.frame_id = "odom"
        for px, py, quat in self._path_pts:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = px
            pose.pose.position.y = py
            pose.pose.orientation = quat
            path.poses.append(pose)
        self.path_pub.publish(path)

    def publish_slam_error(self) -> None:
        if self._last_gt is None:
            return
        try:
            transform = self._tf_buffer.lookup_transform(
                "map", "base_footprint", rclpy.time.Time()
            )
        except TransformException:
            return
        slam_yaw = _yaw_from_quat(transform.transform.rotation)
        gt_yaw = _yaw_from_quat(self._last_gt.pose.pose.orientation)
        dx, dy, dyaw, dist = pose_error(
            (
                float(self._last_gt.pose.pose.position.x),
                float(self._last_gt.pose.pose.position.y),
                gt_yaw,
            ),
            (
                float(transform.transform.translation.x),
                float(transform.transform.translation.y),
                slam_yaw,
            ),
        )
        out = Float32MultiArray()
        out.data = [float(dx), float(dy), float(dyaw), float(dist)]
        self.err_pub.publish(out)

    def on_joints(self, msg: JointState) -> None:
        self.joint_pub.publish(msg)
        names = []
        positions = []
        velocities = []
        for index, name in enumerate(msg.name):
            if name not in ("pan_joint", "tilt_joint"):
                continue
            names.append(name)
            positions.append(float(msg.position[index]) if index < len(msg.position) else 0.0)
            velocities.append(float(msg.velocity[index]) if index < len(msg.velocity) else 0.0)
        if not names:
            return
        out = JointState()
        out.header = msg.header
        out.name = names
        out.position = positions
        out.velocity = velocities
        self.pantilt_pub.publish(out)


def main() -> None:
    rclpy.init()
    node = IsaacRosBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
