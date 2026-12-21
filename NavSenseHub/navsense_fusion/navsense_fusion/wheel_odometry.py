from __future__ import annotations

import json
import math
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState

from .wheel_math import integrate_wheel_delta


def stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class WheelOdometry(Node):
    def __init__(self):
        super().__init__("navsense_wheel_odometry")
        self.declare_parameter("calibration_file", "")
        self.declare_parameter("ticks_topic", "/wheel_ticks")
        self.declare_parameter("odom_topic", "/wheel/odometry")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("linear_velocity_variance", 0.04)
        self.declare_parameter("yaw_rate_variance", 0.16)

        calibration_path = self.get_parameter("calibration_file").value
        if not calibration_path:
            raise ValueError("calibration_file is required")
        calibration = json.loads(Path(calibration_path).read_text(encoding="utf-8"))
        self.metres_per_pulse = float(calibration["m_per_pulse"])
        self.track_width = float(calibration["track_width_m"])
        if self.metres_per_pulse <= 0.0 or self.track_width <= 0.0:
            raise ValueError("wheel calibration values must be positive")
        self.get_logger().info(
            f"wheel calibration: {self.metres_per_pulse:g} m/pulse, "
            f"{self.track_width:g} m track width ({calibration_path})"
        )

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )
        self.publisher = self.create_publisher(
            Odometry, self.get_parameter("odom_topic").value, qos
        )
        self.subscription = self.create_subscription(
            JointState, self.get_parameter("ticks_topic").value, self.on_ticks, qos
        )
        self.prev_counts = None
        self.prev_time = None
        self.x = self.y = self.yaw = 0.0
        self.linear_variance = float(
            self.get_parameter("linear_velocity_variance").value
        )
        self.yaw_variance = float(self.get_parameter("yaw_rate_variance").value)

    def on_ticks(self, msg: JointState):
        if len(msg.position) < 2:
            self.get_logger().error("wheel_ticks needs left and right cumulative counts")
            return

        if "left_wheel" in msg.name and "right_wheel" in msg.name:
            left_i = msg.name.index("left_wheel")
            right_i = msg.name.index("right_wheel")
            if max(left_i, right_i) >= len(msg.position):
                self.get_logger().error("wheel_ticks names do not match position length")
                return
            counts = (round(msg.position[left_i]), round(msg.position[right_i]))
        else:
            counts = (round(msg.position[0]), round(msg.position[1]))
        current_time = stamp_seconds(msg.header.stamp)

        if self.prev_counts is None:
            self.prev_counts, self.prev_time = counts, current_time
            return

        if counts[0] < self.prev_counts[0] or counts[1] < self.prev_counts[1]:
            self.get_logger().warning("encoder count reset detected; rebasing counts")
            self.prev_counts, self.prev_time = counts, current_time
            return

        dt = current_time - self.prev_time
        if dt <= 0.0:
            self.get_logger().warning("discarding non-increasing wheel timestamp")
            return

        delta_left = counts[0] - self.prev_counts[0]
        delta_right = counts[1] - self.prev_counts[1]
        self.x, self.y, self.yaw, vx, wz = integrate_wheel_delta(
            self.x,
            self.y,
            self.yaw,
            delta_left,
            delta_right,
            dt,
            self.metres_per_pulse,
            self.track_width,
        )
        self.prev_counts, self.prev_time = counts, current_time

        odom = Odometry()
        odom.header = msg.header
        odom.header.frame_id = self.get_parameter("odom_frame").value
        odom.child_frame_id = self.get_parameter("base_frame").value
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw * 0.5)
        odom.pose.pose.orientation.w = math.cos(self.yaw * 0.5)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz

        pose_cov = [0.0] * 36
        pose_cov[0] = 0.25
        pose_cov[7] = 0.25
        pose_cov[14] = 1e6
        pose_cov[21] = 1e6
        pose_cov[28] = 1e6
        pose_cov[35] = 0.5
        twist_cov = [0.0] * 36
        twist_cov[0] = self.linear_variance
        twist_cov[7] = 1e6
        twist_cov[14] = 1e6
        twist_cov[21] = 1e6
        twist_cov[28] = 1e6
        twist_cov[35] = self.yaw_variance
        odom.pose.covariance = pose_cov
        odom.twist.covariance = twist_cov
        self.publisher.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
