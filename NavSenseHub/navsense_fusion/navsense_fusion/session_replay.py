from __future__ import annotations

import csv
import math
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState
from tf2_ros import StaticTransformBroadcaster


@dataclass(frozen=True)
class ReplayEvent:
    timestamp_ns: int
    kind: str
    payload: tuple


def image_index(folder: Path, extensions: set[str]) -> dict[int, Path]:
    found = {}
    for path in folder.iterdir():
        if path.is_file() and path.suffix.lower() in extensions and path.stem.isdigit():
            found[int(path.stem)] = path
    return found


def load_imu_csv(path: Path) -> list[ReplayEvent]:
    events = []
    with path.open(newline="", encoding="utf-8") as stream:
        rows = csv.reader(line for line in stream if not line.startswith("#"))
        for row in rows:
            if not row:
                continue
            if len(row) != 7:
                raise ValueError(f"{path}: expected 7 comma-separated IMU columns")
            timestamp_ns = int(row[0])
            values = tuple(float(value) for value in row[1:])
            events.append(ReplayEvent(timestamp_ns, "imu", values))
    if not events:
        raise ValueError(f"no merged IMU records in {path}")
    return events


def load_encoders(path: Path) -> list[ReplayEvent]:
    events = []
    with path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            try:
                timestamp_ns = int(row["t_ns"])
                left, right = int(row["left"]), int(row["right"])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"{path}: invalid encoder row {row}") from exc
            events.append(ReplayEvent(timestamp_ns, "encoders", (left, right)))
    if not events:
        raise ValueError(f"no encoder records in {path}")
    return events


def load_camera_calibration(session: Path, width: int, height: int):
    path = session / "calibration" / "camera_info.yaml"
    if not path.is_file():
        raise ValueError(f"missing calibrated camera info: {path}")
    calibration = yaml.safe_load(path.read_text(encoding="utf-8"))
    if int(calibration["image_width"]) != width or int(calibration["image_height"]) != height:
        raise ValueError(
            f"camera calibration is {calibration['image_width']}x{calibration['image_height']}, "
            f"but session images are {width}x{height}"
        )
    matrix = np.asarray(calibration["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
    distortion = np.asarray(
        calibration.get("distortion_coefficients", {}).get("data", []), dtype=np.float64
    )
    if distortion.size == 0:
        distortion = np.zeros(5, dtype=np.float64)
    if distortion.size not in (4, 5, 8, 12, 14):
        raise ValueError(f"unsupported camera distortion vector with {distortion.size} values")
    return matrix, distortion, calibration.get("distortion_model", "plumb_bob")


def rpy_to_quaternion(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class SessionReplay(Node):
    def __init__(self):
        super().__init__("navsense_session_replay")
        self.declare_parameter("session_dir", "")
        self.declare_parameter("depth_scale", 0.001)
        self.declare_parameter("wait_for_subscribers", True)
        self.declare_parameter("wait_timeout", 120.0)
        session = Path(self.get_parameter("session_dir").value)
        if not session.is_dir():
            raise ValueError(f"session_dir is not a directory: {session}")

        rgb = image_index(session / "mav0" / "cam0" / "data", {".jpg", ".jpeg", ".png"})
        depth = image_index(session / "depth", {".png"})
        common = sorted(rgb.keys() & depth.keys())
        if not common:
            raise ValueError("session has no timestamp-matched RGB/depth frames")
        if len(common) != len(rgb) or len(common) != len(depth):
            raise ValueError(
                f"RGB/depth timestamps do not pair exactly: {len(rgb)} RGB, "
                f"{len(depth)} depth, {len(common)} pairs"
            )
        self.frames = [(stamp, rgb[stamp], depth[stamp]) for stamp in common]
        first_image = cv2.imread(str(self.frames[0][1]), cv2.IMREAD_COLOR)
        if first_image is None:
            raise ValueError(f"cannot decode image {self.frames[0][1]}")
        self.height, self.width = first_image.shape[:2]
        self.K, self.distortion, self.distortion_model = load_camera_calibration(
            session, self.width, self.height
        )
        self.map_x = self.map_y = None
        if np.any(self.distortion):
            self.map_x, self.map_y = cv2.initUndistortRectifyMap(
                self.K,
                self.distortion,
                None,
                self.K,
                (self.width, self.height),
                cv2.CV_32FC1,
            )
            self.distortion = np.zeros(5, dtype=np.float64)

        imu_path = session / "mav0" / "imu0" / "data.csv"
        encoder_path = session / "encoder.csv"
        if not imu_path.is_file():
            raise ValueError(f"missing prepared merged IMU CSV: {imu_path}")
        if not encoder_path.is_file():
            raise ValueError(f"missing encoder CSV: {encoder_path}")

        events = [
            ReplayEvent(stamp, "frame", (rgb_path, depth_path))
            for stamp, rgb_path, depth_path in self.frames
        ]
        events.extend(load_imu_csv(imu_path))
        events.extend(load_encoders(encoder_path))
        self.events = sorted(events, key=lambda event: (event.timestamp_ns, event.kind))
        self.source_start_ns = self.events[0].timestamp_ns
        self.event_index = 0
        self.depth_scale = float(self.get_parameter("depth_scale").value)
        if self.depth_scale <= 0.0:
            raise ValueError("depth_scale must be positive")
        self.wait_subscribers = bool(self.get_parameter("wait_for_subscribers").value)
        self.wait_timeout = float(self.get_parameter("wait_timeout").value)

        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        imu_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=500,
        )
        encoder_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
        )
        clock_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.clock_pub = self.create_publisher(Clock, "/clock", clock_qos)
        self.rgb_pub = self.create_publisher(Image, "/camera/image_raw", camera_qos)
        self.depth_pub = self.create_publisher(Image, "/camera/depth/image_raw", camera_qos)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", camera_qos)
        self.imu_pub = self.create_publisher(Imu, "/imu/data_raw", imu_qos)
        self.encoder_pub = self.create_publisher(JointState, "/wheel_ticks", encoder_qos)

        self.ros_start_ns = self.get_clock().now().nanoseconds
        self.last_clock_publish = 0.0
        self.tf = StaticTransformBroadcaster(self)
        self.publish_static_transforms()
        self.start_wait = time.monotonic()
        self.playback_started = None
        self.last_note = 0.0
        self.exit_code = 0
        self.create_timer(0.001, self.tick)
        self.get_logger().info(
            f"loaded {len(self.frames)} RGB-D frames, "
            f"{sum(event.kind == 'imu' for event in self.events)} IMU samples, "
            f"{sum(event.kind == 'encoders' for event in self.events)} encoder samples"
        )

    def publish_static_transforms(self):
        camera = TransformStamped()
        camera.header.frame_id = "base_link"
        camera.child_frame_id = "camera_optical_frame"
        camera.transform.translation.z = 0.1
        camera_q = rpy_to_quaternion(-math.pi / 2.0, 0.0, -math.pi / 2.0)
        (
            camera.transform.rotation.x,
            camera.transform.rotation.y,
            camera.transform.rotation.z,
            camera.transform.rotation.w,
        ) = camera_q
        self.tf.sendTransform(camera)

    def waiting_for_subscribers(self):
        return all(
            publisher.get_subscription_count() > 0
            for publisher in (
                self.clock_pub,
                self.rgb_pub,
                self.depth_pub,
                self.info_pub,
                self.imu_pub,
                self.encoder_pub,
            )
        )

    def timestamp(self, source_ns: int) -> int:
        return self.ros_start_ns + source_ns - self.source_start_ns

    def publish_clock(self, timestamp_ns: int):
        clock = Clock()
        self.set_time(clock.clock, timestamp_ns)
        self.clock_pub.publish(clock)

    @staticmethod
    def set_time(stamp, timestamp_ns: int):
        stamp.sec = timestamp_ns // 1_000_000_000
        stamp.nanosec = timestamp_ns % 1_000_000_000

    @staticmethod
    def set_stamp(header, timestamp_ns: int):
        SessionReplay.set_time(header.stamp, timestamp_ns)

    def publish_frame(self, event: ReplayEvent):
        rgb_path, depth_path = event.payload
        rgb = cv2.imread(str(rgb_path), cv2.IMREAD_COLOR)
        raw_depth = cv2.imread(str(depth_path), cv2.IMREAD_UNCHANGED)
        if rgb is None or raw_depth is None:
            raise ValueError(f"could not read RGB/depth pair at timestamp {event.timestamp_ns}")
        if rgb.shape[:2] != (self.height, self.width):
            raise ValueError(f"unexpected RGB dimensions in {rgb_path}")
        if raw_depth.ndim != 2 or raw_depth.shape != (self.height, self.width):
            raise ValueError(f"depth dimensions/encoding do not match RGB in {depth_path}")
        if raw_depth.dtype != np.uint16:
            raise ValueError(f"expected 16-bit millimetre depth in {depth_path}, got {raw_depth.dtype}")

        if self.map_x is not None:
            rgb = cv2.remap(rgb, self.map_x, self.map_y, cv2.INTER_LINEAR)
            raw_depth = cv2.remap(
                raw_depth,
                self.map_x,
                self.map_y,
                cv2.INTER_NEAREST,
                borderValue=0,
            )
        depth = raw_depth.astype(np.float32) * self.depth_scale
        depth[raw_depth == 0] = np.nan
        stamp = self.timestamp(event.timestamp_ns)

        image = Image()
        self.set_stamp(image.header, stamp)
        image.header.frame_id = "camera_optical_frame"
        image.height, image.width = self.height, self.width
        image.encoding = "bgr8"
        image.is_bigendian = 0
        image.step = self.width * 3
        image.data = np.ascontiguousarray(rgb).tobytes()

        depth_msg = Image()
        depth_msg.header = image.header
        depth_msg.height, depth_msg.width = self.height, self.width
        depth_msg.encoding = "32FC1"
        depth_msg.is_bigendian = 0
        depth_msg.step = self.width * 4
        depth_msg.data = np.ascontiguousarray(depth).tobytes()

        info = CameraInfo()
        info.header = image.header
        info.height, info.width = self.height, self.width
        info.distortion_model = self.distortion_model
        info.d = [float(value) for value in self.distortion]
        info.k = [float(value) for value in self.K.reshape(-1)]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [
            float(self.K[0, 0]), 0.0, float(self.K[0, 2]), 0.0,
            0.0, float(self.K[1, 1]), float(self.K[1, 2]), 0.0,
            0.0, 0.0, 1.0, 0.0,
        ]
        self.rgb_pub.publish(image)
        self.depth_pub.publish(depth_msg)
        self.info_pub.publish(info)

    def publish_imu(self, event: ReplayEvent):
        wx, wy, wz, ax, ay, az = event.payload
        msg = Imu()
        self.set_stamp(msg.header, self.timestamp(event.timestamp_ns))
        msg.header.frame_id = "imu"
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = wx, wy, wz
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = ax, ay, az
        for index in (0, 4, 8):
            msg.angular_velocity_covariance[index] = 0.01
            msg.linear_acceleration_covariance[index] = 0.25
        self.imu_pub.publish(msg)

    def publish_encoders(self, event: ReplayEvent):
        left, right = event.payload
        msg = JointState()
        self.set_stamp(msg.header, self.timestamp(event.timestamp_ns))
        msg.header.frame_id = "base_link"
        msg.name = ["left_wheel", "right_wheel"]
        msg.position = [float(left), float(right)]
        self.encoder_pub.publish(msg)

    def publish_event(self, event: ReplayEvent):
        self.publish_clock(self.timestamp(event.timestamp_ns))
        if event.kind == "frame":
            self.publish_frame(event)
        elif event.kind == "imu":
            self.publish_imu(event)
        else:
            self.publish_encoders(event)

    def tick(self):
        if self.playback_started is None:
            if self.wait_subscribers and not self.waiting_for_subscribers():
                now = time.monotonic()
                if now - self.last_clock_publish >= 0.1:
                    self.publish_clock(self.ros_start_ns)
                    self.last_clock_publish = now
                if time.monotonic() - self.start_wait > self.wait_timeout:
                    self.get_logger().error(
                        "timed out waiting for RGB-D, EKF, and wheel-odometry subscribers"
                    )
                    self.exit_code = 2
                    rclpy.shutdown()
                    return
                if time.monotonic() - self.last_note > 5.0:
                    self.last_note = time.monotonic()
                    self.get_logger().info(
                        "waiting for RTAB-Map and localization subscribers"
                    )
                return
            self.publish_clock(self.ros_start_ns)
            self.playback_started = time.monotonic()
            self.get_logger().info(
                "starting synchronized RGB-D + IMU + encoder replay on the session clock"
            )

        elapsed = time.monotonic() - self.playback_started
        while self.event_index < len(self.events):
            event = self.events[self.event_index]
            due = (event.timestamp_ns - self.source_start_ns) * 1e-9
            if due > elapsed:
                break
            self.publish_event(event)
            self.event_index += 1

        if self.event_index == len(self.events):
            self.get_logger().info("session replay finished; allowing RTAB-Map to drain")
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = SessionReplay()
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        print(f"[session_replay] ERROR: {exc}")
        rclpy.shutdown()
        return 2
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        exit_code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
