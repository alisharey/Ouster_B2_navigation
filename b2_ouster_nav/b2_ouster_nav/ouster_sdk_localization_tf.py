#!/usr/bin/env python3
import math
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


def quaternion_to_matrix(x, y, z, w):
    norm = x * x + y * y + z * z + w * w
    if norm < 1.0e-12:
        return np.eye(3)
    scale = 2.0 / norm
    xx = x * x * scale
    yy = y * y * scale
    zz = z * z * scale
    xy = x * y * scale
    xz = x * z * scale
    yz = y * z * scale
    wx = w * x * scale
    wy = w * y * scale
    wz = w * z * scale
    return np.array(
        [
            [1.0 - (yy + zz), xy - wz, xz + wy],
            [xy + wz, 1.0 - (xx + zz), yz - wx],
            [xz - wy, yz + wx, 1.0 - (xx + yy)],
        ],
        dtype=float,
    )


def matrix_to_quaternion(rotation):
    trace = float(np.trace(rotation))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (rotation[2, 1] - rotation[1, 2]) / s
        y = (rotation[0, 2] - rotation[2, 0]) / s
        z = (rotation[1, 0] - rotation[0, 1]) / s
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        s = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        w = (rotation[2, 1] - rotation[1, 2]) / s
        x = 0.25 * s
        y = (rotation[0, 1] + rotation[1, 0]) / s
        z = (rotation[0, 2] + rotation[2, 0]) / s
    elif rotation[1, 1] > rotation[2, 2]:
        s = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        w = (rotation[0, 2] - rotation[2, 0]) / s
        x = (rotation[0, 1] + rotation[1, 0]) / s
        y = 0.25 * s
        z = (rotation[1, 2] + rotation[2, 1]) / s
    else:
        s = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        w = (rotation[1, 0] - rotation[0, 1]) / s
        x = (rotation[0, 2] + rotation[2, 0]) / s
        y = (rotation[1, 2] + rotation[2, 1]) / s
        z = 0.25 * s
    quat = np.array([x, y, z, w], dtype=float)
    quat /= np.linalg.norm(quat)
    return quat


def transform_to_matrix(transform):
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    matrix = np.eye(4, dtype=float)
    matrix[:3, :3] = quaternion_to_matrix(rotation.x, rotation.y, rotation.z, rotation.w)
    matrix[:3, 3] = [translation.x, translation.y, translation.z]
    return matrix


def parse_initial_pose(value):
    text = value.strip()
    if not text:
        return np.eye(4, dtype=float)
    parts = [float(part.strip()) for part in text.split(",") if part.strip()]
    if len(parts) == 16:
        return np.array(parts, dtype=float).reshape((4, 4))
    if len(parts) == 6:
        x, y, z, roll_deg, pitch_deg, yaw_deg = parts
        roll = math.radians(roll_deg)
        pitch = math.radians(pitch_deg)
        yaw = math.radians(yaw_deg)
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        rotation = np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            dtype=float,
        )
        matrix = np.eye(4, dtype=float)
        matrix[:3, :3] = rotation
        matrix[:3, 3] = [x, y, z]
        return matrix
    raise ValueError("initial_pose must be empty, X,Y,Z,R,P,Y, or a 16-value row-major matrix")


class OusterSdkLocalizationTf(Node):
    def __init__(self):
        super().__init__("ouster_sdk_localization_tf")
        self.declare_parameter("source_url", "192.168.123.66")
        self.declare_parameter("map_path", "")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("sensor_frame", "os_sensor")
        self.declare_parameter("lidar_port", 7502)
        self.declare_parameter("imu_port", 7503)
        self.declare_parameter("timeout", 1.0)
        self.declare_parameter("reuse_ports", True)
        self.declare_parameter("do_not_reinitialize", True)
        self.declare_parameter("no_auto_udp_dest", True)
        self.declare_parameter("min_range", 0.0)
        self.declare_parameter("max_range", 150.0)
        self.declare_parameter("voxel_size", 0.0)
        self.declare_parameter("deskew_method", "auto")
        self.declare_parameter("initial_pose", "")
        self.declare_parameter("publish_every_n_scans", 1)
        self.declare_parameter("tf_lookup_timeout_sec", 0.1)
        self.declare_parameter("publish_live_cloud", True)
        self.declare_parameter("live_cloud_topic", "/ouster/points")
        self.declare_parameter("live_cloud_publish_period_sec", 0.1)
        self.declare_parameter("max_live_points", 80000)

        self.map_frame = self.get_parameter("map_frame").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.sensor_frame = self.get_parameter("sensor_frame").value
        self.publish_every_n_scans = max(1, int(self.get_parameter("publish_every_n_scans").value))
        self.tf_lookup_timeout = float(self.get_parameter("tf_lookup_timeout_sec").value)
        self.publish_live_cloud = bool(self.get_parameter("publish_live_cloud").value)
        self.live_cloud_period = float(
            self.get_parameter("live_cloud_publish_period_sec").value
        )
        self.max_live_points = int(self.get_parameter("max_live_points").value)
        self.last_live_cloud_time = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        cloud_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
        )
        self.live_cloud_pub = self.create_publisher(
            PointCloud2,
            str(self.get_parameter("live_cloud_topic").value),
            cloud_qos,
        )

    def run(self):
        try:
            from ouster.sdk import core, open_source
            from ouster.sdk.mapping import LocalizationConfig, LocalizationEngine
        except ImportError as exc:
            self.get_logger().error(
                "ouster-sdk is not installed in this Python environment; "
                "install/stage the Ouster SDK runtime before running SDK localization."
            )
            raise SystemExit(2) from exc

        map_path = str(self.get_parameter("map_path").value)
        if not map_path:
            self.get_logger().error("map_path parameter is required")
            raise SystemExit(2)

        config = LocalizationConfig()
        config.backend = "kiss"
        config.deskew_method = str(self.get_parameter("deskew_method").value)
        config.min_range = float(self.get_parameter("min_range").value)
        config.max_range = float(self.get_parameter("max_range").value)
        config.voxel_size = float(self.get_parameter("voxel_size").value)
        config.initial_pose = parse_initial_pose(str(self.get_parameter("initial_pose").value))

        source_options = {
            "lidar_port": int(self.get_parameter("lidar_port").value),
            "imu_port": int(self.get_parameter("imu_port").value),
            "timeout": float(self.get_parameter("timeout").value),
            "do_not_reinitialize": bool(self.get_parameter("do_not_reinitialize").value),
            "no_auto_udp_dest": bool(self.get_parameter("no_auto_udp_dest").value),
        }
        if bool(self.get_parameter("reuse_ports").value):
            source_options["reuse_ports"] = True

        source_url = str(self.get_parameter("source_url").value)
        self.get_logger().info(f"Opening Ouster SDK source {source_url}")
        data_source = open_source(source_url, sensor_idx=-1, **source_options)
        localization = LocalizationEngine(
            infos=data_source.sensor_info,
            config=config,
            map=map_path,
        )
        sensor_info = data_source.sensor_info[0]
        xyz_lut = core.XYZLut(sensor_info) if self.publish_live_cloud else None
        self.get_logger().info(f"Running SDK localization against {map_path}")

        scan_count = 0
        scan_iterator = iter(data_source)
        try:
            while rclpy.ok():
                try:
                    scans = next(scan_iterator)
                except StopIteration:
                    break
                except Exception as exc:
                    if not rclpy.ok():
                        break
                    self.get_logger().warn(
                        f"Timed out waiting for SDK scan: {exc}",
                        throttle_duration_sec=5.0,
                    )
                    continue

                scans_with_poses = localization.update(scans)
                if not scans_with_poses:
                    continue
                scan_count += 1
                scan = scans_with_poses[0]
                if self.publish_live_cloud:
                    self.publish_live_scan_if_due(scan, xyz_lut)
                if scan_count % self.publish_every_n_scans != 0:
                    continue
                column = scan.get_first_valid_column()
                if column < 0:
                    continue
                map_to_sensor = np.array(scan.pose[column], dtype=float)
                if map_to_sensor.shape != (4, 4):
                    self.get_logger().warn("SDK pose was not a 4x4 matrix; skipping scan")
                    continue
                self.publish_map_to_odom(map_to_sensor)
        finally:
            if hasattr(data_source, "close"):
                data_source.close()

    def publish_live_scan_if_due(self, scan, xyz_lut):
        now = self.get_clock().now()
        if self.last_live_cloud_time is not None:
            elapsed = (now - self.last_live_cloud_time).nanoseconds * 1.0e-9
            if elapsed < self.live_cloud_period:
                return
        self.last_live_cloud_time = now

        points = np.asarray(xyz_lut(scan), dtype=np.float32).reshape((-1, 3))
        finite = np.isfinite(points).all(axis=1)
        ranges = np.linalg.norm(points, axis=1)
        min_range = max(float(self.get_parameter("min_range").value), 1.0e-3)
        valid = finite & (ranges >= min_range)
        max_range = float(self.get_parameter("max_range").value)
        if max_range > 0.0:
            valid &= ranges <= max_range
        points = points[valid]
        if self.max_live_points > 0 and points.shape[0] > self.max_live_points:
            stride = int(math.ceil(points.shape[0] / float(self.max_live_points)))
            points = points[::stride]
        if points.shape[0] == 0:
            return

        header = Header()
        header.stamp = now.to_msg()
        header.frame_id = self.sensor_frame
        self.live_cloud_pub.publish(
            point_cloud2.create_cloud_xyz32(header, points.tolist())
        )

    def publish_map_to_odom(self, map_to_sensor):
        try:
            odom_to_sensor_msg = self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.sensor_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=self.tf_lookup_timeout),
            )
        except TransformException as exc:
            self.get_logger().warn(
                f"Cannot look up {self.odom_frame} -> {self.sensor_frame}: {exc}",
                throttle_duration_sec=2.0,
            )
            return

        odom_to_sensor = transform_to_matrix(odom_to_sensor_msg)
        map_to_odom = map_to_sensor @ np.linalg.inv(odom_to_sensor)

        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.odom_frame
        msg.transform.translation.x = float(map_to_odom[0, 3])
        msg.transform.translation.y = float(map_to_odom[1, 3])
        msg.transform.translation.z = float(map_to_odom[2, 3])
        quat = matrix_to_quaternion(map_to_odom[:3, :3])
        msg.transform.rotation.x = float(quat[0])
        msg.transform.rotation.y = float(quat[1])
        msg.transform.rotation.z = float(quat[2])
        msg.transform.rotation.w = float(quat[3])
        self.tf_broadcaster.sendTransform(msg)


def main():
    rclpy.init()
    node = OusterSdkLocalizationTf()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
