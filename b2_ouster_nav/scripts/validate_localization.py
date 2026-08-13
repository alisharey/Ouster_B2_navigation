#!/usr/bin/env python3
"""Require live lidar and a stable in-bounds map-to-base transform."""

import argparse
import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener


class LocalizationValidator(Node):
    def __init__(self, timeout, stable_seconds):
        super().__init__("b2_localization_validator")
        self.timeout = timeout
        self.stable_seconds = stable_seconds
        self.started = time.monotonic()
        self.stable_since = None
        self.map_info = None
        self.live_cloud_seen = False
        self.success = False
        self.done = False
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        cloud_qos = QoSProfile(depth=1)
        cloud_qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(PointCloud2, "/ouster/points", self.on_cloud, cloud_qos)
        self.create_timer(0.5, self.check)

    def on_map(self, message):
        self.map_info = message.info

    def on_cloud(self, _message):
        self.live_cloud_seen = True

    def check(self):
        now = time.monotonic()
        if now - self.started > self.timeout:
            self.get_logger().error("Localization did not become stable before timeout")
            self.done = True
            return
        if self.map_info is None or not self.live_cloud_seen:
            return

        try:
            transform = self.buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time(), timeout=Duration(seconds=0.1)
            )
        except TransformException:
            self.stable_since = None
            return

        x = float(transform.transform.translation.x)
        y = float(transform.transform.translation.y)
        origin = self.map_info.origin.position
        max_x = origin.x + self.map_info.width * self.map_info.resolution
        max_y = origin.y + self.map_info.height * self.map_info.resolution
        margin = 0.5
        in_bounds = (
            math.isfinite(x)
            and math.isfinite(y)
            and origin.x - margin <= x <= max_x + margin
            and origin.y - margin <= y <= max_y + margin
        )
        if not in_bounds:
            self.stable_since = None
            self.get_logger().warn(
                f"Waiting for in-bounds localization: pose=({x:.2f}, {y:.2f}), "
                f"map=({origin.x:.2f}, {origin.y:.2f})..({max_x:.2f}, {max_y:.2f})"
            )
            return

        if self.stable_since is None:
            self.stable_since = now
        if now - self.stable_since >= self.stable_seconds:
            self.success = True
            self.get_logger().info(
                f"Localization stable and in bounds at ({x:.2f}, {y:.2f})"
            )
            self.done = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=90.0)
    parser.add_argument("--stable-seconds", type=float, default=5.0)
    args = parser.parse_args()

    rclpy.init()
    node = LocalizationValidator(args.timeout, args.stable_seconds)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        success = node.success
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == "__main__":
    main()
