import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


class OusterSelfFilter(Node):
    def __init__(self):
        super().__init__("ouster_self_filter")

        self.declare_parameter("input_topic", "/ouster/points")
        self.declare_parameter("output_topic", "/ouster/points_filtered")
        self.declare_parameter("obstacle_output_topic", "/ouster/points_obstacles")
        self.declare_parameter("base_to_sensor_x", 0.34218)
        self.declare_parameter("base_to_sensor_y", 0.0)
        self.declare_parameter("base_to_sensor_z", 0.17851)
        self.declare_parameter("base_to_sensor_roll", 0.0)
        self.declare_parameter("base_to_sensor_pitch", 0.0)
        self.declare_parameter("base_to_sensor_yaw", 0.0)
        self.declare_parameter("sensor_to_lidar_x", 0.0)
        self.declare_parameter("sensor_to_lidar_y", 0.0)
        self.declare_parameter("sensor_to_lidar_z", 0.038195)
        self.declare_parameter("sensor_to_lidar_yaw", math.pi)
        self.declare_parameter("self_min_x", -0.60)
        self.declare_parameter("self_max_x", 0.20)
        self.declare_parameter("self_min_y", -0.42)
        self.declare_parameter("self_max_y", 0.42)
        self.declare_parameter("self_min_z", -0.10)
        self.declare_parameter("self_max_z", 0.35)
        self.declare_parameter("map_height_filter_enabled", False)
        self.declare_parameter("height_filter_frame", "map")
        self.declare_parameter("map_floor_plane_x_slope", 0.0)
        self.declare_parameter("map_floor_plane_y_slope", 0.0)
        self.declare_parameter("map_floor_plane_z_intercept", 0.0)
        self.declare_parameter("min_height_above_map_floor", 0.08)
        self.declare_parameter("max_height_above_map_floor", 0.90)
        self.declare_parameter("tf_lookup_timeout_sec", 0.1)
        self.declare_parameter("log_period_sec", 5.0)

        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value
        self.obstacle_output_topic = self.get_parameter("obstacle_output_topic").value
        self.self_min_x = float(self.get_parameter("self_min_x").value)
        self.self_max_x = float(self.get_parameter("self_max_x").value)
        self.self_min_y = float(self.get_parameter("self_min_y").value)
        self.self_max_y = float(self.get_parameter("self_max_y").value)
        self.self_min_z = float(self.get_parameter("self_min_z").value)
        self.self_max_z = float(self.get_parameter("self_max_z").value)
        self.map_height_filter_enabled = bool(
            self.get_parameter("map_height_filter_enabled").value
        )
        self.height_filter_frame = str(self.get_parameter("height_filter_frame").value)
        self.map_floor_plane_x_slope = float(
            self.get_parameter("map_floor_plane_x_slope").value
        )
        self.map_floor_plane_y_slope = float(
            self.get_parameter("map_floor_plane_y_slope").value
        )
        self.map_floor_plane_z_intercept = float(
            self.get_parameter("map_floor_plane_z_intercept").value
        )
        self.min_height_above_map_floor = float(
            self.get_parameter("min_height_above_map_floor").value
        )
        self.max_height_above_map_floor = float(
            self.get_parameter("max_height_above_map_floor").value
        )
        self.tf_lookup_timeout = float(self.get_parameter("tf_lookup_timeout_sec").value)
        if self.min_height_above_map_floor > self.max_height_above_map_floor:
            raise ValueError(
                "min_height_above_map_floor must not exceed "
                "max_height_above_map_floor"
            )
        self.log_period_sec = float(self.get_parameter("log_period_sec").value)
        self.last_log_time = None

        self.rotation = self._build_rotation()
        self.translation = (
            float(self.get_parameter("base_to_sensor_x").value)
            + float(self.get_parameter("sensor_to_lidar_x").value),
            float(self.get_parameter("base_to_sensor_y").value)
            + float(self.get_parameter("sensor_to_lidar_y").value),
            float(self.get_parameter("base_to_sensor_z").value)
            + float(self.get_parameter("sensor_to_lidar_z").value),
        )

        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
        )
        self.pub = self.create_publisher(PointCloud2, self.output_topic, qos)
        self.obstacle_pub = self.create_publisher(
            PointCloud2, self.obstacle_output_topic, qos
        )
        self.sub = self.create_subscription(PointCloud2, self.input_topic, self._on_cloud, qos)
        self.tf_buffer = Buffer() if self.map_height_filter_enabled else None
        self.tf_listener = (
            TransformListener(self.tf_buffer, self)
            if self.map_height_filter_enabled
            else None
        )

        self.get_logger().info(
            f"Filtering {self.input_topic} into {self.output_topic}; "
            f"self box x=[{self.self_min_x}, {self.self_max_x}], "
            f"y=[{self.self_min_y}, {self.self_max_y}], "
            f"z=[{self.self_min_z}, {self.self_max_z}]"
        )
        if self.map_height_filter_enabled:
            self.get_logger().info(
                f"Publishing collision-relevant returns on {self.obstacle_output_topic}: "
                f"{self.min_height_above_map_floor:.2f} to "
                f"{self.max_height_above_map_floor:.2f} m above "
                f"z={self.map_floor_plane_x_slope:+.6f}*x "
                f"{self.map_floor_plane_y_slope:+.6f}*y "
                f"{self.map_floor_plane_z_intercept:+.6f} in "
                f"{self.height_filter_frame}"
            )

    def _on_cloud(self, msg):
        xyz_indices = {field.name: index for index, field in enumerate(msg.fields)}
        if not {"x", "y", "z"}.issubset(xyz_indices):
            self.get_logger().warn("Input point cloud has no x/y/z fields; forwarding unchanged")
            self.pub.publish(msg)
            self.obstacle_pub.publish(msg)
            return

        x_index = xyz_indices["x"]
        y_index = xyz_indices["y"]
        z_index = xyz_indices["z"]
        kept = []
        obstacles = []
        removed_self = 0
        removed_height = 0
        removed_invalid = 0
        total = 0
        height_transform = self._height_transform(msg.header.frame_id)
        obstacle_output_ready = (
            not self.map_height_filter_enabled or height_transform is not None
        )

        for point in point_cloud2.read_points(msg, skip_nans=True):
            total += 1
            x = float(point[x_index])
            y = float(point[y_index])
            z = float(point[z_index])
            if x * x + y * y + z * z < 1.0e-6:
                removed_invalid += 1
                continue
            bx, by, bz = self._point_to_base(
                x,
                y,
                z,
            )
            if self._inside_self_box(bx, by, bz):
                removed_self += 1
                continue
            point_tuple = tuple(point)
            kept.append(point_tuple)
            if not self.map_height_filter_enabled:
                obstacles.append(point_tuple)
            elif height_transform is None:
                removed_height += 1
            elif self._inside_map_height_band(x, y, z, height_transform):
                obstacles.append(point_tuple)
            else:
                removed_height += 1

        filtered = point_cloud2.create_cloud(msg.header, msg.fields, kept)
        filtered.is_dense = True
        self.pub.publish(filtered)
        if obstacle_output_ready:
            obstacle_cloud = point_cloud2.create_cloud(msg.header, msg.fields, obstacles)
            obstacle_cloud.is_dense = True
            self.obstacle_pub.publish(obstacle_cloud)
        self._maybe_log(
            total,
            removed_self,
            removed_height,
            removed_invalid,
            len(obstacles),
        )

    def _height_transform(self, source_frame):
        if not self.map_height_filter_enabled:
            return None
        try:
            transform = self.tf_buffer.lookup_transform(
                self.height_filter_frame,
                source_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=self.tf_lookup_timeout),
            ).transform
        except TransformException as exc:
            self.get_logger().warn(
                f"Cannot transform {source_frame} to {self.height_filter_frame}; "
                f"withholding obstacle output until localization is available: {exc}",
                throttle_duration_sec=2.0,
            )
            return None
        return self._quaternion_to_matrix(transform.rotation), (
            float(transform.translation.x),
            float(transform.translation.y),
            float(transform.translation.z),
        )

    def _inside_map_height_band(self, x, y, z, height_transform):
        rotation, translation = height_transform
        map_x = (
            rotation[0][0] * x
            + rotation[0][1] * y
            + rotation[0][2] * z
            + translation[0]
        )
        map_y = (
            rotation[1][0] * x
            + rotation[1][1] * y
            + rotation[1][2] * z
            + translation[1]
        )
        map_z = (
            rotation[2][0] * x
            + rotation[2][1] * y
            + rotation[2][2] * z
            + translation[2]
        )
        floor_z = (
            self.map_floor_plane_x_slope * map_x
            + self.map_floor_plane_y_slope * map_y
            + self.map_floor_plane_z_intercept
        )
        height = map_z - floor_z
        return (
            self.min_height_above_map_floor
            <= height
            <= self.max_height_above_map_floor
        )

    def _point_to_base(self, x, y, z):
        r = self.rotation
        return (
            r[0][0] * x + r[0][1] * y + r[0][2] * z + self.translation[0],
            r[1][0] * x + r[1][1] * y + r[1][2] * z + self.translation[1],
            r[2][0] * x + r[2][1] * y + r[2][2] * z + self.translation[2],
        )

    def _inside_self_box(self, x, y, z):
        return (
            self.self_min_x <= x <= self.self_max_x
            and self.self_min_y <= y <= self.self_max_y
            and self.self_min_z <= z <= self.self_max_z
        )

    def _maybe_log(
        self,
        total,
        removed_self,
        removed_height,
        removed_invalid,
        obstacle_count,
    ):
        now = self.get_clock().now()
        if self.last_log_time is not None:
            if (now - self.last_log_time).nanoseconds * 1.0e-9 < self.log_period_sec:
                return
        self.last_log_time = now
        self.get_logger().info(
            f"Filtered invalid={removed_invalid}, self={removed_self}, "
            f"kept={total - removed_invalid - removed_self}, "
            f"obstacle_height_rejected={removed_height}, obstacles={obstacle_count} "
            f"from total={total} Ouster points"
        )

    def _build_rotation(self):
        roll = float(self.get_parameter("base_to_sensor_roll").value)
        pitch = float(self.get_parameter("base_to_sensor_pitch").value)
        yaw = (
            float(self.get_parameter("base_to_sensor_yaw").value)
            + float(self.get_parameter("sensor_to_lidar_yaw").value)
        )
        return self._rpy_to_matrix(roll, pitch, yaw)

    @staticmethod
    def _quaternion_to_matrix(quaternion):
        x = float(quaternion.x)
        y = float(quaternion.y)
        z = float(quaternion.z)
        w = float(quaternion.w)
        norm = x * x + y * y + z * z + w * w
        if norm < 1.0e-12:
            return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        scale = 2.0 / norm
        return (
            (
                1.0 - scale * (y * y + z * z),
                scale * (x * y - z * w),
                scale * (x * z + y * w),
            ),
            (
                scale * (x * y + z * w),
                1.0 - scale * (x * x + z * z),
                scale * (y * z - x * w),
            ),
            (
                scale * (x * z - y * w),
                scale * (y * z + x * w),
                1.0 - scale * (x * x + y * y),
            ),
        )

    @staticmethod
    def _rpy_to_matrix(roll, pitch, yaw):
        cr = math.cos(roll)
        sr = math.sin(roll)
        cp = math.cos(pitch)
        sp = math.sin(pitch)
        cy = math.cos(yaw)
        sy = math.sin(yaw)
        return (
            (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr),
        )


def main(args=None):
    rclpy.init(args=args)
    node = OusterSelfFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
