from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField


PLY_DTYPES = {
    "char": "i1",
    "int8": "i1",
    "uchar": "u1",
    "uint8": "u1",
    "short": "<i2",
    "int16": "<i2",
    "ushort": "<u2",
    "uint16": "<u2",
    "int": "<i4",
    "int32": "<i4",
    "uint": "<u4",
    "uint32": "<u4",
    "float": "<f4",
    "float32": "<f4",
    "double": "<f8",
    "float64": "<f8",
}


def load_binary_ply(path: Path):
    with path.open("rb") as stream:
        if stream.readline().strip() != b"ply":
            raise ValueError(f"Not a PLY file: {path}")

        vertex_count = None
        vertex_properties = []
        reading_vertices = False
        while True:
            raw_line = stream.readline()
            if not raw_line:
                raise ValueError("PLY header ended before end_header")
            parts = raw_line.decode("ascii").strip().split()
            if not parts:
                continue
            if parts[0] == "format" and parts[1] != "binary_little_endian":
                raise ValueError("Only binary_little_endian PLY maps are supported")
            if parts[0] == "element":
                reading_vertices = parts[1] == "vertex"
                if reading_vertices:
                    vertex_count = int(parts[2])
            elif parts[0] == "property" and reading_vertices:
                if parts[1] == "list":
                    raise ValueError("List properties are not supported for PLY vertices")
                try:
                    dtype = PLY_DTYPES[parts[1]]
                except KeyError as exc:
                    raise ValueError(f"Unsupported PLY property type: {parts[1]}") from exc
                vertex_properties.append((parts[2], dtype))
            elif parts[0] == "end_header":
                break

        if vertex_count is None or not vertex_properties:
            raise ValueError("PLY file has no vertex element")
        vertices = np.fromfile(
            stream,
            dtype=np.dtype(vertex_properties),
            count=vertex_count,
        )

    names_by_lower = {name.lower(): name for name in vertices.dtype.names}
    missing = {"x", "y", "z"} - names_by_lower.keys()
    if missing:
        raise ValueError(f"PLY vertices are missing fields: {sorted(missing)}")

    xyz = np.column_stack(
        [vertices[names_by_lower[axis]] for axis in ("x", "y", "z")]
    ).astype("<f4", copy=False)
    reflectivity_name = names_by_lower.get("reflectivity")
    if reflectivity_name:
        reflectivity = vertices[reflectivity_name].astype("<f4", copy=False)
    else:
        reflectivity = np.zeros(vertex_count, dtype="<f4")

    valid = np.isfinite(xyz).all(axis=1) & np.isfinite(reflectivity)
    return xyz[valid], reflectivity[valid]


class PlyMapPublisher(Node):
    def __init__(self):
        super().__init__("ply_map_publisher")
        self.declare_parameter("ply_path", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("point_stride", 4)
        self.declare_parameter("min_display_z", -1.0e6)
        self.declare_parameter("max_display_z", 1.0e6)

        path = Path(self.get_parameter("ply_path").value).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f"PLY map does not exist: {path}")
        stride = max(1, int(self.get_parameter("point_stride").value))
        min_display_z = float(self.get_parameter("min_display_z").value)
        max_display_z = float(self.get_parameter("max_display_z").value)
        if min_display_z > max_display_z:
            raise ValueError("min_display_z must not exceed max_display_z")

        xyz, reflectivity = load_binary_ply(path)
        display_mask = (xyz[:, 2] >= min_display_z) & (xyz[:, 2] <= max_display_z)
        hidden_points = int(xyz.shape[0] - np.count_nonzero(display_mask))
        xyz = xyz[display_mask]
        reflectivity = reflectivity[display_mask]
        xyz = xyz[::stride]
        reflectivity = reflectivity[::stride]

        packed = np.empty((xyz.shape[0], 4), dtype="<f4")
        packed[:, :3] = xyz
        packed[:, 3] = reflectivity

        self.cloud = PointCloud2()
        self.cloud.header.frame_id = self.get_parameter("frame_id").value
        self.cloud.height = 1
        self.cloud.width = packed.shape[0]
        self.cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="reflectivity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        self.cloud.is_bigendian = False
        self.cloud.point_step = 16
        self.cloud.row_step = self.cloud.point_step * self.cloud.width
        self.cloud.data = packed.tobytes()
        self.cloud.is_dense = True

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.publisher = self.create_publisher(PointCloud2, "/b2_map/points_static", qos)
        self.publish_attempts = 0
        self.timer = self.create_timer(0.5, self._publish_once_ready)
        self.get_logger().info(
            f"Loaded {self.cloud.width} display points from {path} "
            f"(stride {stride}, z=[{min_display_z:.2f}, {max_display_z:.2f}], "
            f"hidden before stride={hidden_points})"
        )

    def _publish_once_ready(self):
        self.publish_attempts += 1
        if self.publisher.get_subscription_count() == 0 and self.publish_attempts < 10:
            return
        self.cloud.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.cloud)
        self.get_logger().info("Published static 3D map on /b2_map/points_static")
        self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = PlyMapPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
