import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from unitree_go.msg import SportModeState


class SportModeStateToOdom(Node):
    def __init__(self):
        super().__init__("sportmodestate_to_odom")

        self.declare_parameter("sportmodestate_topic", "/sportmodestate")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("use_msg_stamp", False)
        self.declare_parameter("project_to_2d", True)
        self.declare_parameter("position_z", 0.0)
        self.declare_parameter("pose_covariance_xy", 0.05)
        self.declare_parameter("pose_covariance_yaw", 0.05)
        self.declare_parameter("twist_covariance_xy", 0.10)
        self.declare_parameter("twist_covariance_yaw", 0.10)

        self.sportmodestate_topic = self.get_parameter("sportmodestate_topic").value
        self.odom_topic = self.get_parameter("odom_topic").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.use_msg_stamp = bool(self.get_parameter("use_msg_stamp").value)
        self.project_to_2d = bool(self.get_parameter("project_to_2d").value)
        self.position_z = float(self.get_parameter("position_z").value)

        self.pose_covariance_xy = float(self.get_parameter("pose_covariance_xy").value)
        self.pose_covariance_yaw = float(self.get_parameter("pose_covariance_yaw").value)
        self.twist_covariance_xy = float(self.get_parameter("twist_covariance_xy").value)
        self.twist_covariance_yaw = float(self.get_parameter("twist_covariance_yaw").value)

        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.state_sub = self.create_subscription(
            SportModeState,
            self.sportmodestate_topic,
            self._on_state,
            10,
        )

        self.get_logger().info(
            f"Publishing {self.odom_frame}->{self.base_frame} odometry from "
            f"{self.sportmodestate_topic} to {self.odom_topic}"
        )

    def _on_state(self, msg):
        stamp = self._stamp_from_msg(msg)
        x = self._finite_or_zero(msg.position[0])
        y = self._finite_or_zero(msg.position[1])
        z = self.position_z if self.project_to_2d else self._finite_or_zero(msg.position[2])
        qx, qy, qz, qw = self._orientation_from_msg(msg)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self._finite_or_zero(msg.velocity[0])
        odom.twist.twist.linear.y = self._finite_or_zero(msg.velocity[1])
        odom.twist.twist.linear.z = 0.0 if self.project_to_2d else self._finite_or_zero(msg.velocity[2])
        odom.twist.twist.angular.z = self._finite_or_zero(msg.yaw_speed)
        self._fill_covariance(odom)
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.odom_frame
            transform.child_frame_id = self.base_frame
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.translation.z = z
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(transform)

    def _stamp_from_msg(self, msg):
        if self.use_msg_stamp and (msg.stamp.sec != 0 or msg.stamp.nanosec != 0):
            stamp = self.get_clock().now().to_msg()
            stamp.sec = int(msg.stamp.sec)
            stamp.nanosec = int(msg.stamp.nanosec)
            return stamp
        return self.get_clock().now().to_msg()

    def _orientation_from_msg(self, msg):
        if self.project_to_2d:
            return self._yaw_to_quaternion(self._finite_or_zero(msg.imu_state.rpy[2]))

        quat = msg.imu_state.quaternion
        # Unitree SportModeState stores IMU quaternion as [w, x, y, z].
        qw = self._finite_or_zero(quat[0])
        qx = self._finite_or_zero(quat[1])
        qy = self._finite_or_zero(quat[2])
        qz = self._finite_or_zero(quat[3])
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm <= 1.0e-6:
            return 0.0, 0.0, 0.0, 1.0
        return qx / norm, qy / norm, qz / norm, qw / norm

    def _fill_covariance(self, odom):
        pose_xy = self.pose_covariance_xy * self.pose_covariance_xy
        pose_yaw = self.pose_covariance_yaw * self.pose_covariance_yaw
        twist_xy = self.twist_covariance_xy * self.twist_covariance_xy
        twist_yaw = self.twist_covariance_yaw * self.twist_covariance_yaw

        odom.pose.covariance[0] = pose_xy
        odom.pose.covariance[7] = pose_xy
        odom.pose.covariance[14] = 1.0e-4 if self.project_to_2d else pose_xy
        odom.pose.covariance[21] = 1.0e-4
        odom.pose.covariance[28] = 1.0e-4
        odom.pose.covariance[35] = pose_yaw

        odom.twist.covariance[0] = twist_xy
        odom.twist.covariance[7] = twist_xy
        odom.twist.covariance[14] = 1.0e-4 if self.project_to_2d else twist_xy
        odom.twist.covariance[21] = 1.0e-4
        odom.twist.covariance[28] = 1.0e-4
        odom.twist.covariance[35] = twist_yaw

    @staticmethod
    def _yaw_to_quaternion(yaw):
        half_yaw = 0.5 * yaw
        return 0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)

    @staticmethod
    def _finite_or_zero(value):
        value = float(value)
        if not math.isfinite(value):
            return 0.0
        return value


def main(args=None):
    rclpy.init(args=args)
    node = SportModeStateToOdom()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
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
