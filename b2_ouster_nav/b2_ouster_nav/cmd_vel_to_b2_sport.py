import json
import math
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from unitree_api.msg import Request


API_ID_STOP_MOVE = 1003
API_ID_MOVE = 1008


@dataclass
class VelocityCommand:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0

    @classmethod
    def zero(cls):
        return cls()


class CmdVelToB2Sport(Node):
    def __init__(self):
        super().__init__("cmd_vel_to_b2_sport")

        self._declare_parameters()
        self.input_cmd_topic = self.get_parameter("input_cmd_topic").value
        self.sport_request_topic = self.get_parameter("sport_request_topic").value
        self.enable_topic = self.get_parameter("enable_topic").value
        self.estop_topic = self.get_parameter("estop_topic").value
        self.status_topic = self.get_parameter("status_topic").value

        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.cmd_timeout_sec = float(self.get_parameter("cmd_timeout_sec").value)
        self.stop_republish_sec = float(self.get_parameter("stop_republish_sec").value)

        self.max_vx = float(self.get_parameter("max_vx").value)
        self.min_vx = float(self.get_parameter("min_vx").value)
        self.max_vy = float(self.get_parameter("max_vy").value)
        self.min_vy = float(self.get_parameter("min_vy").value)
        self.max_wz = float(self.get_parameter("max_wz").value)
        self.min_wz = float(self.get_parameter("min_wz").value)

        self.max_ax = float(self.get_parameter("max_ax").value)
        self.max_ay = float(self.get_parameter("max_ay").value)
        self.max_awz = float(self.get_parameter("max_awz").value)

        self.deadband_v = float(self.get_parameter("deadband_v").value)
        self.deadband_w = float(self.get_parameter("deadband_w").value)

        self.enabled = bool(self.get_parameter("start_enabled").value)
        self.estop = False
        self.last_cmd_time = None
        self.last_stop_pub_time = None
        self.last_timer_time = self.get_clock().now()
        self.seq_id = 0
        self.target_cmd = VelocityCommand.zero()
        self.current_cmd = VelocityCommand.zero()
        self.last_status = None

        self.request_pub = self.create_publisher(Request, self.sport_request_topic, 10)
        status_qos = QoSProfile(depth=1)
        status_qos.reliability = ReliabilityPolicy.RELIABLE
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.status_pub = self.create_publisher(String, self.status_topic, status_qos)

        self.cmd_sub = self.create_subscription(Twist, self.input_cmd_topic, self._on_cmd_vel, 10)
        self.enable_sub = self.create_subscription(Bool, self.enable_topic, self._on_enable, 10)
        self.estop_sub = self.create_subscription(Bool, self.estop_topic, self._on_estop, 10)

        timer_period = 1.0 / max(self.publish_rate_hz, 1.0)
        self.timer = self.create_timer(timer_period, self._on_timer)

        self._publish_stop(force=True)
        self._publish_status("DISABLED" if not self.enabled else "STALE_CMD", force=True)

    def _declare_parameters(self):
        self.declare_parameter("input_cmd_topic", "/cmd_vel_safe")
        self.declare_parameter("sport_request_topic", "/api/sport/request")
        self.declare_parameter("enable_topic", "/b2_nav/enable")
        self.declare_parameter("estop_topic", "/b2_nav/e_stop")
        self.declare_parameter("status_topic", "/b2_nav/status")
        self.declare_parameter("start_enabled", False)
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("cmd_timeout_sec", 0.25)
        self.declare_parameter("stop_republish_sec", 0.20)
        self.declare_parameter("max_vx", 0.40)
        self.declare_parameter("min_vx", -0.20)
        self.declare_parameter("max_vy", 0.25)
        self.declare_parameter("min_vy", -0.25)
        self.declare_parameter("max_wz", 0.50)
        self.declare_parameter("min_wz", -0.50)
        self.declare_parameter("max_ax", 0.30)
        self.declare_parameter("max_ay", 0.25)
        self.declare_parameter("max_awz", 0.50)
        self.declare_parameter("deadband_v", 0.02)
        self.declare_parameter("deadband_w", 0.03)

    def _on_cmd_vel(self, msg):
        vx = self._deadband(
            self._clip(self._finite_or_zero(msg.linear.x), self.min_vx, self.max_vx),
            self.deadband_v,
        )
        vy = self._deadband(
            self._clip(self._finite_or_zero(msg.linear.y), self.min_vy, self.max_vy),
            self.deadband_v,
        )
        wz = self._deadband(
            self._clip(self._finite_or_zero(msg.angular.z), self.min_wz, self.max_wz),
            self.deadband_w,
        )

        self.target_cmd = VelocityCommand(vx=vx, vy=vy, wz=wz)
        self.last_cmd_time = self.get_clock().now()

    def _on_enable(self, msg):
        self.enabled = bool(msg.data)
        if not self.enabled:
            self._zero_commands()
            self._publish_stop(force=True)
            self._publish_status("DISABLED", force=True)
        else:
            self.current_cmd = VelocityCommand.zero()

    def _on_estop(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self._zero_commands()
            self._publish_stop(force=True)
            self._publish_status("E_STOP", force=True)

    def _on_timer(self):
        now = self.get_clock().now()
        dt = self._duration_sec(now, self.last_timer_time)
        if dt <= 0.0 or dt > 1.0:
            dt = 1.0 / max(self.publish_rate_hz, 1.0)
        self.last_timer_time = now

        if self.estop:
            self._handle_stop_state("E_STOP")
            return

        if not self.enabled:
            self._handle_stop_state("DISABLED")
            return

        if self._command_is_stale(now):
            self._handle_stop_state("STALE_CMD")
            return

        self.current_cmd = VelocityCommand(
            vx=self._approach(self.current_cmd.vx, self.target_cmd.vx, self.max_ax, dt),
            vy=self._approach(self.current_cmd.vy, self.target_cmd.vy, self.max_ay, dt),
            wz=self._approach(self.current_cmd.wz, self.target_cmd.wz, self.max_awz, dt),
        )
        self._publish_move(self.current_cmd)
        self._publish_status("ACTIVE")

    def _handle_stop_state(self, status):
        self._zero_commands()
        force = status != self.last_status
        self._publish_stop(force=force)
        self._publish_status(status, force=force)

    def _command_is_stale(self, now):
        if self.last_cmd_time is None:
            return True
        return self._duration_sec(now, self.last_cmd_time) > self.cmd_timeout_sec

    def _zero_commands(self):
        self.target_cmd = VelocityCommand.zero()
        self.current_cmd = VelocityCommand.zero()

    def _publish_move(self, cmd):
        self.request_pub.publish(
            self._make_request(
                API_ID_MOVE,
                {
                    "x": float(cmd.vx),
                    "y": float(cmd.vy),
                    "z": float(cmd.wz),
                },
            )
        )

    def _publish_stop(self, force=False):
        now = self.get_clock().now()
        if not force and self.last_stop_pub_time is not None:
            if self._duration_sec(now, self.last_stop_pub_time) < self.stop_republish_sec:
                return
        self.request_pub.publish(self._make_request(API_ID_STOP_MOVE, None))
        self.last_stop_pub_time = now

    def _publish_status(self, status, force=False):
        if not force and status == self.last_status:
            return
        msg = String()
        msg.data = status
        self.status_pub.publish(msg)
        self.last_status = status

    def _make_request(self, api_id, params):
        req = Request()
        req.header.identity.id = self.seq_id
        req.header.identity.api_id = int(api_id)
        if params is not None:
            req.parameter = json.dumps(params, separators=(",", ":"))
        self.seq_id += 1
        return req

    @staticmethod
    def _finite_or_zero(value):
        value = float(value)
        if not math.isfinite(value):
            return 0.0
        return value

    @staticmethod
    def _clip(value, min_value, max_value):
        return min(max(value, min_value), max_value)

    @staticmethod
    def _deadband(value, band):
        if abs(value) < band:
            return 0.0
        return value

    @staticmethod
    def _approach(current, target, max_accel, dt):
        max_step = abs(max_accel) * dt
        delta = target - current
        if abs(delta) <= max_step:
            return target
        return current + math.copysign(max_step, delta)

    @staticmethod
    def _duration_sec(newer: Time, older: Time):
        return (newer - older).nanoseconds * 1.0e-9

    def publish_shutdown_stop(self):
        self._zero_commands()
        self._publish_stop(force=True)
        self._publish_status("SHUTDOWN", force=True)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToB2Sport()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_shutdown_stop()
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
