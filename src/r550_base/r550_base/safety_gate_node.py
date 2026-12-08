"""Standalone ROS-topic Safety Gate node for simulation and modular reuse."""

from __future__ import annotations

import sys
import threading

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from r550_msgs.msg import SafetyHeartbeat, SafetyStatus
from r550_msgs.srv import ResetEstop
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from ._ros_common import (
    apply_safety_param_updates,
    build_safety_gate,
    declare_safety_gate_params,
    make_safety_status_msg,
    node_monotonic_time,
)
from .safety_gate import SOURCE_AUTONOMOUS, SOURCE_TELEOP


class SafetyGateNode(Node):
    """Thin ROS 2 wrapper around SafetyGate reading /odom and /battery topics."""

    def __init__(self, node_name: str = 'r550_base', *, parameter_overrides=None) -> None:
        super().__init__(node_name, parameter_overrides=parameter_overrides)
        self._lock = threading.Lock()
        params = declare_safety_gate_params(self, default_enable_commands=True)
        command_rate = float(params['command_rate'])
        if command_rate <= 0.0:
            raise ValueError('command_rate must be > 0')

        self.gate = build_safety_gate(params)
        self._last_feedback_time: float | None = None
        self._last_block_reason: str | None = None

        self.safe_pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.status_pub = self.create_publisher(SafetyStatus, '/safety/status', 10)

        self.create_subscription(Twist, '/cmd_vel_teleop', self._on_teleop_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_nav_cmd, 10)
        self.create_subscription(SafetyHeartbeat, '/safety/heartbeat', self._on_heartbeat, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(BatteryState, '/battery', self._on_battery, 10)

        self.create_service(ResetEstop, '/safety/reset_estop', self._on_reset_estop)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self._timer = self.create_timer(1.0 / command_rate, self._tick)

    def _on_teleop_cmd(self, msg: Twist) -> None:
        with self._lock:
            self.gate.set_cmd(SOURCE_TELEOP, node_monotonic_time(self), msg.linear.x, msg.angular.z)

    def _on_nav_cmd(self, msg: Twist) -> None:
        with self._lock:
            self.gate.set_cmd(
                SOURCE_AUTONOMOUS, node_monotonic_time(self), msg.linear.x, msg.angular.z
            )

    def _on_heartbeat(self, msg: SafetyHeartbeat) -> None:
        with self._lock:
            self.gate.set_heartbeat(
                node_monotonic_time(self),
                msg.mode,
                strict_hold=msg.strict_hold,
                source=msg.source,
            )

    def _on_odom(self, _msg: Odometry) -> None:
        with self._lock:
            self._last_feedback_time = node_monotonic_time(self)

    def _on_battery(self, msg: BatteryState) -> None:
        with self._lock:
            self.gate.set_voltage(node_monotonic_time(self), float(msg.voltage))

    def _on_reset_estop(
        self, req: ResetEstop.Request, resp: ResetEstop.Response
    ) -> ResetEstop.Response:
        with self._lock:
            ok, message = self.gate.reset_estop(req.reason)
        resp.success = ok
        resp.message = message
        return resp

    def _on_set_parameters(self, parameters):
        with self._lock:
            return apply_safety_param_updates(self.gate, parameters)

    def _tick(self) -> None:
        now = node_monotonic_time(self)
        with self._lock:
            decision = self.gate.update(now, self._last_feedback_time)

        twist = Twist()
        twist.linear.x = decision.vx
        twist.angular.z = decision.wz
        self.safe_pub.publish(twist)

        stamp = self.get_clock().now().to_msg()
        self.status_pub.publish(make_safety_status_msg(stamp, decision))

        if decision.block_reason != self._last_block_reason:
            self.get_logger().info(
                f'safety_gate state: mode={decision.mode} source={decision.active_source} '
                f'block={decision.block_reason}'
            )
            self._last_block_reason = decision.block_reason

    def close(self) -> None:
        """Publish final zero command and stop timer cleanly."""
        self._timer.cancel()
        stop = Twist()
        try:
            self.safe_pub.publish(stop)
        except Exception:
            pass


def main(args=None) -> int:
    """Entry point for standalone ROS-topic safety_gate_node."""
    rclpy.init(args=args)
    try:
        node = SafetyGateNode()
    except Exception as exc:
        print(f'safety_gate_node: {exc}', file=sys.stderr, flush=True)
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
