"""Standalone ROS-topic Safety Gate node for simulation and modular reuse."""

from __future__ import annotations

import sys
import threading

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from r550_msgs.msg import SafetyStatus
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from ._ros_common import (
    SafetyGateRosMixin,
    build_safety_gate,
    declare_safety_gate_params,
    make_safety_status_msg,
    node_monotonic_time,
)


class SafetyGateNode(SafetyGateRosMixin, Node):
    """Thin ROS 2 wrapper around SafetyGate reading /odom and /battery topics."""

    def __init__(self, node_name: str = 'r550_base', *, parameter_overrides=None) -> None:
        super().__init__(node_name, parameter_overrides=parameter_overrides)
        self._lock = threading.Lock()
        params = declare_safety_gate_params(self, default_enable_commands=False)
        command_rate = float(params['command_rate'])
        if command_rate <= 0.0:
            raise ValueError('command_rate must be > 0')

        self.gate = build_safety_gate(params)
        self._last_feedback_time: float | None = None

        self.safe_pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.status_pub = self.create_publisher(SafetyStatus, '/safety/status', 10)

        self._register_safety_interfaces()
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(BatteryState, '/battery', self._on_battery, 10)

        self._timer = self.create_timer(1.0 / command_rate, self._tick)

    def _current_feedback_time(self) -> float | None:
        return self._last_feedback_time

    def _on_odom(self, _msg: Odometry) -> None:
        with self._lock:
            self._last_feedback_time = node_monotonic_time(self)

    def _on_battery(self, msg: BatteryState) -> None:
        with self._lock:
            self.gate.set_voltage(node_monotonic_time(self), float(msg.voltage))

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
        self._log_block_transition(decision)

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
