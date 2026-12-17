"""Shared ROS 2 parameter, callback mixin, and SafetyStatus helpers internal to r550_base."""

from __future__ import annotations

import time
from typing import Any

from geometry_msgs.msg import Twist
from r550_msgs.msg import SafetyHeartbeat, SafetyStatus
from r550_msgs.srv import ResetEstop
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter

from .safety_gate import (
    DEFAULT_AUTO_HEARTBEAT_TIMEOUT_SEC,
    DEFAULT_BATTERY_FILTER_TIME_SEC,
    DEFAULT_BATTERY_HYSTERESIS_V,
    DEFAULT_CMD_TIMEOUT_SEC,
    DEFAULT_COMMAND_RATE_HZ,
    DEFAULT_FEEDBACK_TIMEOUT_SEC,
    DEFAULT_MAX_ACCEL_MPS2,
    DEFAULT_MAX_REVERSE_VX_MPS,
    DEFAULT_MAX_VX_MPS,
    DEFAULT_MAX_WZ_RADPS,
    DEFAULT_MIN_BATTERY_VOLTAGE_V,
    DEFAULT_MIN_STEER_VX_MPS,
    DEFAULT_MIN_TURN_RADIUS_LEFT_M,
    DEFAULT_MIN_TURN_RADIUS_RIGHT_M,
    DEFAULT_TELEOP_HEARTBEAT_TIMEOUT_SEC,
    SOURCE_AUTONOMOUS,
    SOURCE_TELEOP,
    SafetyDecision,
    SafetyGate,
)

SAFETY_PARAMETERS: tuple[tuple[str, Any], ...] = (
    ('command_rate', DEFAULT_COMMAND_RATE_HZ),
    ('cmd_timeout', DEFAULT_CMD_TIMEOUT_SEC),
    ('feedback_timeout', DEFAULT_FEEDBACK_TIMEOUT_SEC),
    ('teleop_heartbeat_timeout', DEFAULT_TELEOP_HEARTBEAT_TIMEOUT_SEC),
    ('auto_heartbeat_timeout', DEFAULT_AUTO_HEARTBEAT_TIMEOUT_SEC),
    ('max_vx', DEFAULT_MAX_VX_MPS),
    ('max_reverse_vx', DEFAULT_MAX_REVERSE_VX_MPS),
    ('max_wz', DEFAULT_MAX_WZ_RADPS),
    ('max_accel', DEFAULT_MAX_ACCEL_MPS2),
    ('min_steer_vx', DEFAULT_MIN_STEER_VX_MPS),
    ('min_turn_radius_left', DEFAULT_MIN_TURN_RADIUS_LEFT_M),
    ('min_turn_radius_right', DEFAULT_MIN_TURN_RADIUS_RIGHT_M),
    ('straight_trim', 0.0),
    ('min_battery_voltage', DEFAULT_MIN_BATTERY_VOLTAGE_V),
    ('battery_hysteresis', DEFAULT_BATTERY_HYSTERESIS_V),
    ('battery_filter_time', DEFAULT_BATTERY_FILTER_TIME_SEC),
)

GATE_TUNABLE_KEYS = frozenset({
    'enable_commands',
    'cmd_timeout',
    'feedback_timeout',
    'teleop_heartbeat_timeout',
    'auto_heartbeat_timeout',
    'max_vx',
    'max_reverse_vx',
    'max_wz',
    'max_accel',
    'min_steer_vx',
    'min_turn_radius_left',
    'min_turn_radius_right',
    'straight_trim',
    'min_battery_voltage',
    'battery_hysteresis',
    'battery_filter_time',
})


def declare_safety_gate_params(node: Node, *, default_enable_commands: bool) -> dict[str, Any]:
    """Declare Safety Gate ROS parameters on node and return resolved values."""
    params: dict[str, Any] = {
        'enable_commands': node.declare_parameter('enable_commands', default_enable_commands).value
    }
    for name, default in SAFETY_PARAMETERS:
        params[name] = node.declare_parameter(name, default).value
    return params


def build_safety_gate(params: dict[str, Any]) -> SafetyGate:
    """Instantiate SafetyGate from declared parameter dictionary."""
    return SafetyGate(
        enable_commands=bool(params['enable_commands']),
        cmd_timeout=float(params['cmd_timeout']),
        feedback_timeout=float(params['feedback_timeout']),
        teleop_heartbeat_timeout=float(params['teleop_heartbeat_timeout']),
        auto_heartbeat_timeout=float(params['auto_heartbeat_timeout']),
        max_vx=float(params['max_vx']),
        max_reverse_vx=float(params['max_reverse_vx']),
        max_wz=float(params['max_wz']),
        max_accel=float(params['max_accel']),
        min_steer_vx=float(params['min_steer_vx']),
        min_turn_radius_left=float(params['min_turn_radius_left']),
        min_turn_radius_right=float(params['min_turn_radius_right']),
        straight_trim=float(params['straight_trim']),
        min_battery_voltage=float(params['min_battery_voltage']),
        battery_hysteresis=float(params['battery_hysteresis']),
        battery_filter_time=float(params['battery_filter_time']),
    )


def apply_safety_param_updates(
    gate: SafetyGate, parameters: list[Parameter]
) -> SetParametersResult:
    """Validate and apply runtime ROS parameter updates onto SafetyGate."""
    updates: dict[str, Any] = {}
    for param in parameters:
        if param.name in GATE_TUNABLE_KEYS:
            updates[param.name] = param.value
    if not updates:
        return SetParametersResult(successful=True)
    try:
        gate.update_limits(**updates)
    except (TypeError, ValueError) as exc:
        return SetParametersResult(successful=False, reason=str(exc))
    return SetParametersResult(successful=True)


def make_safety_status_msg(
    stamp,
    decision: SafetyDecision,
    *,
    gyro_bias_ready: bool = False,
    gyro_bias_z: float = 0.0,
) -> SafetyStatus:
    """Convert SafetyDecision into r550_msgs/SafetyStatus message."""
    msg = SafetyStatus()
    msg.stamp = stamp
    msg.mode = decision.mode
    msg.active_source = decision.active_source
    msg.block_reason = decision.block_reason
    msg.commands_enabled = bool(decision.commands_enabled)
    msg.authorized = decision.authorized
    msg.estop_latched = decision.estop_latched
    msg.low_voltage_tripped = decision.low_voltage_tripped
    msg.battery_voltage_raw = float(decision.battery_voltage_raw)
    msg.battery_voltage_filtered = float(decision.battery_voltage_filtered)
    msg.gyro_bias_ready = bool(gyro_bias_ready)
    msg.gyro_bias_z = float(gyro_bias_z)
    msg.cmd_vx = float(decision.vx)
    msg.cmd_wz = float(decision.wz)
    return msg


def node_monotonic_time(node: Node) -> float:
    """Return sim time (s) if use_sim_time is active, else monotonic time (s)."""
    if node.get_parameter('use_sim_time').value:
        return node.get_clock().now().nanoseconds * 1e-9
    return time.monotonic()


class SafetyGateRosMixin:
    """Shared ROS 2 safety topic/service callbacks and transition logger."""

    def _register_safety_interfaces(self) -> None:
        self._last_block_reason: str | None = None
        self.create_subscription(Twist, '/cmd_vel_teleop', self._on_teleop_cmd, 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_nav_cmd, 10)
        self.create_subscription(SafetyHeartbeat, '/safety/heartbeat', self._on_heartbeat, 10)
        self.create_service(ResetEstop, '/safety/reset_estop', self._on_reset_estop)
        self.add_on_set_parameters_callback(self._on_set_parameters)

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

    def _current_feedback_time(self) -> float | None:
        return None

    def _on_reset_estop(
        self, req: ResetEstop.Request, resp: ResetEstop.Response
    ) -> ResetEstop.Response:
        now = node_monotonic_time(self)
        with self._lock:
            ok, message = self.gate.reset_estop(
                req.reason,
                now=now,
                last_feedback_time=self._current_feedback_time(),
            )
        resp.success = ok
        resp.message = message
        return resp

    def _on_set_parameters(self, parameters):
        with self._lock:
            return apply_safety_param_updates(self.gate, parameters)

    def _log_block_transition(self, decision: SafetyDecision) -> None:
        if decision.block_reason != self._last_block_reason:
            self.get_logger().info(
                f'safety_gate state: mode={decision.mode} source={decision.active_source} '
                f'block={decision.block_reason}'
            )
            self._last_block_reason = decision.block_reason
