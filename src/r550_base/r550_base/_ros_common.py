"""Shared ROS 2 parameter and SafetyStatus helpers internal to r550_base."""

from __future__ import annotations

import time
from typing import Any

from r550_msgs.msg import SafetyStatus
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter

from .safety_gate import SafetyDecision, SafetyGate

SAFETY_PARAMETERS: tuple[tuple[str, Any], ...] = (
    ('command_rate', 20.0),
    ('cmd_timeout', 0.3),
    ('feedback_timeout', 0.5),
    ('teleop_heartbeat_timeout', 0.35),
    ('auto_heartbeat_timeout', 0.5),
    ('max_vx', 0.3),
    ('max_reverse_vx', 0.15),
    ('max_wz', 1.0),
    ('max_accel', 0.5),
    ('min_steer_vx', 0.02),
    ('min_turn_radius_left', 0.315),
    ('min_turn_radius_right', 0.35),
    ('straight_trim', 0.0),
    ('min_battery_voltage', 10.5),
    ('battery_hysteresis', 0.2),
    ('battery_filter_time', 2.0),
    ('max_run_time', 0.0),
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
    'max_run_time',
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
        max_run_time=float(params['max_run_time']),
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
