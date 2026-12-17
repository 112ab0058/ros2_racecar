"""TDD tests for SafetyGate: arbitration, timeouts, LPF/hysteresis, and Ackermann limits."""

import math

import pytest

from r550_base.safety_gate import (
    BLOCK_CMD_TIMEOUT,
    BLOCK_COMMANDS_DISABLED,
    BLOCK_ESTOP,
    BLOCK_FEEDBACK_TIMEOUT,
    BLOCK_HEARTBEAT_TIMEOUT,
    BLOCK_IDLE_DISARMED,
    BLOCK_LOW_VOLTAGE,
    BLOCK_NON_FINITE,
    BLOCK_NONE,
    MODE_AUTONOMOUS,
    MODE_ESTOP,
    MODE_IDLE,
    MODE_TELEOP,
    SOURCE_AUTONOMOUS,
    SOURCE_NONE,
    SOURCE_TELEOP,
    SafetyGate,
)


def _armed_gate(**kwargs):
    defaults = dict(enable_commands=True)
    defaults.update(kwargs)
    gate = SafetyGate(**defaults)
    gate.set_voltage(0.0, 12.0)
    gate.set_heartbeat(0.0, MODE_TELEOP, strict_hold=True, source='test')
    gate.update(0.0, last_feedback_time=0.0)
    return gate


def test_disabled_by_default_blocks_all_motion():
    gate = SafetyGate()
    gate.set_voltage(0.0, 12.0)
    gate.set_heartbeat(0.0, MODE_TELEOP, strict_hold=True)
    gate.set_cmd(SOURCE_TELEOP, 0.0, 0.2, 0.3)
    d = gate.update(0.05, last_feedback_time=0.05)
    assert (d.vx, d.wz) == (0.0, 0.0)
    assert not d.commands_enabled
    assert not d.authorized
    assert d.block_reason == BLOCK_COMMANDS_DISABLED


def test_single_source_arbitration_by_heartbeat_mode():
    gate = _armed_gate()
    gate.set_cmd(SOURCE_TELEOP, 0.0, 0.20, 0.40)
    gate.set_cmd(SOURCE_AUTONOMOUS, 0.0, 0.10, -0.20)

    # TELEOP mode ignores AUTONOMOUS cmd
    d = gate.update(0.05, last_feedback_time=0.05)
    assert d.block_reason == BLOCK_NONE
    assert d.active_source == SOURCE_TELEOP
    assert d.vx == pytest.approx(0.025)  # 0.5 * 0.05 ramp

    # Switch to AUTONOMOUS mode -> ignores TELEOP cmd
    gate.set_heartbeat(0.10, MODE_AUTONOMOUS, strict_hold=False)
    gate.set_cmd(SOURCE_AUTONOMOUS, 0.10, 0.10, -0.20)
    d = gate.update(0.10, last_feedback_time=0.10)
    assert d.active_source == SOURCE_AUTONOMOUS
    assert d.vx == pytest.approx(0.050)
    assert d.wz == pytest.approx(-0.100)  # curvature -0.20/0.10 = -2.0 * 0.05

    # IDLE forces immediate zero
    gate.set_heartbeat(0.15, MODE_IDLE, strict_hold=False)
    d = gate.update(0.15, last_feedback_time=0.15)
    assert (d.vx, d.wz) == (0.0, 0.0)
    assert d.active_source == SOURCE_NONE
    assert d.block_reason == BLOCK_IDLE_DISARMED


def test_heartbeat_timeouts_teleop_vs_autonomous():
    gate = _armed_gate()
    gate.set_cmd(SOURCE_TELEOP, 0.0, 0.2, 0.0)
    assert gate.update(0.30, last_feedback_time=0.30).block_reason == BLOCK_NONE

    # Teleop > 0.35 s -> HEARTBEAT_TIMEOUT immediate stop
    gate.set_cmd(SOURCE_TELEOP, 0.36, 0.2, 0.0)
    d = gate.update(0.36, last_feedback_time=0.36)
    assert (d.vx, d.wz) == (0.0, 0.0)
    assert d.block_reason == BLOCK_HEARTBEAT_TIMEOUT

    # Autonomous with strict_hold=False permits up to 0.50 s
    gate.set_heartbeat(1.0, MODE_AUTONOMOUS, strict_hold=False)
    gate.set_cmd(SOURCE_AUTONOMOUS, 1.40, 0.2, 0.0)
    assert gate.update(1.45, last_feedback_time=1.45).block_reason == BLOCK_NONE
    gate.set_cmd(SOURCE_AUTONOMOUS, 1.51, 0.2, 0.0)
    d2 = gate.update(1.51, last_feedback_time=1.51)
    assert (d2.vx, d2.wz) == (0.0, 0.0)
    assert d2.block_reason == BLOCK_HEARTBEAT_TIMEOUT


def test_estop_latches_and_requires_reset_estop():
    gate = _armed_gate()
    gate.set_cmd(SOURCE_TELEOP, 0.0, 0.2, 0.0)
    gate.update(0.05, last_feedback_time=0.05)

    gate.set_heartbeat(0.10, MODE_ESTOP, strict_hold=True)
    d = gate.update(0.10, last_feedback_time=0.10)
    assert (d.vx, d.wz) == (0.0, 0.0)
    assert d.estop_latched
    assert d.block_reason == BLOCK_ESTOP

    # Sending TELEOP heartbeat does NOT clear latched ESTOP
    gate.set_heartbeat(0.15, MODE_TELEOP, strict_hold=True)
    gate.set_cmd(SOURCE_TELEOP, 0.15, 0.2, 0.0)
    d2 = gate.update(0.15, last_feedback_time=0.15)
    assert (d2.vx, d2.wz) == (0.0, 0.0)
    assert d2.estop_latched
    assert d2.block_reason == BLOCK_ESTOP

    # ResetEstop unlatches to IDLE; fresh heartbeat allows motion again
    ok, _ = gate.reset_estop('operator clear')
    assert ok
    d3 = gate.update(0.20, last_feedback_time=0.20)
    assert not d3.estop_latched
    assert d3.block_reason == BLOCK_IDLE_DISARMED

    gate.set_heartbeat(0.25, MODE_TELEOP, strict_hold=True)
    gate.set_cmd(SOURCE_TELEOP, 0.25, 0.2, 0.0)
    d4 = gate.update(0.25, last_feedback_time=0.25)
    assert d4.block_reason == BLOCK_NONE


def test_strict_priority_order_and_immediate_zero_bypass_ramp():
    """Priority: ESTOP/unauth > feedback_timeout > low_voltage > cmd_timeout > NaN/Inf."""
    gate = _armed_gate()
    # Ramp up speed first
    for i in range(1, 10):
        t = i * 0.05
        gate.set_heartbeat(t, MODE_TELEOP, strict_hold=True)
        gate.set_cmd(SOURCE_TELEOP, t, 0.25, 0.0)
        d = gate.update(t, last_feedback_time=t)
    assert d.vx > 0.15

    # All lower faults active simultaneously + NaN command
    gate.set_voltage(1.0, 10.0)  # cold-filter jump if first? Wait: feed sustained low V
    for j in range(1, 50):
        gate.set_voltage(1.0 + j * 0.1, 10.0)
    t_fault = 6.0
    gate.set_heartbeat(t_fault, MODE_TELEOP, strict_hold=True)
    gate.set_cmd(SOURCE_TELEOP, t_fault, math.nan, 0.0)

    # Feedback lost + low voltage + cmd ok/non-finite -> FEEDBACK_TIMEOUT wins
    d1 = gate.update(t_fault, last_feedback_time=t_fault - 0.6)
    assert (d1.vx, d1.wz) == (0.0, 0.0)  # immediate zero, bypasses ramp
    assert d1.block_reason == BLOCK_FEEDBACK_TIMEOUT

    # Feedback restored -> LOW_VOLTAGE wins over CMD_TIMEOUT/NON_FINITE
    gate.set_heartbeat(t_fault + 0.5, MODE_TELEOP, strict_hold=True)
    d2 = gate.update(t_fault + 0.5, last_feedback_time=t_fault + 0.5)
    assert d2.block_reason == BLOCK_LOW_VOLTAGE

    # Voltage recovered -> CMD_TIMEOUT (> 0.3s) wins over NON_FINITE
    for j in range(1, 60):
        gate.set_voltage(t_fault + 0.5 + j * 0.1, 12.2)
    t_rec = t_fault + 6.5
    gate.set_heartbeat(t_rec, MODE_TELEOP, strict_hold=True)
    d3 = gate.update(t_rec, last_feedback_time=t_rec)
    assert d3.block_reason == BLOCK_CMD_TIMEOUT

    # Fresh NaN command -> NON_FINITE
    gate.set_cmd(SOURCE_TELEOP, t_rec, 0.1, math.inf)
    d4 = gate.update(t_rec + 0.05, last_feedback_time=t_rec + 0.05)
    assert (d4.vx, d4.wz) == (0.0, 0.0)
    assert d4.block_reason == BLOCK_NON_FINITE

    # ESTOP overrides everything
    gate.set_heartbeat(t_rec + 0.05, MODE_ESTOP, strict_hold=True)
    d5 = gate.update(t_rec + 0.05, last_feedback_time=t_rec - 2.0)
    assert d5.block_reason == BLOCK_ESTOP


def test_battery_lpf_ignores_short_sag_and_enforces_hysteresis():
    gate = _armed_gate(
        min_battery_voltage=10.5,
        battery_hysteresis=0.2,
        battery_filter_time=2.0,
    )
    gate.set_voltage(0.0, 11.2)
    # Short 0.2 s sag to 9.8 V under acceleration -> LPF keeps filtered >= 10.5 V
    gate.set_voltage(0.2, 9.8)
    gate.set_heartbeat(0.2, MODE_TELEOP, strict_hold=True)
    gate.set_cmd(SOURCE_TELEOP, 0.2, 0.2, 0.0)
    d = gate.update(0.2, last_feedback_time=0.2)
    assert d.battery_voltage_filtered >= 10.5
    assert not d.low_voltage_tripped
    assert d.block_reason == BLOCK_NONE

    # Sustained low voltage < 10.5 V trips protection
    for i in range(1, 40):
        gate.set_voltage(0.2 + i * 0.1, 10.2)
    t = 4.2
    gate.set_heartbeat(t, MODE_TELEOP, strict_hold=True)
    gate.set_cmd(SOURCE_TELEOP, t, 0.2, 0.0)
    d_low = gate.update(t, last_feedback_time=t)
    assert d_low.low_voltage_tripped
    assert d_low.block_reason == BLOCK_LOW_VOLTAGE
    assert (d_low.vx, d_low.wz) == (0.0, 0.0)

    # Rising to 10.6 V (< 10.7 V hysteresis threshold) stays tripped
    for i in range(1, 80):
        gate.set_voltage(t + i * 0.1, 10.6)
    t2 = t + 8.0
    gate.set_heartbeat(t2, MODE_TELEOP, strict_hold=True)
    gate.set_cmd(SOURCE_TELEOP, t2, 0.2, 0.0)
    d_hyst = gate.update(t2, last_feedback_time=t2)
    assert d_hyst.low_voltage_tripped
    assert d_hyst.block_reason == BLOCK_LOW_VOLTAGE

    # Rising >= 10.7 V clears hysteresis
    for i in range(1, 80):
        gate.set_voltage(t2 + i * 0.1, 10.8)
    t3 = t2 + 8.0
    gate.set_heartbeat(t3, MODE_TELEOP, strict_hold=True)
    gate.set_cmd(SOURCE_TELEOP, t3, 0.2, 0.0)
    d_ok = gate.update(t3, last_feedback_time=t3)
    assert not d_ok.low_voltage_tripped
    assert d_ok.block_reason == BLOCK_NONE


def test_zero_in_place_turn_clamp_and_curvature_preserving_ramp():
    gate = _armed_gate(max_accel=0.5, min_steer_vx=0.02, max_vx=0.3, max_wz=2.0)

    # Pure spot turn (vx=0, wz=0.8) -> wz forced to 0
    gate.set_cmd(SOURCE_TELEOP, 0.0, 0.0, 0.8)
    d0 = gate.update(0.05, last_feedback_time=0.05)
    assert d0.vx == 0.0 and d0.wz == 0.0

    # Near-zero vx (< min_steer_vx) -> wz forced to 0
    gate.set_cmd(SOURCE_TELEOP, 0.05, 0.015, 0.5)
    d1 = gate.update(0.10, last_feedback_time=0.10)
    assert d1.wz == 0.0

    # Valid curve (vx=0.20, wz=0.40 => k=2.0): ramp preserves k=2.0 across accel ticks
    ratios = []
    for i in range(3, 12):
        t = i * 0.05
        gate.set_heartbeat(t, MODE_TELEOP, strict_hold=True)
        gate.set_cmd(SOURCE_TELEOP, t, 0.20, 0.40)
        d = gate.update(t, last_feedback_time=t)
        if d.vx >= 0.02:
            ratios.append(d.wz / d.vx)
    assert len(ratios) >= 4
    assert all(r == pytest.approx(2.0, abs=1e-6) for r in ratios)


def test_asymmetric_min_turn_radius_and_speed_limits():
    gate = _armed_gate(
        max_vx=0.3,
        max_reverse_vx=0.15,
        max_wz=2.0,
        max_accel=10.0,
        min_turn_radius_left=0.315,
        min_turn_radius_right=0.35,
    )

    # Left full lock clamp: k_max_left = 1 / 0.315
    gate.set_cmd(SOURCE_TELEOP, 0.0, 0.5, 5.0)  # vx clamped to 0.3, k=10 -> clamped to 1/0.315
    d_left = gate.update(0.05, last_feedback_time=0.05)
    assert d_left.vx == pytest.approx(0.3)
    assert d_left.wz == pytest.approx(0.3 / 0.315)

    # Right full lock clamp: k_max_right = -1 / 0.35
    gate.set_heartbeat(0.10, MODE_TELEOP, strict_hold=True)
    gate.set_cmd(SOURCE_TELEOP, 0.10, 0.3, -5.0)
    d_right = gate.update(0.15, last_feedback_time=0.15)
    assert d_right.vx == pytest.approx(0.3)
    assert d_right.wz == pytest.approx(-0.3 / 0.35)

    # Reverse speed clamp (-0.15 m/s) and wheel direction preserved (k = wz/vx)
    for i in range(4, 10):
        t = i * 0.05
        gate.set_heartbeat(t, MODE_TELEOP, strict_hold=True)
        gate.set_cmd(SOURCE_TELEOP, t, -0.3, -1.5)  # k = +5.0 -> clamped to +1/0.315
        d_rev = gate.update(t, last_feedback_time=t)
    assert d_rev.vx == pytest.approx(-0.15)
    assert d_rev.wz == pytest.approx(-0.15 / 0.315)


def test_straight_trim_curvature_compensation():
    gate = _armed_gate(max_accel=10.0, straight_trim=-0.0925)
    gate.set_cmd(SOURCE_TELEOP, 0.0, 0.20, 0.0)
    d = gate.update(0.05, last_feedback_time=0.05)
    assert d.vx == pytest.approx(0.20)
    assert d.wz == pytest.approx(-0.0925 * 0.20)
