"""Black-box seam tests for Ticket 03: SafetyStatus split, 9-tier priority, and reset_estop guard."""

from __future__ import annotations

import math
import pathlib
import re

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

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
SAFETY_STATUS_MSG = REPO_ROOT / 'src' / 'r550_msgs' / 'msg' / 'SafetyStatus.msg'
SAFETY_GATE_PY = REPO_ROOT / 'src' / 'r550_base' / 'r550_base' / 'safety_gate.py'


def _feed_sustained_voltage(gate: SafetyGate, start_t: float, volts: float, steps: int = 50) -> float:
    """Feed sustained voltage samples at 0.1 s intervals to settle the 2.0 s LPF."""
    t = start_t
    for i in range(steps):
        t = start_t + i * 0.1
        gate.set_voltage(t, volts)
    return t


def test_safety_status_msg_declares_commands_enabled_and_split_reasons():
    """AC1: SafetyStatus.msg declares bool commands_enabled and COMMANDS_DISABLED | IDLE_DISARMED."""
    text = SAFETY_STATUS_MSG.read_text(encoding='utf-8')
    assert re.search(r'^\s*bool\s+commands_enabled\b', text, re.MULTILINE)
    assert 'COMMANDS_DISABLED' in text
    assert 'IDLE_DISARMED' in text
    assert 'NOT_AUTHORIZED' not in text


def test_nine_priority_levels_in_exact_order_and_commands_enabled_flag():
    """AC2: All 9 priority levels of SafetyGate evaluate in strict order with commands_enabled."""
    # Ref: docs/REFERENCE.md#HW-STEER (0.3 s cmd, 0.5 s feedback, 0.35 s teleop hb, 10.5 V / 0.2 V hyst)
    gate = SafetyGate(enable_commands=False)

    # Cold-start decision: enable_commands=False -> COMMANDS_DISABLED
    assert gate.last_decision.commands_enabled is False
    assert gate.last_decision.block_reason == BLOCK_COMMANDS_DISABLED
    assert gate.last_decision.authorized is False

    # Build a state where ALL 8 fault/block conditions are simultaneously active:
    # 1. estop_latched = True
    # 2. enable_commands = False
    # 3. mode = IDLE (and heartbeat_time = None)
    # 4. heartbeat expired (after we later arm)
    # 5. feedback missing / timed out
    # 6. low_voltage_tripped = True
    # 7. cmd missing / timed out
    # 8. non-finite cmd
    t = _feed_sustained_voltage(gate, 0.0, 10.0)
    gate.set_cmd(SOURCE_TELEOP, t, math.nan, 0.0)
    gate.trigger_estop('fault-stack')

    # Priority 1: ESTOP overrides COMMANDS_DISABLED and all lower faults
    d1 = gate.update(t + 1.0, last_feedback_time=t - 2.0)
    assert d1.block_reason == BLOCK_ESTOP
    assert d1.authorized is False
    assert d1.commands_enabled is False
    assert d1.active_source == SOURCE_NONE
    assert (d1.vx, d1.wz) == (0.0, 0.0)

    # Clear ESTOP while temporarily restoring voltage & feedback so reset_estop is permitted,
    # then re-introduce low voltage + missing feedback to test Priorities 2..9.
    t = _feed_sustained_voltage(gate, t + 2.0, 12.2)
    gate.update(t, last_feedback_time=t)
    ok, _ = gate.reset_estop('clear for priority walk', now=t, last_feedback_time=t)
    assert ok is True

    # Re-trip low voltage while enable_commands is still False
    t = _feed_sustained_voltage(gate, t + 0.1, 10.0)
    gate.set_cmd(SOURCE_TELEOP, t, math.nan, 0.0)

    # Priority 2: COMMANDS_DISABLED overrides IDLE_DISARMED, FEEDBACK_TIMEOUT, LOW_VOLTAGE, etc.
    d2 = gate.update(t + 1.0, last_feedback_time=None)
    assert d2.block_reason == BLOCK_COMMANDS_DISABLED
    assert d2.authorized is False
    assert d2.commands_enabled is False
    assert d2.active_source == SOURCE_NONE
    assert (d2.vx, d2.wz) == (0.0, 0.0)

    # Enable commands at runtime -> commands_enabled becomes True
    gate.update_limits(enable_commands=True)

    # Priority 3a: IDLE_DISARMED (mode == IDLE) overrides FEEDBACK_TIMEOUT, LOW_VOLTAGE, CMD_TIMEOUT, NON_FINITE
    d3a = gate.update(t + 1.1, last_feedback_time=None)
    assert d3a.block_reason == BLOCK_IDLE_DISARMED
    assert d3a.authorized is False
    assert d3a.commands_enabled is True
    assert d3a.active_source == SOURCE_NONE
    assert (d3a.vx, d3a.wz) == (0.0, 0.0)

    # Priority 3b: IDLE_DISARMED when heartbeat is None (fresh gate with enable_commands=True)
    fresh_gate = SafetyGate(enable_commands=True)
    d3b = fresh_gate.update(0.1, last_feedback_time=None)
    assert d3b.block_reason == BLOCK_IDLE_DISARMED
    assert d3b.authorized is False
    assert d3b.commands_enabled is True

    # Priority 4: HEARTBEAT_TIMEOUT (teleop > 0.35 s) overrides FEEDBACK_TIMEOUT, LOW_VOLTAGE, etc.
    hb_t = t + 1.2
    gate.set_heartbeat(hb_t, MODE_TELEOP, strict_hold=True, source='test')
    d4 = gate.update(hb_t + 0.36, last_feedback_time=None)
    assert d4.block_reason == BLOCK_HEARTBEAT_TIMEOUT
    assert d4.authorized is False
    assert d4.commands_enabled is True
    assert d4.active_source == SOURCE_NONE
    assert (d4.vx, d4.wz) == (0.0, 0.0)

    # Priority 5: FEEDBACK_TIMEOUT overrides LOW_VOLTAGE, CMD_TIMEOUT, NON_FINITE
    now = hb_t + 0.5
    gate.set_heartbeat(now, MODE_TELEOP, strict_hold=True, source='test')
    gate.set_cmd(SOURCE_TELEOP, now, math.inf, 0.0)
    d5_missing = gate.update(now, last_feedback_time=None)
    assert d5_missing.block_reason == BLOCK_FEEDBACK_TIMEOUT
    assert d5_missing.authorized is True
    assert d5_missing.commands_enabled is True
    assert d5_missing.active_source == SOURCE_TELEOP
    assert (d5_missing.vx, d5_missing.wz) == (0.0, 0.0)

    d5_stale = gate.update(now, last_feedback_time=now - 0.51)
    assert d5_stale.block_reason == BLOCK_FEEDBACK_TIMEOUT
    assert d5_stale.authorized is True
    assert d5_stale.commands_enabled is True

    # Priority 6: LOW_VOLTAGE overrides CMD_TIMEOUT and NON_FINITE
    now += 0.1
    gate.set_heartbeat(now, MODE_TELEOP, strict_hold=True, source='test')
    d6 = gate.update(now, last_feedback_time=now)
    assert d6.block_reason == BLOCK_LOW_VOLTAGE
    assert d6.authorized is True
    assert d6.commands_enabled is True
    assert d6.active_source == SOURCE_TELEOP
    assert (d6.vx, d6.wz) == (0.0, 0.0)

    # Priority 7: Recover voltage (>= 10.7 V hysteresis), stale non-finite cmd (> 0.3 s) -> CMD_TIMEOUT
    t_rec = _feed_sustained_voltage(gate, now + 0.1, 12.2)
    gate.set_heartbeat(t_rec, MODE_TELEOP, strict_hold=True, source='test')
    d7 = gate.update(t_rec, last_feedback_time=t_rec)
    assert d7.block_reason == BLOCK_CMD_TIMEOUT
    assert d7.authorized is True
    assert d7.commands_enabled is True
    assert d7.active_source == SOURCE_TELEOP
    assert (d7.vx, d7.wz) == (0.0, 0.0)

    # Priority 8: Fresh non-finite cmd -> NON_FINITE
    gate.set_cmd(SOURCE_TELEOP, t_rec, math.nan, 0.0)
    d8 = gate.update(t_rec + 0.05, last_feedback_time=t_rec + 0.05)
    assert d8.block_reason == BLOCK_NON_FINITE
    assert d8.authorized is True
    assert d8.commands_enabled is True
    assert d8.active_source == SOURCE_TELEOP
    assert (d8.vx, d8.wz) == (0.0, 0.0)

    # Priority 9: Valid fresh cmd -> NONE
    t_ok = t_rec + 0.10
    gate.set_heartbeat(t_ok, MODE_TELEOP, strict_hold=True, source='test')
    gate.set_cmd(SOURCE_TELEOP, t_ok, 0.2, 0.0)
    d9 = gate.update(t_ok, last_feedback_time=t_ok)
    assert d9.block_reason == BLOCK_NONE
    assert d9.authorized is True
    assert d9.commands_enabled is True
    assert d9.active_source == SOURCE_TELEOP
    assert d9.vx > 0.0

    # Also verify AUTONOMOUS heartbeat timeout (0.5 s)
    t_auto = t_ok + 0.2
    gate.set_heartbeat(t_auto, MODE_AUTONOMOUS, strict_hold=False, source='mission')
    gate.set_cmd(SOURCE_AUTONOMOUS, t_auto + 0.45, 0.2, 0.0)
    assert gate.update(t_auto + 0.45, last_feedback_time=t_auto + 0.45).block_reason == BLOCK_NONE
    d_auto_to = gate.update(t_auto + 0.51, last_feedback_time=t_auto + 0.51)
    assert d_auto_to.block_reason == BLOCK_HEARTBEAT_TIMEOUT
    assert d_auto_to.authorized is False
    assert d_auto_to.commands_enabled is True


def test_reset_estop_rejects_low_voltage_and_feedback_timeout_but_allows_cold_start():
    """AC3: reset_estop blocks on low_voltage_tripped or established-then-timed-out feedback; allows cold start."""
    # 1. Cold-start before first feedback (last_feedback_time is None, low_voltage_tripped is False)
    cold_gate = SafetyGate(enable_commands=True)
    cold_gate.trigger_estop('cold-start estop')
    ok_cold, msg_cold = cold_gate.reset_estop('operator cold clear')
    assert ok_cold is True, msg_cold
    assert cold_gate.estop_latched is False
    assert cold_gate.mode == MODE_IDLE

    # Cold-start with explicit now and last_feedback_time=None is also allowed
    cold_gate.trigger_estop('cold-start estop 2')
    ok_cold2, _ = cold_gate.reset_estop('operator cold clear 2', now=1.0, last_feedback_time=None)
    assert ok_cold2 is True
    assert cold_gate.estop_latched is False
    assert cold_gate.mode == MODE_IDLE

    # 2. Reject when low_voltage_tripped is True (even with healthy feedback)
    lv_gate = SafetyGate(enable_commands=True)
    t = _feed_sustained_voltage(lv_gate, 0.0, 10.2)
    lv_gate.update(t, last_feedback_time=t)
    lv_gate.trigger_estop('low voltage test')
    ok_lv, msg_lv = lv_gate.reset_estop('attempt under low voltage', now=t, last_feedback_time=t)
    assert ok_lv is False
    assert 'low_voltage' in msg_lv.lower()
    assert lv_gate.estop_latched is True
    assert lv_gate.mode == MODE_ESTOP

    # Recover voltage >= 10.7 V -> reset succeeds
    t = _feed_sustained_voltage(lv_gate, t + 0.1, 11.5)
    ok_lv_rec, _ = lv_gate.reset_estop('voltage recovered', now=t, last_feedback_time=t)
    assert ok_lv_rec is True
    assert lv_gate.estop_latched is False
    assert lv_gate.mode == MODE_IDLE

    # 3. Reject when feedback was established and subsequently timed out (> 0.5 s)
    fb_gate = SafetyGate(enable_commands=True, feedback_timeout=0.5)
    fb_gate.set_voltage(0.0, 12.0)
    fb_gate.update(1.0, last_feedback_time=1.0)
    fb_gate.trigger_estop('feedback lost')

    # Timed out via stored update state (now=1.6, last_feedback_time=1.0 -> 0.6 s > 0.5 s)
    fb_gate.update(1.6, last_feedback_time=1.0)
    ok_fb_stored, msg_fb = fb_gate.reset_estop('attempt while feedback timed out')
    assert ok_fb_stored is False
    assert 'feedback' in msg_fb.lower()
    assert fb_gate.estop_latched is True
    assert fb_gate.mode == MODE_ESTOP

    # Timed out via explicit args (1.51 - 1.0 = 0.51 s > 0.5 s)
    ok_fb_args, _ = fb_gate.reset_estop('explicit args', now=1.51, last_feedback_time=1.0)
    assert ok_fb_args is False
    assert fb_gate.estop_latched is True

    # Exact boundary (1.50 - 1.0 = 0.50 s, not > 0.5 s) is permitted
    ok_fb_edge, _ = fb_gate.reset_estop('boundary ok', now=1.50, last_feedback_time=1.0)
    assert ok_fb_edge is True
    assert fb_gate.estop_latched is False
    assert fb_gate.mode == MODE_IDLE


def test_ticket03_traceability_why_comments_and_package_hygiene():
    """AC4: Verify # Ref annotations, Why comments on reset_estop guard, no Avoid terms, no cross-pkg imports."""
    gate_src = SAFETY_GATE_PY.read_text(encoding='utf-8')
    assert '# Ref: docs/REFERENCE.md#HW-STEER' in gate_src
    assert '# Ref: docs/PHYSICAL_DEFECTS.md#PHY-11' in gate_src

    # Verify Why comments exist inside reset_estop guard
    reset_section = gate_src.split('def reset_estop(', 1)[1].split('def set_cmd(', 1)[0]
    assert reset_section.count('# Why:') >= 2

    glossary_text = (REPO_ROOT / 'GLOSSARY.md').read_text(encoding='utf-8')
    avoid_terms: list[str] = []
    for line in glossary_text.splitlines():
        if line.startswith('_Avoid_:'):
            terms = line.split(':', 1)[1].split(',')
            avoid_terms.extend(t.strip() for t in terms if t.strip())
    assert len(avoid_terms) > 0
    forbidden_import_re = re.compile(
        r'^\s*(?:import|from)\s+(?:cv_bridge|gradio|r550_lidar|r550_sim|r550_navigation|'
        r'r550_mission|r550_web|r550_vlm|r550_hsv|r550_fusion|r550_bringup)\b',
        re.MULTILINE,
    )

    for pkg_dir in (REPO_ROOT / 'src' / 'r550_base', REPO_ROOT / 'src' / 'r550_msgs'):
        for path in pkg_dir.rglob('*'):
            if not path.is_file() or '__pycache__' in path.parts:
                continue
            content = path.read_text(encoding='utf-8')
            for term in avoid_terms:
                assert term not in content, f'Glossary _Avoid_ term {term!r} found in {path}'
            if path.suffix == '.py':
                assert not forbidden_import_re.search(content), f'Forbidden import in {path}'


def test_reset_estop_with_now_alone_still_checks_stored_feedback_timeout():
    """Passing now=<timed_out> without last_feedback_time must still reject timed-out feedback."""
    gate = SafetyGate(enable_commands=True, feedback_timeout=0.5)
    gate.set_voltage(0.0, 12.0)
    gate.update(1.0, last_feedback_time=1.0)
    gate.trigger_estop('feedback lost')

    ok_timed_out, msg = gate.reset_estop('now only', now=1.51)
    assert ok_timed_out is False
    assert 'feedback' in msg.lower()
    assert gate.estop_latched is True
    assert gate.mode == MODE_ESTOP

    ok_boundary, _ = gate.reset_estop('now only boundary', now=1.50)
    assert ok_boundary is True
    assert gate.estop_latched is False
    assert gate.mode == MODE_IDLE
