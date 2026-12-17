"""Bottom-most highest-priority Safety Gate for R550 (pure logic, no rclpy/serial)."""

from __future__ import annotations

from dataclasses import dataclass
import math

MODE_IDLE = 'IDLE'
MODE_TELEOP = 'TELEOP'
MODE_AUTONOMOUS = 'AUTONOMOUS'
MODE_ESTOP = 'ESTOP'
VALID_MODES = frozenset({MODE_IDLE, MODE_TELEOP, MODE_AUTONOMOUS, MODE_ESTOP})

SOURCE_NONE = 'NONE'
SOURCE_TELEOP = 'TELEOP'
SOURCE_AUTONOMOUS = 'AUTONOMOUS'

BLOCK_NONE = 'NONE'
BLOCK_COMMANDS_DISABLED = 'COMMANDS_DISABLED'
BLOCK_IDLE_DISARMED = 'IDLE_DISARMED'
BLOCK_ESTOP = 'ESTOP'
BLOCK_HEARTBEAT_TIMEOUT = 'HEARTBEAT_TIMEOUT'
BLOCK_FEEDBACK_TIMEOUT = 'FEEDBACK_TIMEOUT'
BLOCK_LOW_VOLTAGE = 'LOW_VOLTAGE'
BLOCK_CMD_TIMEOUT = 'CMD_TIMEOUT'
BLOCK_NON_FINITE = 'NON_FINITE'

# Ref: docs/REFERENCE.md#HW-C30D (20 Hz control/feedback loop)
DEFAULT_COMMAND_RATE_HZ = 20.0
# Ref: docs/REFERENCE.md#HW-STEER (Safety Gate timeout & velocity/steering limits)
DEFAULT_CMD_TIMEOUT_SEC = 0.3
# Ref: docs/REFERENCE.md#HW-STEER (Safety Gate feedback timeout threshold)
DEFAULT_FEEDBACK_TIMEOUT_SEC = 0.5
DEFAULT_TELEOP_HEARTBEAT_TIMEOUT_SEC = 0.35
DEFAULT_AUTO_HEARTBEAT_TIMEOUT_SEC = 0.5
DEFAULT_MAX_VX_MPS = 0.3
DEFAULT_MAX_REVERSE_VX_MPS = 0.15
DEFAULT_MAX_WZ_RADPS = 1.0
DEFAULT_MAX_ACCEL_MPS2 = 0.5
# Ref: docs/REFERENCE.md#HW-STEER (minimum linear speed required before steering; no spot-turning)
DEFAULT_MIN_STEER_VX_MPS = 0.02
# Ref: docs/PHYSICAL_DEFECTS.md#PHY-06 (1201b firmware asymmetric Ackermann min turn radii)
DEFAULT_MIN_TURN_RADIUS_LEFT_M = 0.315
DEFAULT_MIN_TURN_RADIUS_RIGHT_M = 0.35
# Ref: docs/PHYSICAL_DEFECTS.md#PHY-11 (E351S 3S2P LPF low-voltage trip & 0.2 V hysteresis)
DEFAULT_MIN_BATTERY_VOLTAGE_V = 10.5
DEFAULT_BATTERY_HYSTERESIS_V = 0.2
DEFAULT_BATTERY_FILTER_TIME_SEC = 2.0


def clamp(value: float, low: float, high: float) -> float:
    """Clamp value to the inclusive interval [low, high]."""
    return max(low, min(high, value))


@dataclass(slots=True)
class _CommandSlot:
    time: float | None = None
    vx: float = 0.0
    wz: float = 0.0
    non_finite: bool = False


@dataclass(frozen=True, slots=True)
class SafetyDecision:
    """Output of one SafetyGate evaluation cycle."""

    vx: float
    wz: float
    mode: str
    active_source: str
    block_reason: str
    commands_enabled: bool
    authorized: bool
    estop_latched: bool
    low_voltage_tripped: bool
    battery_voltage_raw: float
    battery_voltage_filtered: float


class SafetyGate:
    """Bottom-most Safety Gate enforcing arbitration, timeouts, LPF low-voltage, and Ackermann limits."""

    def __init__(
        self,
        *,
        enable_commands: bool = False,
        cmd_timeout: float = DEFAULT_CMD_TIMEOUT_SEC,
        feedback_timeout: float = DEFAULT_FEEDBACK_TIMEOUT_SEC,
        teleop_heartbeat_timeout: float = DEFAULT_TELEOP_HEARTBEAT_TIMEOUT_SEC,
        auto_heartbeat_timeout: float = DEFAULT_AUTO_HEARTBEAT_TIMEOUT_SEC,
        max_vx: float = DEFAULT_MAX_VX_MPS,
        max_reverse_vx: float = DEFAULT_MAX_REVERSE_VX_MPS,
        max_wz: float = DEFAULT_MAX_WZ_RADPS,
        max_accel: float = DEFAULT_MAX_ACCEL_MPS2,
        min_steer_vx: float = DEFAULT_MIN_STEER_VX_MPS,
        min_turn_radius_left: float = DEFAULT_MIN_TURN_RADIUS_LEFT_M,
        min_turn_radius_right: float = DEFAULT_MIN_TURN_RADIUS_RIGHT_M,
        straight_trim: float = 0.0,
        min_battery_voltage: float = DEFAULT_MIN_BATTERY_VOLTAGE_V,
        battery_hysteresis: float = DEFAULT_BATTERY_HYSTERESIS_V,
        battery_filter_time: float = DEFAULT_BATTERY_FILTER_TIME_SEC,
    ) -> None:
        self._validate_params(
            cmd_timeout=cmd_timeout,
            feedback_timeout=feedback_timeout,
            teleop_heartbeat_timeout=teleop_heartbeat_timeout,
            auto_heartbeat_timeout=auto_heartbeat_timeout,
            max_vx=max_vx,
            max_reverse_vx=max_reverse_vx,
            max_wz=max_wz,
            max_accel=max_accel,
            min_steer_vx=min_steer_vx,
            min_turn_radius_left=min_turn_radius_left,
            min_turn_radius_right=min_turn_radius_right,
            battery_hysteresis=battery_hysteresis,
            battery_filter_time=battery_filter_time,
        )
        self.enable_commands = bool(enable_commands)
        self.cmd_timeout = float(cmd_timeout)
        self.feedback_timeout = float(feedback_timeout)
        self.teleop_heartbeat_timeout = float(teleop_heartbeat_timeout)
        self.auto_heartbeat_timeout = float(auto_heartbeat_timeout)
        self.max_vx = float(max_vx)
        self.max_reverse_vx = float(max_reverse_vx)
        self.max_wz = float(max_wz)
        self.max_accel = float(max_accel)
        self.min_steer_vx = float(min_steer_vx)
        self.min_turn_radius_left = float(min_turn_radius_left)
        self.min_turn_radius_right = float(min_turn_radius_right)
        self.straight_trim = float(straight_trim)
        self.min_battery_voltage = float(min_battery_voltage)
        self.battery_hysteresis = float(battery_hysteresis)
        self.battery_filter_time = float(battery_filter_time)

        self.mode = MODE_IDLE
        self.strict_hold = True
        self.heartbeat_time: float | None = None
        self.heartbeat_source = ''
        self.estop_latched = False
        self.estop_reason = ''

        self._cmds = {
            SOURCE_TELEOP: _CommandSlot(),
            SOURCE_AUTONOMOUS: _CommandSlot(),
        }
        self.rejected_cmds = 0

        self.battery_voltage_raw: float | None = None
        self.battery_voltage_filtered: float | None = None
        self.voltage_time: float | None = None
        self.low_voltage_tripped = False

        self.out_vx = 0.0
        self.out_wz = 0.0
        self.last_tick: float | None = None
        self._last_feedback_time: float | None = None
        initial_block = (
            BLOCK_COMMANDS_DISABLED if not self.enable_commands else BLOCK_IDLE_DISARMED
        )
        self.last_decision = self._build_decision(0.0, 0.0, SOURCE_NONE, initial_block, False)

    @staticmethod
    def _validate_params(**vals: float) -> None:
        positive = (
            'cmd_timeout',
            'feedback_timeout',
            'teleop_heartbeat_timeout',
            'auto_heartbeat_timeout',
            'max_accel',
            'min_turn_radius_left',
            'min_turn_radius_right',
        )
        non_negative = (
            'max_vx',
            'max_reverse_vx',
            'max_wz',
            'min_steer_vx',
            'battery_hysteresis',
            'battery_filter_time',
        )
        for name in positive:
            if not (math.isfinite(vals[name]) and vals[name] > 0.0):
                raise ValueError(f'{name} must be finite and > 0')
        for name in non_negative:
            if not (math.isfinite(vals[name]) and vals[name] >= 0.0):
                raise ValueError(f'{name} must be finite and >= 0')

    def update_limits(self, **kwargs: float | bool) -> None:
        """Validate and update tunable Safety Gate parameters at runtime."""
        merged = {
            'cmd_timeout': self.cmd_timeout,
            'feedback_timeout': self.feedback_timeout,
            'teleop_heartbeat_timeout': self.teleop_heartbeat_timeout,
            'auto_heartbeat_timeout': self.auto_heartbeat_timeout,
            'max_vx': self.max_vx,
            'max_reverse_vx': self.max_reverse_vx,
            'max_wz': self.max_wz,
            'max_accel': self.max_accel,
            'min_steer_vx': self.min_steer_vx,
            'min_turn_radius_left': self.min_turn_radius_left,
            'min_turn_radius_right': self.min_turn_radius_right,
            'battery_hysteresis': self.battery_hysteresis,
            'battery_filter_time': self.battery_filter_time,
        }
        for key, value in kwargs.items():
            if key in merged:
                merged[key] = float(value)
        self._validate_params(**merged)
        for key, value in kwargs.items():
            if key == 'enable_commands':
                self.enable_commands = bool(value)
            elif hasattr(self, key):
                setattr(self, key, float(value))
        self._recompute_battery_trip()

    def set_heartbeat(
        self, t: float, mode: str, *, strict_hold: bool = True, source: str = ''
    ) -> None:
        """Process a SafetyHeartbeat authorization message."""
        if mode not in VALID_MODES:
            return
        if mode == MODE_ESTOP:
            self.trigger_estop(reason=f'heartbeat ESTOP ({source})' if source else 'heartbeat ESTOP')
            return
        if self.estop_latched:
            return
        self.mode = mode
        self.strict_hold = bool(strict_hold)
        self.heartbeat_source = source
        self.heartbeat_time = t if mode in (MODE_TELEOP, MODE_AUTONOMOUS) else None

    def trigger_estop(self, reason: str = 'ESTOP') -> None:
        """Latch ESTOP immediately and zero outputs."""
        self.estop_latched = True
        self.estop_reason = reason
        self.mode = MODE_ESTOP
        self.out_vx = 0.0
        self.out_wz = 0.0

    def reset_estop(
        self,
        reason: str = '',
        *,
        now: float | None = None,
        last_feedback_time: float | None = None,
    ) -> tuple[bool, str]:
        """Clear latched ESTOP and return to safe IDLE state when hardware faults are clear."""
        # Why: clearing ESTOP while battery is still under the hysteresis threshold would
        # immediately re-expose the chassis to brownout/STM32 cutoff upon re-arming.
        if self.low_voltage_tripped:
            return False, 'cannot reset ESTOP while low_voltage_tripped is active'

        eval_now = self.last_tick if now is None else float(now)
        # Why: resolve last_feedback_time independently from now so passing now=<t>
        # alone still checks self._last_feedback_time for feedback timeout.
        eval_fb = (
            self._last_feedback_time
            if last_feedback_time is None
            else float(last_feedback_time)
        )
        # Why: if feedback was previously established and then lost, hardware may be
        # disconnected or hung; allow cold-start reset before first feedback (eval_fb is None),
        # but block reset once an established feedback link has timed out.
        if (
            eval_fb is not None
            and eval_now is not None
            and (eval_now - eval_fb) > self.feedback_timeout
        ):
            return False, 'cannot reset ESTOP while feedback is timed out'

        was_latched = self.estop_latched
        self.estop_latched = False
        self.estop_reason = ''
        self.mode = MODE_IDLE
        self.heartbeat_time = None
        self.out_vx = 0.0
        self.out_wz = 0.0
        msg = (
            f'ESTOP reset ({reason}); mode set to IDLE'
            if reason
            else 'ESTOP reset; mode set to IDLE'
        )
        if not was_latched:
            msg = 'ESTOP not latched; mode is IDLE'
        return True, msg

    def set_cmd(self, source: str, t: float, vx: float, wz: float) -> bool:
        """Store latest velocity command for TELEOP or AUTONOMOUS source."""
        if source not in self._cmds:
            raise ValueError(f'invalid command source: {source!r}')
        slot = self._cmds[source]
        if not (math.isfinite(vx) and math.isfinite(wz)):
            self.rejected_cmds += 1
            slot.time = t
            slot.vx = 0.0
            slot.wz = 0.0
            slot.non_finite = True
            return False
        slot.time = t
        slot.vx = float(vx)
        slot.wz = float(wz)
        slot.non_finite = False
        return True

    def set_voltage(self, t: float, volts: float) -> None:
        """Feed raw battery voltage sample through 1st-order LPF + hysteresis."""
        if not math.isfinite(volts):
            return
        self.battery_voltage_raw = float(volts)
        if self.battery_voltage_filtered is None or self.battery_filter_time <= 0.0:
            self.battery_voltage_filtered = float(volts)
        else:
            dt = 0.0 if self.voltage_time is None else max(0.0, t - self.voltage_time)
            alpha = min(1.0, dt / self.battery_filter_time)
            self.battery_voltage_filtered += alpha * (volts - self.battery_voltage_filtered)
        self.voltage_time = t
        self._recompute_battery_trip()

    def _recompute_battery_trip(self) -> None:
        if self.battery_voltage_filtered is None:
            return
        if self.battery_voltage_filtered < self.min_battery_voltage:
            self.low_voltage_tripped = True
        elif self.battery_voltage_filtered >= self.min_battery_voltage + self.battery_hysteresis:
            self.low_voltage_tripped = False

    def update(self, now: float, last_feedback_time: float | None) -> SafetyDecision:
        """Evaluate Safety Gate rules in strict priority order and return clamped (vx, wz)."""
        dt = 0.0 if self.last_tick is None else max(0.0, now - self.last_tick)
        self.last_tick = now
        self._last_feedback_time = last_feedback_time

        active_source, block_reason, authorized = self._evaluate_safety(now, last_feedback_time)
        if block_reason != BLOCK_NONE:
            self.out_vx = 0.0
            self.out_wz = 0.0
        else:
            slot = self._cmds[active_source]
            self._apply_ackermann_motion(slot.vx, slot.wz, dt)

        decision = self._build_decision(
            self.out_vx, self.out_wz, active_source, block_reason, authorized
        )
        self.last_decision = decision
        return decision

    def _evaluate_safety(
        self, now: float, last_feedback_time: float | None
    ) -> tuple[str, str, bool]:
        if self.estop_latched:
            return SOURCE_NONE, BLOCK_ESTOP, False
        if not self.enable_commands:
            return SOURCE_NONE, BLOCK_COMMANDS_DISABLED, False
        if self.mode == MODE_IDLE or self.heartbeat_time is None:
            return SOURCE_NONE, BLOCK_IDLE_DISARMED, False

        hb_timeout = (
            self.teleop_heartbeat_timeout
            if (self.mode == MODE_TELEOP or self.strict_hold)
            else self.auto_heartbeat_timeout
        )
        if now - self.heartbeat_time > hb_timeout:
            return SOURCE_NONE, BLOCK_HEARTBEAT_TIMEOUT, False

        active_source = self.mode  # TELEOP or AUTONOMOUS

        if last_feedback_time is None or now - last_feedback_time > self.feedback_timeout:
            return active_source, BLOCK_FEEDBACK_TIMEOUT, True

        if self.battery_voltage_filtered is None or self.low_voltage_tripped:
            return active_source, BLOCK_LOW_VOLTAGE, True

        slot = self._cmds[active_source]
        if slot.time is None or now - slot.time > self.cmd_timeout:
            return active_source, BLOCK_CMD_TIMEOUT, True
        if slot.non_finite:
            return active_source, BLOCK_NON_FINITE, True

        return active_source, BLOCK_NONE, True

    def _apply_ackermann_motion(self, cmd_vx: float, cmd_wz: float, dt: float) -> None:
        target_vx = clamp(cmd_vx, -self.max_reverse_vx, self.max_vx)
        step = self.max_accel * dt
        self.out_vx = clamp(target_vx, self.out_vx - step, self.out_vx + step)

        if abs(cmd_vx) < self.min_steer_vx or abs(self.out_vx) < self.min_steer_vx:
            self.out_wz = 0.0
            return

        curvature = (cmd_wz / cmd_vx) + self.straight_trim
        k_min = -1.0 / self.min_turn_radius_right
        k_max = 1.0 / self.min_turn_radius_left
        curvature = clamp(curvature, k_min, k_max)
        self.out_wz = clamp(curvature * self.out_vx, -self.max_wz, self.max_wz)

    def _build_decision(
        self,
        vx: float,
        wz: float,
        active_source: str,
        block_reason: str,
        authorized: bool,
    ) -> SafetyDecision:
        raw_v = math.nan if self.battery_voltage_raw is None else self.battery_voltage_raw
        filt_v = (
            math.nan if self.battery_voltage_filtered is None else self.battery_voltage_filtered
        )
        return SafetyDecision(
            vx=vx,
            wz=wz,
            mode=self.mode,
            active_source=active_source,
            block_reason=block_reason,
            commands_enabled=self.enable_commands,
            authorized=authorized,
            estop_latched=self.estop_latched,
            low_voltage_tripped=self.low_voltage_tripped,
            battery_voltage_raw=raw_v,
            battery_voltage_filtered=filt_v,
        )
