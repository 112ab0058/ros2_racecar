"""Pure-Python L4 Mission State Machine (zero rclpy dependency)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from .rolling_goal import (
    PINK_CLUSTER_RADIUS_M,
    RESOLVED_DIRECTIONS,
    VALID_DIRECTIONS,
    VISUAL_GREEN_LEFT,
    VISUAL_NONE,
    VISUAL_PARK_PINK,
    VISUAL_RED_RIGHT,
    OccupancyGridSnapshot,
    PinkCluster,
    PinkPocket,
    Pose2D,
    RollingGoal,
    VisualTarget,
    compute_corner_reverse_pose,
    compute_pink_parking_goal,
    compute_rolling_goal,
    detect_open_direction,
    forward_clearance_m,
    select_pink_pocket,
    wrap_angle,
)

OUTER_IDLE = 'IDLE'
OUTER_TELEOP = 'TELEOP'
OUTER_AUTONOMOUS = 'AUTONOMOUS'
OUTER_ESTOP = 'ESTOP'
VALID_OUTER_MODES = frozenset({OUTER_IDLE, OUTER_TELEOP, OUTER_AUTONOMOUS, OUTER_ESTOP})

INNER_NONE = 'NONE'
INNER_START_INIT = 'START_INIT'
INNER_CRUISE_LAP = 'CRUISE_LAP'
INNER_PASS_RED_RIGHT = 'PASS_RED_RIGHT'
INNER_PASS_GREEN_LEFT = 'PASS_GREEN_LEFT'
INNER_PARK_PINK = 'PARK_PINK'
INNER_CORNER_MANEUVER = 'CORNER_MANEUVER'
INNER_FINISH_STOP = 'FINISH_STOP'

# Ref: docs/REFERENCE.md#HW-STEER (min turn radius 0.315-0.36 m: <0.40 m forward clearance blocks single-arc turn)
# Ref: docs/adr/0005-reeds-shepp-and-known-free-corner-reverse-maneuver.md (corner reverse trigger & attempt budget)
# Ref: docs/PHYSICAL_DEFECTS.md#PHY-02 (known-free corner reverse maneuver parameters)
CORNER_TIGHT_FORWARD_CLEARANCE_M = 0.40
CORNER_SHARP_TURN_RAD = 0.65
CORNER_SHORT_STALL_SEC = 2.0
CORNER_REACH_TOLERANCE_M = 0.08
DEFAULT_MAX_CORNER_MANEUVERS = 3
DEFAULT_CORNER_FORWARD_CLEARANCE_M = CORNER_TIGHT_FORWARD_CLEARANCE_M
DEFAULT_CORNER_SHARP_TURN_RAD = CORNER_SHARP_TURN_RAD
DEFAULT_CORNER_SHORT_STALL_SEC = CORNER_SHORT_STALL_SEC

NAV_IDLE = 'IDLE'
NAV_ACTIVE = 'ACTIVE'
NAV_SUCCEEDED = 'SUCCEEDED'
NAV_ABORTED = 'ABORTED'
NAV_CANCELED = 'CANCELED'

FATAL_SAFETY_REASONS = frozenset(
    {'ESTOP', 'LOW_VOLTAGE', 'FEEDBACK_TIMEOUT', 'NON_FINITE'}
)


@dataclass(frozen=True, slots=True)
class SafetySnapshot:
    """Latest Safety Gate status snapshot."""

    mode: str
    block_reason: str
    authorized: bool
    estop_latched: bool
    low_voltage_tripped: bool


@dataclass(frozen=True, slots=True)
class DetectionItem:
    """Single color detection decoupled from ROS r550_msgs/ColorDetection."""

    color: str  # RED | GREEN | PINK
    area: float
    azimuth_rad: float
    has_3d_point: bool = False
    map_x: float = 0.0
    map_y: float = 0.0


@dataclass(frozen=True, slots=True)
class StepOutput:
    """Outputs emitted by one MissionStateMachine step."""

    outer_mode: str
    inner_state: str
    direction: str
    completed_laps: int
    target_laps: int
    stop_reason: str
    safety_authorized: bool
    visual_events_enabled: bool
    request_reset_and_clear: bool
    goal_to_send: RollingGoal | None
    cancel_nav_goal: bool


class MissionStateMachine:
    """Deterministic L4 Mission State Machine for autonomous lap racing and visual hooks."""

    def __init__(
        self,
        *,
        lookahead_dist_m: float = 0.70,
        wall_margin_m: float = 0.20,
        goal_refresh_dist_m: float = 0.45,
        goal_shift_threshold_m: float = 0.25,
        goal_min_update_period_s: float = 0.35,
        start_gate_radius_m: float = 0.40,
        start_exit_radius_m: float = 0.50,
        min_lap_distance_m: float = 2.4,
        min_lap_angle_rad: float = 4.5,
        finish_tolerance_m: float = 0.15,
        visual_clear_timeout_s: float = 1.2,
        visual_lateral_shift_m: float = 0.13,
        min_visual_area: float = 0.0,
        nav_stall_timeout_sec: float = 8.0,
        max_consecutive_nav_aborts: int = 8,
        nav_abort_retry_delay_s: float = 0.75,
        max_corner_maneuvers: int = DEFAULT_MAX_CORNER_MANEUVERS,
        corner_forward_clearance_m: float = CORNER_TIGHT_FORWARD_CLEARANCE_M,
        corner_sharp_turn_rad: float = CORNER_SHARP_TURN_RAD,
        corner_short_stall_sec: float = CORNER_SHORT_STALL_SEC,
        corner_reach_tolerance_m: float = CORNER_REACH_TOLERANCE_M,
    ) -> None:
        self.lookahead_dist_m = float(lookahead_dist_m)
        self.wall_margin_m = float(wall_margin_m)
        self.goal_refresh_dist_m = float(goal_refresh_dist_m)
        self.goal_shift_threshold_m = float(goal_shift_threshold_m)
        self.goal_min_update_period_s = float(goal_min_update_period_s)
        self.start_gate_radius_m = float(start_gate_radius_m)
        self.start_exit_radius_m = float(start_exit_radius_m)
        self.min_lap_distance_m = float(min_lap_distance_m)
        self.min_lap_angle_rad = float(min_lap_angle_rad)
        self.finish_tolerance_m = float(finish_tolerance_m)
        self.visual_clear_timeout_s = float(visual_clear_timeout_s)
        self.visual_lateral_shift_m = float(visual_lateral_shift_m)
        self.min_visual_area = float(min_visual_area)
        self.nav_stall_timeout_sec = float(nav_stall_timeout_sec)
        self.max_consecutive_nav_aborts = max(1, int(max_consecutive_nav_aborts))
        self.nav_abort_retry_delay_s = max(0.0, float(nav_abort_retry_delay_s))
        self.max_corner_maneuvers = max(1, int(max_corner_maneuvers))
        self.corner_forward_clearance_m = float(corner_forward_clearance_m)
        self.corner_sharp_turn_rad = float(corner_sharp_turn_rad)
        self.corner_short_stall_sec = float(corner_short_stall_sec)
        self.corner_reach_tolerance_m = float(corner_reach_tolerance_m)

        self.outer_mode = OUTER_IDLE
        self.inner_state = INNER_NONE
        self.requested_direction = 'auto'
        self.resolved_direction = 'auto'
        self.target_laps = 0
        self.completed_laps = 0
        self.stop_reason = ''
        self.visual_events_enabled = False
        self.safety_authorized = False

        self.start_gate: Pose2D | None = None
        self._prev_pose: Pose2D | None = None
        self._lap_distance_m = 0.0
        self._lap_yaw_rad = 0.0
        self._left_start_gate = False

        self._reset_requested = False
        self._pending_cancel = False
        self._active_goal: RollingGoal | None = None
        self._last_goal_sent_time: float | None = None

        self._visual_target: VisualTarget | None = None
        self._visual_last_seen: float | None = None
        self._pink_clusters: list[PinkCluster] = []
        self._pink_pocket: PinkPocket | None = None
        self._await_safety_autonomous = False

        self._last_progress_pose: Pose2D | None = None
        self._last_progress_time: float | None = None
        self._consecutive_nav_aborts = 0
        self._abort_retry_at: float | None = None
        self._corner_attempts = 0
        self._corner_prev_inner_state: str | None = None
        self._corner_goal: RollingGoal | None = None
        self._corner_entry_pose: Pose2D | None = None

    def update_config(
        self,
        *,
        target_laps: int | None = None,
        direction: str | None = None,
        lookahead_dist_m: float | None = None,
        wall_margin_m: float | None = None,
        visual_events_enabled: bool | None = None,
        max_consecutive_nav_aborts: int | None = None,
        max_corner_maneuvers: int | None = None,
    ) -> None:
        """Update tunable mission parameters from ROS Parameter Service."""
        if target_laps is not None:
            self.target_laps = max(0, int(target_laps))
        if direction is not None:
            norm = direction.strip().lower()
            if norm not in VALID_DIRECTIONS:
                raise ValueError(f'Invalid direction {direction!r}')
            self.requested_direction = norm
            if norm in RESOLVED_DIRECTIONS:
                self.resolved_direction = norm
        if lookahead_dist_m is not None and lookahead_dist_m > 0.1:
            self.lookahead_dist_m = float(lookahead_dist_m)
        if wall_margin_m is not None and wall_margin_m >= 0.05:
            self.wall_margin_m = float(wall_margin_m)
        if visual_events_enabled is not None:
            self.visual_events_enabled = bool(visual_events_enabled)
        if max_consecutive_nav_aborts is not None and int(max_consecutive_nav_aborts) >= 1:
            self.max_consecutive_nav_aborts = int(max_consecutive_nav_aborts)
        if (
            max_corner_maneuvers is not None
            and isinstance(max_corner_maneuvers, int)
            and not isinstance(max_corner_maneuvers, bool)
            and max_corner_maneuvers >= 1
        ):
            self.max_corner_maneuvers = int(max_corner_maneuvers)

    def set_mode(
        self,
        mode: str,
        *,
        target_laps: int | None = None,
        direction: str | None = None,
        visual_events_enabled: bool | None = None,
        safety: SafetySnapshot | None = None,
    ) -> tuple[bool, str]:
        """Handle /mission/set_mode request."""
        norm_mode = mode.strip().upper()
        if norm_mode not in VALID_OUTER_MODES:
            return False, f'Invalid mode: {mode!r}'

        if direction is not None:
            norm_dir = direction.strip().lower()
            if norm_dir not in VALID_DIRECTIONS:
                return False, f'Invalid direction: {direction!r}'
        else:
            norm_dir = self.requested_direction

        if norm_mode == OUTER_ESTOP:
            self._latch_estop('OPERATOR_ESTOP')
            return True, 'ESTOP latched'

        if self.outer_mode == OUTER_ESTOP:
            return False, 'ESTOP latched; call reset_estop first'

        if norm_mode == OUTER_IDLE:
            if self.outer_mode == OUTER_AUTONOMOUS:
                self._pending_cancel = True
            self.outer_mode = OUTER_IDLE
            self.inner_state = INNER_NONE
            self.stop_reason = 'OPERATOR_STOP' if self.stop_reason == '' else self.stop_reason
            self._clear_run_state()
            return True, 'Mode set to IDLE'

        if norm_mode == OUTER_TELEOP:
            if self.outer_mode == OUTER_AUTONOMOUS:
                self._pending_cancel = True
            self.outer_mode = OUTER_TELEOP
            self.inner_state = INNER_NONE
            self.stop_reason = ''
            self._clear_run_state()
            return True, 'Mode set to TELEOP'

        # OUTER_AUTONOMOUS
        if safety is not None and self._safety_fault_reason(safety) is not None:
            reason = self._safety_fault_reason(safety) or 'ESTOP'
            self._latch_estop(reason)
            return False, f'Cannot start AUTONOMOUS during safety fault: {reason}'

        was_teleop = self.outer_mode == OUTER_TELEOP
        self.outer_mode = OUTER_AUTONOMOUS
        self.inner_state = INNER_START_INIT
        # Only an arm request issued while TELEOP can race a stale TELEOP
        # SafetyStatus from the previous session; IDLE arms trust safety at once.
        self._await_safety_autonomous = was_teleop
        if target_laps is not None:
            self.target_laps = max(0, int(target_laps))
        self.requested_direction = norm_dir
        self.resolved_direction = norm_dir
        if visual_events_enabled is not None:
            self.visual_events_enabled = bool(visual_events_enabled)

        self.completed_laps = 0
        self.stop_reason = ''
        self.start_gate = None
        self._prev_pose = None
        self._lap_distance_m = 0.0
        self._lap_yaw_rad = 0.0
        self._left_start_gate = False
        self._reset_requested = False
        self._pending_cancel = False
        self._clear_run_state()
        self._last_progress_pose = None
        self._last_progress_time = None
        return True, 'Mode set to AUTONOMOUS (START_INIT)'

    def reset_estop(self, safety: SafetySnapshot | None = None) -> tuple[bool, str]:
        """Clear latched ESTOP only when safety hardware faults have cleared."""
        if safety is not None:
            fault = self._safety_fault_reason(safety)
            if fault is not None:
                if safety.estop_latched or safety.mode == OUTER_ESTOP:
                    return (
                        False,
                        'Safety Gate ESTOP still latched; reset /safety/reset_estop first',
                    )
                return (
                    False,
                    f'{fault} still active; reset refused until hardware safety fault clears',
                )
        was_estop = self.outer_mode == OUTER_ESTOP
        self.outer_mode = OUTER_IDLE
        self.inner_state = INNER_NONE
        self.stop_reason = ''
        self._pending_cancel = False
        self._clear_run_state()
        self._await_safety_autonomous = False
        return True, 'Mission ESTOP cleared; mode is IDLE' if was_estop else 'Mode is IDLE'

    def step(
        self,
        now: float,
        *,
        grid: OccupancyGridSnapshot | None,
        pose: Pose2D | None,
        safety: SafetySnapshot | None,
        detections: Sequence[DetectionItem],
        nav_state: str,
        reset_done: bool,
    ) -> StepOutput:
        """Advance state machine by one evaluation cycle."""
        self.safety_authorized = bool(safety.authorized) if safety is not None else False
        cancel_goal = self._pending_cancel
        self._pending_cancel = False

        if safety is not None and (safety.estop_latched or safety.mode == OUTER_ESTOP):
            if self.outer_mode != OUTER_ESTOP:
                cancel_goal = cancel_goal or (self.outer_mode == OUTER_AUTONOMOUS)
                self._latch_estop(safety.block_reason or 'ESTOP')
            return self._output(cancel_nav_goal=cancel_goal)

        # L1 manual takeover must immediately leave AUTONOMOUS (and cancel Nav2) so
        # background stall detection can never latch ESTOP while the operator drives.
        if safety is not None and self.outer_mode != OUTER_ESTOP:
            if safety.mode == OUTER_TELEOP:
                # Arm handshake: the first SafetyStatus after arming may still reflect
                # the previous TELEOP session until L1 publishes AUTONOMOUS.
                stale_arm_snapshot = (
                    self.outer_mode == OUTER_AUTONOMOUS and self._await_safety_autonomous
                )
                self._await_safety_autonomous = False
                if not stale_arm_snapshot:
                    if self.outer_mode == OUTER_AUTONOMOUS:
                        cancel_goal = True
                    self.outer_mode = OUTER_TELEOP
                    self.inner_state = INNER_NONE
                    self.stop_reason = ''
                    self._clear_run_state()
                    return self._output(cancel_nav_goal=cancel_goal)
            else:
                self._await_safety_autonomous = False
                if safety.mode == OUTER_IDLE and self.outer_mode == OUTER_TELEOP:
                    self.outer_mode = OUTER_IDLE
                    self.inner_state = INNER_NONE
                    self.stop_reason = ''
                    self._clear_run_state()
                    return self._output(cancel_nav_goal=cancel_goal)

        if self.outer_mode != OUTER_AUTONOMOUS:
            return self._output(cancel_nav_goal=cancel_goal)

        # Safety fault during AUTONOMOUS
        if safety is not None:
            fault = self._safety_fault_reason(safety)
            if fault is not None:
                self._latch_estop(fault)
                return self._output(cancel_nav_goal=True)

        # START_INIT: reset map/costmap once, wait for map + pose, resolve direction
        if self.inner_state == INNER_START_INIT:
            req_reset = False
            if not self._reset_requested:
                self._reset_requested = True
                req_reset = True
            if not reset_done or grid is None or pose is None:
                return self._output(request_reset_and_clear=req_reset, cancel_nav_goal=cancel_goal)

            self.resolved_direction = detect_open_direction(
                grid, pose, requested=self.requested_direction
            )
            self.start_gate = pose
            self._prev_pose = pose
            self._last_progress_pose = pose
            self._last_progress_time = now
            self.inner_state = INNER_CRUISE_LAP
            goal = self._compute_goal(grid, pose, None)
            if goal is not None:
                self._active_goal = goal
                self._last_goal_sent_time = now
            return self._output(
                request_reset_and_clear=req_reset,
                goal_to_send=goal,
                cancel_nav_goal=cancel_goal,
            )

        # Active navigation fault checks (abort / stall)
        if nav_state == NAV_SUCCEEDED:
            self._consecutive_nav_aborts = 0
            self._abort_retry_at = None

        if self.inner_state == INNER_FINISH_STOP and nav_state == NAV_ABORTED:
            self._complete_mission()
            return self._output(cancel_nav_goal=True)

        # CORNER_MANEUVER: reverse to known-free staging pose, then restore previous inner_state
        if self.inner_state == INNER_CORNER_MANEUVER:
            if pose is not None and (
                nav_state == NAV_SUCCEEDED
                or (
                    self._corner_goal is not None
                    and math.hypot(pose.x - self._corner_goal.x, pose.y - self._corner_goal.y)
                    <= self.corner_reach_tolerance_m
                )
            ):
                restored = self._corner_prev_inner_state or INNER_CRUISE_LAP
                self.inner_state = restored
                self._corner_prev_inner_state = None
                self._corner_goal = None
                self._active_goal = None
                self._consecutive_nav_aborts = 0
                self._abort_retry_at = None
                self._last_progress_pose = pose
                self._last_progress_time = now
                if grid is not None:
                    goal = self._maybe_refresh_goal(now, grid, pose, NAV_IDLE, force=True)
                    return self._output(goal_to_send=goal, cancel_nav_goal=cancel_goal)
                return self._output(cancel_nav_goal=cancel_goal)

            if pose is not None and self._is_nav_stalled(now, pose, nav_state=nav_state):
                self._latch_estop('CORNER_TRAPPED')
                return self._output(cancel_nav_goal=True)

            if nav_state == NAV_ABORTED:
                if self._abort_retry_at is not None and now < self._abort_retry_at:
                    return self._output(cancel_nav_goal=cancel_goal)
                self._consecutive_nav_aborts += 1
                if self._consecutive_nav_aborts >= self.max_consecutive_nav_aborts:
                    self._latch_estop('CORNER_TRAPPED')
                    return self._output(cancel_nav_goal=True)
                self._abort_retry_at = (
                    now + self.nav_abort_retry_delay_s
                    if self.nav_abort_retry_delay_s > 0.0
                    else None
                )
                if self._corner_goal is not None:
                    self._active_goal = self._corner_goal
                    self._last_goal_sent_time = now
                    return self._output(goal_to_send=self._corner_goal, cancel_nav_goal=cancel_goal)
            return self._output(cancel_nav_goal=cancel_goal)

        # Reset corner maneuver counter once robot has clearly driven away from the corner
        if (
            pose is not None
            and self._corner_entry_pose is not None
            and math.hypot(pose.x - self._corner_entry_pose.x, pose.y - self._corner_entry_pose.y)
            >= 0.60
        ):
            self._corner_attempts = 0
            self._corner_entry_pose = None

        # Trigger CORNER_MANEUVER on tight forward clearance + sharp turn & [NAV_ABORTED or short stall]
        if (
            pose is not None
            and grid is not None
            and self.inner_state
            in (INNER_CRUISE_LAP, INNER_PASS_RED_RIGHT, INNER_PASS_GREEN_LEFT, INNER_PARK_PINK)
            and (
                nav_state == NAV_ABORTED
                or self._is_short_stalled(now, pose, nav_state=nav_state)
            )
            and self._is_tight_corner(grid, pose)
        ):
            self._corner_attempts += 1
            self._corner_entry_pose = pose
            turn_sign = self._infer_corner_turn_sign(grid, pose)
            rear_goal = compute_corner_reverse_pose(grid, pose, turn_sign=turn_sign)
            if self._corner_attempts > self.max_corner_maneuvers or rear_goal is None:
                self._latch_estop('CORNER_TRAPPED')
                return self._output(cancel_nav_goal=True)
            self._corner_prev_inner_state = self.inner_state
            self.inner_state = INNER_CORNER_MANEUVER
            self._corner_goal = rear_goal
            self._active_goal = rear_goal
            self._last_goal_sent_time = now
            self._consecutive_nav_aborts = 0
            self._abort_retry_at = None
            self._last_progress_pose = pose
            self._last_progress_time = now
            return self._output(goal_to_send=rear_goal, cancel_nav_goal=False)

        if pose is not None and self._is_nav_stalled(now, pose, nav_state=nav_state):
            self._latch_estop('NAV_STALL')
            return self._output(cancel_nav_goal=True)

        force_goal = False
        if nav_state == NAV_ABORTED:
            if self._abort_retry_at is not None and now < self._abort_retry_at:
                return self._output(cancel_nav_goal=cancel_goal)
            self._consecutive_nav_aborts += 1
            if self._consecutive_nav_aborts >= self.max_consecutive_nav_aborts:
                self._latch_estop('NAV_ABORT')
                return self._output(cancel_nav_goal=True)
            self._abort_retry_at = (
                now + self.nav_abort_retry_delay_s if self.nav_abort_retry_delay_s > 0.0 else None
            )
            force_goal = True

        if pose is None or grid is None:
            return self._output(cancel_nav_goal=cancel_goal)

        # Accumulate and deduplicate 3D PINK divider landmarks across laps during racing/parking.
        if self.visual_events_enabled and self.inner_state in (
            INNER_CRUISE_LAP,
            INNER_PASS_RED_RIGHT,
            INNER_PASS_GREEN_LEFT,
            INNER_PARK_PINK,
        ):
            self._record_pink_detections(detections)

        # FINISH_STOP: converge to start gate and finish cleanly
        if self.inner_state == INNER_FINISH_STOP:
            if self.start_gate is not None:
                dist_gate = math.hypot(pose.x - self.start_gate.x, pose.y - self.start_gate.y)
                if (
                    dist_gate <= self.finish_tolerance_m
                    or nav_state == NAV_SUCCEEDED
                    or not self._is_gate_ahead_reachable(pose, self.start_gate)
                ):
                    self._complete_mission()
                    return self._output(cancel_nav_goal=True)
                if force_goal:
                    finish_goal = RollingGoal(
                        x=self.start_gate.x,
                        y=self.start_gate.y,
                        yaw=self.start_gate.yaw,
                        clearance_m=0.25,
                        path_length_m=dist_gate,
                    )
                    self._active_goal = finish_goal
                    self._last_goal_sent_time = now
                    return self._output(goal_to_send=finish_goal, cancel_nav_goal=cancel_goal)
            return self._output(cancel_nav_goal=cancel_goal)

        # PARK_PINK: dock inside selected pink pocket and complete mission in-place
        if self.inner_state == INNER_PARK_PINK:
            if nav_state == NAV_SUCCEEDED or (
                self._active_goal is not None
                and math.hypot(pose.x - self._active_goal.x, pose.y - self._active_goal.y)
                <= self.finish_tolerance_m
            ):
                # Why: Ticket 09 completes the mission directly inside the pocket instead of
                # driving back to start_gate after parking.
                self._complete_mission()
                return self._output(cancel_nav_goal=True)
            goal = self._refresh_pink_parking_goal(now, grid, pose, nav_state, force=force_goal)
            return self._output(goal_to_send=goal, cancel_nav_goal=cancel_goal)

        # Lap progress tracking during CRUISE_LAP / PASS_RED_RIGHT / PASS_GREEN_LEFT
        if self._update_lap_progress(pose):
            if self.target_laps > 0 and self.completed_laps >= self.target_laps:
                if self.visual_events_enabled:
                    pink = self._select_detection(detections, frozenset({'PINK'}))
                    if self._pink_clusters or pink is not None:
                        self.inner_state = INNER_PARK_PINK
                        if self._pink_clusters:
                            nearest = min(
                                self._pink_clusters,
                                key=lambda c: math.hypot(c.x - pose.x, c.y - pose.y),
                            )
                            self._visual_target = VisualTarget(
                                mode=VISUAL_PARK_PINK,
                                has_3d_point=True,
                                map_x=nearest.x,
                                map_y=nearest.y,
                                lateral_shift_m=self.visual_lateral_shift_m,
                            )
                        elif pink is not None:
                            self._visual_target = VisualTarget(
                                mode=VISUAL_PARK_PINK,
                                azimuth_rad=pink.azimuth_rad,
                                has_3d_point=pink.has_3d_point,
                                map_x=pink.map_x,
                                map_y=pink.map_y,
                                lateral_shift_m=self.visual_lateral_shift_m,
                            )
                        self._visual_last_seen = now
                        goal = self._refresh_pink_parking_goal(
                            now, grid, pose, nav_state, force=True
                        )
                        return self._output(goal_to_send=goal, cancel_nav_goal=cancel_goal)
                self.inner_state = INNER_FINISH_STOP
                self._visual_target = None
                gate = self.start_gate or pose
                dist_gate = math.hypot(pose.x - gate.x, pose.y - gate.y)
                if (
                    dist_gate <= self.finish_tolerance_m
                    or not self._is_gate_ahead_reachable(pose, gate)
                ):
                    self._complete_mission()
                    return self._output(cancel_nav_goal=True)
                finish_goal = RollingGoal(
                    x=gate.x,
                    y=gate.y,
                    yaw=gate.yaw,
                    clearance_m=0.25,
                    path_length_m=dist_gate,
                )
                self._active_goal = finish_goal
                self._last_goal_sent_time = now
                return self._output(goal_to_send=finish_goal, cancel_nav_goal=cancel_goal)

        # Visual event hook evaluation
        visual_changed = self._update_visual_state(now, detections)
        if self.inner_state == INNER_PARK_PINK:
            goal = self._maybe_refresh_goal(now, grid, pose, nav_state, force=True)
            return self._output(goal_to_send=goal, cancel_nav_goal=cancel_goal)

        goal = self._maybe_refresh_goal(now, grid, pose, nav_state, force=visual_changed or force_goal)
        return self._output(goal_to_send=goal, cancel_nav_goal=cancel_goal)

    def _safety_fault_reason(self, safety: SafetySnapshot) -> str | None:
        if safety.estop_latched or safety.mode == OUTER_ESTOP:
            return safety.block_reason or 'ESTOP'
        if safety.low_voltage_tripped:
            return 'LOW_VOLTAGE'
        if safety.block_reason in FATAL_SAFETY_REASONS:
            return safety.block_reason
        return None

    def _clear_run_state(self) -> None:
        """Drop navigation and visual run state shared by stop, takeover, and completion."""
        self._active_goal = None
        self._last_goal_sent_time = None
        self._visual_target = None
        self._visual_last_seen = None
        self._pink_clusters.clear()
        self._pink_pocket = None
        self._consecutive_nav_aborts = 0
        self._abort_retry_at = None
        self._corner_attempts = 0
        self._corner_prev_inner_state = None
        self._corner_goal = None
        self._corner_entry_pose = None

    def _latch_estop(self, reason: str) -> None:
        self.outer_mode = OUTER_ESTOP
        self.inner_state = INNER_NONE
        self.stop_reason = reason
        self._clear_run_state()

    def _complete_mission(self) -> None:
        self.outer_mode = OUTER_IDLE
        self.inner_state = INNER_NONE
        self.stop_reason = 'COMPLETED'
        self._clear_run_state()

    @staticmethod
    def _is_gate_ahead_reachable(pose: Pose2D, gate: Pose2D) -> bool:
        """Return True if start gate lies forward within an Ackermann approach cone."""
        dx = gate.x - pose.x
        dy = gate.y - pose.y
        cos_y = math.cos(pose.yaw)
        sin_y = math.sin(pose.yaw)
        fwd = dx * cos_y + dy * sin_y
        lat = -dx * sin_y + dy * cos_y
        heading_err = abs(wrap_angle(gate.yaw - pose.yaw))
        return 0.15 <= fwd <= 0.55 and abs(lat) <= 0.18 and heading_err <= 0.50

    def _is_nav_stalled(self, now: float, pose: Pose2D, *, nav_state: str = NAV_ACTIVE) -> bool:
        if self._last_progress_pose is None or self._last_progress_time is None:
            self._last_progress_pose = pose
            self._last_progress_time = now
            return False
        moved = math.hypot(
            pose.x - self._last_progress_pose.x, pose.y - self._last_progress_pose.y
        )
        turned = abs(wrap_angle(pose.yaw - self._last_progress_pose.yaw))
        if moved >= 0.03 or turned >= 0.05:
            self._last_progress_pose = pose
            self._last_progress_time = now
            if nav_state == NAV_ACTIVE:
                self._consecutive_nav_aborts = 0
                self._abort_retry_at = None
            return False
        if self._active_goal is None:
            return False
        return (now - self._last_progress_time) > self.nav_stall_timeout_sec

    def _is_short_stalled(self, now: float, pose: Pose2D, *, nav_state: str = NAV_ACTIVE) -> bool:
        if self._last_progress_pose is None or self._last_progress_time is None:
            return False
        moved = math.hypot(
            pose.x - self._last_progress_pose.x, pose.y - self._last_progress_pose.y
        )
        turned = abs(wrap_angle(pose.yaw - self._last_progress_pose.yaw))
        if moved >= 0.03 or turned >= 0.05:
            return False
        if self._active_goal is None or nav_state != NAV_ACTIVE:
            return False
        return (now - self._last_progress_time) >= self.corner_short_stall_sec

    def _is_tight_corner(self, grid: OccupancyGridSnapshot, pose: Pose2D) -> bool:
        fwd = forward_clearance_m(grid, pose, max_dist_m=1.0)
        if fwd >= self.corner_forward_clearance_m:
            return False
        candidate = self._compute_goal(grid, pose, self._visual_target)
        for g in (candidate, self._active_goal):
            if g is not None:
                yaw_diff = abs(wrap_angle(g.yaw - pose.yaw))
                bearing_diff = abs(
                    wrap_angle(math.atan2(g.y - pose.y, g.x - pose.x) - pose.yaw)
                )
                if max(yaw_diff, bearing_diff) >= self.corner_sharp_turn_rad:
                    return True
        if candidate is None:
            # Why: if forward is blocked and no forward rolling goal exists, check if a side corridor is open.
            left_d = forward_clearance_m(
                grid, Pose2D(pose.x, pose.y, wrap_angle(pose.yaw + math.pi / 2.0)), max_dist_m=0.8
            )
            right_d = forward_clearance_m(
                grid, Pose2D(pose.x, pose.y, wrap_angle(pose.yaw - math.pi / 2.0)), max_dist_m=0.8
            )
            return max(left_d, right_d) >= 0.30
        return False

    def _infer_corner_turn_sign(self, grid: OccupancyGridSnapshot, pose: Pose2D) -> float:
        candidate = self._compute_goal(grid, pose, self._visual_target)
        for g in (candidate, self._active_goal):
            if g is not None:
                dyaw = wrap_angle(g.yaw - pose.yaw)
                if abs(dyaw) >= 0.15:
                    return 1.0 if dyaw > 0.0 else -1.0
                dbearing = wrap_angle(math.atan2(g.y - pose.y, g.x - pose.x) - pose.yaw)
                if abs(dbearing) >= 0.15:
                    return 1.0 if dbearing > 0.0 else -1.0
        if self.resolved_direction == 'ccw':
            return 1.0
        if self.resolved_direction == 'cw':
            return -1.0
        left_d = forward_clearance_m(
            grid, Pose2D(pose.x, pose.y, wrap_angle(pose.yaw + math.pi / 2.0)), max_dist_m=1.0
        )
        right_d = forward_clearance_m(
            grid, Pose2D(pose.x, pose.y, wrap_angle(pose.yaw - math.pi / 2.0)), max_dist_m=1.0
        )
        return 1.0 if left_d >= right_d else -1.0

    def _update_lap_progress(self, pose: Pose2D) -> bool:
        if self.start_gate is None:
            self.start_gate = pose
            self._prev_pose = pose
            return False

        if self._prev_pose is not None:
            self._lap_distance_m += math.hypot(
                pose.x - self._prev_pose.x, pose.y - self._prev_pose.y
            )
            self._lap_yaw_rad += wrap_angle(pose.yaw - self._prev_pose.yaw)
        self._prev_pose = pose

        dist_to_start = math.hypot(pose.x - self.start_gate.x, pose.y - self.start_gate.y)
        if dist_to_start >= self.start_exit_radius_m:
            self._left_start_gate = True

        if (
            self._left_start_gate
            and self._lap_distance_m >= self.min_lap_distance_m
            and abs(self._lap_yaw_rad) >= self.min_lap_angle_rad
            and dist_to_start <= self.start_gate_radius_m
        ):
            self.completed_laps += 1
            self._lap_distance_m = 0.0
            self._lap_yaw_rad = 0.0
            self._left_start_gate = False
            return True
        return False

    def _select_detection(
        self, detections: Sequence[DetectionItem], allowed: frozenset[str]
    ) -> DetectionItem | None:
        best: DetectionItem | None = None
        for det in detections:
            color = det.color.strip().upper()
            if color not in allowed:
                continue
            if det.area <= self.min_visual_area and not det.has_3d_point:
                continue
            if best is None or det.area > best.area:
                best = det
        return best

    def _record_pink_detections(self, detections: Sequence[DetectionItem]) -> None:
        """Cluster and deduplicate 3D PINK divider observations in map coordinates."""
        for det in detections:
            if det.color.strip().upper() != 'PINK':
                continue
            if not det.has_3d_point:
                continue
            if not (math.isfinite(det.map_x) and math.isfinite(det.map_y)):
                continue

            nearest_idx: int | None = None
            nearest_dist = PINK_CLUSTER_RADIUS_M
            for idx, cluster in enumerate(self._pink_clusters):
                dist = math.hypot(det.map_x - cluster.x, det.map_y - cluster.y)
                if dist <= nearest_dist:
                    nearest_dist = dist
                    nearest_idx = idx

            if nearest_idx is not None:
                c = self._pink_clusters[nearest_idx]
                new_count = c.count + 1
                self._pink_clusters[nearest_idx] = PinkCluster(
                    x=(c.x * c.count + det.map_x) / float(new_count),
                    y=(c.y * c.count + det.map_y) / float(new_count),
                    count=new_count,
                    max_area=max(c.max_area, det.area),
                )
            else:
                self._pink_clusters.append(
                    PinkCluster(x=det.map_x, y=det.map_y, count=1, max_area=det.area)
                )

    def _refresh_pink_parking_goal(
        self,
        now: float,
        grid: OccupancyGridSnapshot,
        pose: Pose2D,
        nav_state: str,
        *,
        force: bool,
    ) -> RollingGoal | None:
        """Select the smallest valid pink pocket and compute rear-axle-compensated goal."""
        if self._pink_clusters:
            pocket = select_pink_pocket(grid, pose, self._pink_clusters)
            if pocket is not None:
                self._pink_pocket = pocket
                candidate = compute_pink_parking_goal(pocket, pose, grid)
                should_send = force or self._active_goal is None or nav_state == NAV_SUCCEEDED
                if not should_send and self._active_goal is not None:
                    if (
                        self._last_goal_sent_time is None
                        or (now - self._last_goal_sent_time) >= self.goal_min_update_period_s
                    ):
                        goal_shift = math.hypot(
                            candidate.x - self._active_goal.x, candidate.y - self._active_goal.y
                        )
                        if goal_shift >= self.goal_shift_threshold_m:
                            should_send = True
                if should_send:
                    self._active_goal = candidate
                    self._last_goal_sent_time = now
                    return candidate
                return None

        return self._maybe_refresh_goal(now, grid, pose, nav_state, force=force)

    def _update_visual_state(self, now: float, detections: Sequence[DetectionItem]) -> bool:
        if not self.visual_events_enabled:
            if self.inner_state in (INNER_PASS_RED_RIGHT, INNER_PASS_GREEN_LEFT):
                self.inner_state = INNER_CRUISE_LAP
                self._visual_target = None
                return True
            return False

        det = self._select_detection(detections, frozenset({'RED', 'GREEN'}))
        if det is not None:
            color = det.color.strip().upper()
            next_state = INNER_PASS_RED_RIGHT if color == 'RED' else INNER_PASS_GREEN_LEFT
            mode = VISUAL_RED_RIGHT if color == 'RED' else VISUAL_GREEN_LEFT
            changed = self.inner_state != next_state
            self.inner_state = next_state
            self._visual_target = VisualTarget(
                mode=mode,
                azimuth_rad=det.azimuth_rad,
                has_3d_point=det.has_3d_point,
                map_x=det.map_x,
                map_y=det.map_y,
                lateral_shift_m=self.visual_lateral_shift_m,
            )
            self._visual_last_seen = now
            return changed

        if self.inner_state in (INNER_PASS_RED_RIGHT, INNER_PASS_GREEN_LEFT):
            if (
                self._visual_last_seen is not None
                and (now - self._visual_last_seen) >= self.visual_clear_timeout_s
            ):
                self.inner_state = INNER_CRUISE_LAP
                self._visual_target = None
                self._visual_last_seen = None
                return True

        return False

    def _compute_goal(
        self,
        grid: OccupancyGridSnapshot,
        pose: Pose2D,
        visual_target: VisualTarget | None,
    ) -> RollingGoal | None:
        return compute_rolling_goal(
            grid,
            pose,
            direction=self.resolved_direction,
            lookahead_m=self.lookahead_dist_m,
            wall_margin_m=self.wall_margin_m,
            visual_offset=visual_target,
        )

    def _maybe_refresh_goal(
        self,
        now: float,
        grid: OccupancyGridSnapshot,
        pose: Pose2D,
        nav_state: str,
        *,
        force: bool,
    ) -> RollingGoal | None:
        candidate = self._compute_goal(grid, pose, self._visual_target)
        if candidate is None:
            return None

        should_send = force or self._active_goal is None or nav_state == NAV_SUCCEEDED
        if not should_send and self._active_goal is not None:
            dist_to_active = math.hypot(
                pose.x - self._active_goal.x, pose.y - self._active_goal.y
            )
            if dist_to_active < self.goal_refresh_dist_m:
                should_send = True
            elif (
                self._last_goal_sent_time is None
                or (now - self._last_goal_sent_time) >= self.goal_min_update_period_s
            ):
                goal_shift = math.hypot(
                    candidate.x - self._active_goal.x, candidate.y - self._active_goal.y
                )
                if goal_shift >= self.goal_shift_threshold_m:
                    should_send = True
                elif (
                    self._last_progress_time is not None
                    and (now - self._last_progress_time) >= 2.5
                    and (
                        self._last_goal_sent_time is None
                        or (now - self._last_goal_sent_time) >= 2.0
                    )
                ):
                    should_send = True

        if should_send:
            self._active_goal = candidate
            self._last_goal_sent_time = now
            return candidate
        return None

    def _output(
        self,
        *,
        request_reset_and_clear: bool = False,
        goal_to_send: RollingGoal | None = None,
        cancel_nav_goal: bool = False,
    ) -> StepOutput:
        return StepOutput(
            outer_mode=self.outer_mode,
            inner_state=self.inner_state,
            direction=self.resolved_direction,
            completed_laps=self.completed_laps,
            target_laps=self.target_laps,
            stop_reason=self.stop_reason,
            safety_authorized=self.safety_authorized,
            visual_events_enabled=self.visual_events_enabled,
            request_reset_and_clear=request_reset_and_clear,
            goal_to_send=goal_to_send,
            cancel_nav_goal=cancel_nav_goal,
        )
