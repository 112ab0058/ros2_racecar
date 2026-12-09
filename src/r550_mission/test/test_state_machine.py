"""Tests for pure-Python MissionStateMachine (lap counting, visual hooks, ESTOP)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from r550_mission.rolling_goal import OccupancyGridSnapshot, Pose2D
from r550_mission.state_machine import (
    INNER_CRUISE_LAP,
    INNER_FINISH_STOP,
    INNER_NONE,
    INNER_PARK_PINK,
    INNER_PASS_GREEN_LEFT,
    INNER_PASS_RED_RIGHT,
    INNER_START_INIT,
    NAV_ABORTED,
    NAV_ACTIVE,
    NAV_IDLE,
    NAV_SUCCEEDED,
    OUTER_AUTONOMOUS,
    OUTER_ESTOP,
    OUTER_IDLE,
    OUTER_TELEOP,
    DetectionItem,
    MissionStateMachine,
    SafetySnapshot,
)


def _make_track_grid() -> OccupancyGridSnapshot:
    res = 0.02
    width = 100
    height = 100
    ox = -1.0
    oy = -1.0
    data = np.full((height, width), -1, dtype=np.int8)
    xs = ox + (np.arange(width) + 0.5) * res
    ys = oy + (np.arange(height) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)
    in_field = (np.abs(gx) <= 0.80) & (np.abs(gy) <= 0.80)
    in_island = (np.abs(gx) <= 0.20) & (np.abs(gy) <= 0.20)
    outer_wall = ((np.abs(gx) >= 0.80) & (np.abs(gx) <= 0.86) & (np.abs(gy) <= 0.86)) | (
        (np.abs(gy) >= 0.80) & (np.abs(gy) <= 0.86) & (np.abs(gx) <= 0.86)
    )
    island_wall = in_island & ((np.abs(gx) >= 0.16) | (np.abs(gy) >= 0.16))
    data[in_field & ~in_island] = 0
    data[outer_wall | island_wall] = 100
    return OccupancyGridSnapshot(width, height, res, ox, oy, data)


def _healthy_safety(mode: str = OUTER_AUTONOMOUS) -> SafetySnapshot:
    return SafetySnapshot(
        mode=mode,
        block_reason='NONE',
        authorized=True,
        estop_latched=False,
        low_voltage_tripped=False,
    )


def _drive_ccw_lap_poses(steps_per_leg: int = 10) -> list[Pose2D]:
    """Generate poses around the 1.60x1.60 m CCW centerline starting at (-0.50, -0.50, 0.0)."""
    corners = [
        (-0.50, -0.50, 0.0),
        (0.50, -0.50, math.pi / 2.0),
        (0.50, 0.50, math.pi),
        (-0.50, 0.50, -math.pi / 2.0),
    ]
    poses: list[Pose2D] = []
    for idx in range(4):
        x0, y0, yaw0 = corners[idx]
        x1, y1, _ = corners[(idx + 1) % 4]
        for s in range(steps_per_leg):
            t = s / float(steps_per_leg)
            poses.append(Pose2D(x0 + t * (x1 - x0), y0 + t * (y1 - y0), yaw0))
    poses.append(Pose2D(-0.50, -0.50, 0.0))
    return poses


def test_start_init_requests_reset_resolves_direction_and_enters_cruise_lap():
    sm = MissionStateMachine()
    grid = _make_track_grid()
    pose = Pose2D(-0.50, -0.50, 0.0)

    ok, _ = sm.set_mode(
        OUTER_AUTONOMOUS, target_laps=2, direction='auto', visual_events_enabled=False
    )
    assert ok
    assert sm.outer_mode == OUTER_AUTONOMOUS
    assert sm.inner_state == INNER_START_INIT

    # Tick 1 before reset finishes: requests reset/clear once, stays START_INIT
    out1 = sm.step(
        1.0, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=False
    )
    assert out1.request_reset_and_clear is True
    assert out1.inner_state == INNER_START_INIT
    assert out1.goal_to_send is None

    # Tick 2 once reset_done=True: does not re-request reset, resolves 'ccw', enters CRUISE_LAP with goal
    out2 = sm.step(
        1.2, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True
    )
    assert out2.request_reset_and_clear is False
    assert out2.inner_state == INNER_CRUISE_LAP
    assert out2.direction == 'ccw'
    assert out2.goal_to_send is not None


def test_start_line_jitter_never_false_counts_laps_and_exact_target_laps_finishes():
    sm = MissionStateMachine()
    grid = _make_track_grid()
    start_pose = Pose2D(-0.50, -0.50, 0.0)
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=2, direction='ccw', visual_events_enabled=False)
    sm.step(0.0, grid=grid, pose=start_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    t = 0.2
    # Jitter back and forth near start gate (never completes loop)
    for dx in (0.15, 0.35, 0.50, 0.20, 0.02, -0.10, 0.05):
        t += 0.2
        out = sm.step(
            t,
            grid=grid,
            pose=Pose2D(-0.50 + dx, -0.50, 0.05 * math.sin(t)),
            safety=_healthy_safety(),
            detections=(),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
        assert out.completed_laps == 0
        assert out.inner_state == INNER_CRUISE_LAP

    # Drive lap 1
    for p in _drive_ccw_lap_poses():
        t += 0.2
        out = sm.step(
            t,
            grid=grid,
            pose=p,
            safety=_healthy_safety(),
            detections=(),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
    assert out.completed_laps == 1
    assert out.inner_state == INNER_CRUISE_LAP

    # Drive lap 2 -> transitions to FINISH_STOP, then IDLE(COMPLETED) at start gate
    for p in _drive_ccw_lap_poses():
        t += 0.2
        out = sm.step(
            t,
            grid=grid,
            pose=p,
            safety=_healthy_safety(),
            detections=(),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
    assert out.completed_laps == 2
    assert out.inner_state in (INNER_FINISH_STOP, INNER_NONE)
    if out.inner_state == INNER_FINISH_STOP:
        out = sm.step(
            t + 0.2,
            grid=grid,
            pose=start_pose,
            safety=_healthy_safety(),
            detections=(),
            nav_state=NAV_SUCCEEDED,
            reset_done=True,
        )
    assert out.outer_mode == OUTER_IDLE
    assert out.inner_state == INNER_NONE
    assert out.stop_reason == 'COMPLETED'


def test_visual_events_red_green_pink_and_disabled_gate():
    grid = _make_track_grid()
    start_pose = Pose2D(-0.50, -0.50, 0.0)

    # Disabled visual_events_enabled ignores detections
    sm_off = MissionStateMachine()
    sm_off.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm_off.step(0.0, grid=grid, pose=start_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)
    out = sm_off.step(
        0.5,
        grid=grid,
        pose=Pose2D(-0.30, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(DetectionItem('RED', area=500.0, azimuth_rad=0.0, has_3d_point=True, map_x=0.10, map_y=-0.50),),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out.inner_state == INNER_CRUISE_LAP

    # Enabled visual events: RED -> PASS_RED_RIGHT -> cleared -> CRUISE_LAP
    sm = MissionStateMachine(visual_clear_timeout_s=0.8)
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=2, direction='ccw', visual_events_enabled=True)
    sm.step(0.0, grid=grid, pose=start_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    out_red = sm.step(
        1.0,
        grid=grid,
        pose=Pose2D(-0.30, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(DetectionItem('RED', area=500.0, azimuth_rad=0.0, has_3d_point=True, map_x=0.15, map_y=-0.50),),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_red.inner_state == INNER_PASS_RED_RIGHT
    assert out_red.goal_to_send is not None
    assert out_red.goal_to_send.y < -0.52

    # Cleared after timeout -> back to CRUISE_LAP
    out_clr = sm.step(
        2.0,
        grid=grid,
        pose=Pose2D(0.20, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_clr.inner_state == INNER_CRUISE_LAP

    # GREEN -> PASS_GREEN_LEFT
    out_green = sm.step(
        2.5,
        grid=grid,
        pose=Pose2D(0.25, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(DetectionItem('GREEN', area=400.0, azimuth_rad=0.05, has_3d_point=False),),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_green.inner_state == INNER_PASS_GREEN_LEFT

    # Clear GREEN, complete lap 1 -> completed_laps=1 (< target_laps=2), PINK must NOT trigger PARK_PINK yet
    sm.step(3.5, grid=grid, pose=Pose2D(0.25, -0.50, 0.0), safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True)
    t = 4.0
    for p in _drive_ccw_lap_poses():
        t += 0.2
        sm.step(t, grid=grid, pose=p, safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True)
    assert sm.completed_laps == 1

    pink_det = DetectionItem('PINK', area=800.0, azimuth_rad=0.0, has_3d_point=True, map_x=0.05, map_y=-0.48)
    out_mid_lap = sm.step(
        t + 0.2,
        grid=grid,
        pose=Pose2D(-0.40, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(pink_det,),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_mid_lap.inner_state == INNER_CRUISE_LAP

    # Complete lap 2 with PINK detected -> CRUISE_LAP --(final_lap_done & pink_detected)--> PARK_PINK
    for p in _drive_ccw_lap_poses()[:-5]:
        t += 0.2
        sm.step(t, grid=grid, pose=p, safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True)
    out_pink = sm.step(
        t + 0.2,
        grid=grid,
        pose=Pose2D(-0.75, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(pink_det,),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_pink.completed_laps == 2
    assert out_pink.inner_state == INNER_PARK_PINK
    assert out_pink.goal_to_send is not None
    assert math.hypot(out_pink.goal_to_send.x - 0.05, out_pink.goal_to_send.y - (-0.48)) < 0.08

    # Arrived at pink zone -> enters FINISH_STOP before completing cleanly to IDLE(COMPLETED)
    out_parked = sm.step(
        t + 1.0,
        grid=grid,
        pose=Pose2D(0.05, -0.48, 0.0),
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_SUCCEEDED,
        reset_done=True,
    )
    assert out_parked.outer_mode == OUTER_AUTONOMOUS
    assert out_parked.inner_state == INNER_FINISH_STOP

    out_done = sm.step(
        t + 1.2,
        grid=grid,
        pose=Pose2D(0.05, -0.48, 0.0),
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_done.outer_mode == OUTER_IDLE
    assert out_done.inner_state == INNER_NONE
    assert out_done.stop_reason == 'COMPLETED'


def test_safety_fault_and_nav_abort_latch_estop_and_require_reset():
    grid = _make_track_grid()
    pose = Pose2D(-0.50, -0.50, 0.0)

    # 1. Safety LOW_VOLTAGE during AUTONOMOUS latches ESTOP & cancels Nav2 goal
    sm = MissionStateMachine()
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm.step(0.0, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    fault_safety = SafetySnapshot(
        mode=OUTER_AUTONOMOUS,
        block_reason='LOW_VOLTAGE',
        authorized=True,
        estop_latched=False,
        low_voltage_tripped=True,
    )
    out_lv = sm.step(
        0.5, grid=grid, pose=pose, safety=fault_safety, detections=(), nav_state=NAV_ACTIVE, reset_done=True
    )
    assert out_lv.outer_mode == OUTER_ESTOP
    assert out_lv.inner_state == INNER_NONE
    assert out_lv.stop_reason == 'LOW_VOLTAGE'
    assert out_lv.cancel_nav_goal is True

    # Cannot enter AUTONOMOUS or TELEOP while ESTOP latched
    ok_auto, _ = sm.set_mode(OUTER_AUTONOMOUS)
    ok_teleop, _ = sm.set_mode(OUTER_TELEOP)
    assert not ok_auto
    assert not ok_teleop

    # Cannot reset while chassis ESTOP still latched; succeeds once chassis cleared
    ok_reset_blocked, _ = sm.reset_estop(
        SafetySnapshot(mode=OUTER_ESTOP, block_reason='ESTOP', authorized=False, estop_latched=True, low_voltage_tripped=False)
    )
    assert not ok_reset_blocked
    ok_reset, _ = sm.reset_estop(_healthy_safety(OUTER_IDLE))
    assert ok_reset
    assert sm.outer_mode == OUTER_IDLE

    # 2. Transient Nav2 ABORTED retries with fresh goal; progress/SUCCEEDED resets count;
    #    max_consecutive_nav_aborts latches ESTOP
    sm2 = MissionStateMachine(max_consecutive_nav_aborts=4, nav_abort_retry_delay_s=0.0)
    sm2.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm2.step(0.0, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    for step_t in (0.5, 0.7, 0.9):
        out_retry = sm2.step(
            step_t, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ABORTED, reset_done=True
        )
        assert out_retry.outer_mode == OUTER_AUTONOMOUS
        assert out_retry.cancel_nav_goal is False
        assert out_retry.goal_to_send is not None

    # Robot makes progress while NAV_ACTIVE -> resets consecutive abort counter
    moved_pose = Pose2D(-0.46, -0.50, 0.0)
    out_prog = sm2.step(
        1.1, grid=grid, pose=moved_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True
    )
    assert out_prog.outer_mode == OUTER_AUTONOMOUS

    # 3 more aborts still recover, then NAV_SUCCEEDED resets counter again
    for step_t in (1.3, 1.5, 1.7):
        out_retry2 = sm2.step(
            step_t, grid=grid, pose=moved_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ABORTED, reset_done=True
        )
        assert out_retry2.outer_mode == OUTER_AUTONOMOUS
        assert out_retry2.goal_to_send is not None

    out_succ = sm2.step(
        1.9, grid=grid, pose=moved_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_SUCCEEDED, reset_done=True
    )
    assert out_succ.outer_mode == OUTER_AUTONOMOUS

    # Now 4 consecutive NAV_ABORTED steps latch ESTOP on the 4th
    for step_t in (2.1, 2.3, 2.5):
        out_r = sm2.step(
            step_t, grid=grid, pose=moved_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ABORTED, reset_done=True
        )
        assert out_r.outer_mode == OUTER_AUTONOMOUS
    out_abort = sm2.step(
        2.7, grid=grid, pose=moved_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ABORTED, reset_done=True
    )
    assert out_abort.outer_mode == OUTER_ESTOP
    assert out_abort.stop_reason == 'NAV_ABORT'
    assert out_abort.cancel_nav_goal is True

    # 3. Nav2 stall past nav_stall_timeout_sec latches ESTOP
    sm3 = MissionStateMachine(nav_stall_timeout_sec=3.0)
    sm3.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm3.step(0.0, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)
    out_wait = sm3.step(
        2.5, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True
    )
    assert out_wait.outer_mode == OUTER_AUTONOMOUS
    out_stall = sm3.step(
        3.5, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True
    )
    assert out_stall.outer_mode == OUTER_ESTOP
    assert out_stall.stop_reason == 'NAV_STALL'
    assert out_stall.cancel_nav_goal is True


def test_nav_abort_retry_backoff_prevents_burst_estop():
    grid = _make_track_grid()
    pose = Pose2D(-0.50, -0.50, 0.0)
    sm = MissionStateMachine(max_consecutive_nav_aborts=4, nav_abort_retry_delay_s=0.5)
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm.step(0.0, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    # Abort #1 dispatches retry immediately
    out1 = sm.step(1.0, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ABORTED, reset_done=True)
    assert out1.outer_mode == OUTER_AUTONOMOUS
    assert out1.goal_to_send is not None

    # Burst aborts within 0.5 s backoff do NOT burn remaining retries
    for t in (1.1, 1.2, 1.3, 1.4):
        out_wait = sm.step(t, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ABORTED, reset_done=True)
        assert out_wait.outer_mode == OUTER_AUTONOMOUS
        assert out_wait.goal_to_send is None

    # Retry #2 at t=1.5, retry #3 at t=2.0, ESTOP on #4 at t=2.5
    out2 = sm.step(1.5, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ABORTED, reset_done=True)
    assert out2.outer_mode == OUTER_AUTONOMOUS and out2.goal_to_send is not None
    out3 = sm.step(2.0, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ABORTED, reset_done=True)
    assert out3.outer_mode == OUTER_AUTONOMOUS and out3.goal_to_send is not None
    out4 = sm.step(2.5, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_ABORTED, reset_done=True)
    assert out4.outer_mode == OUTER_ESTOP
    assert out4.stop_reason == 'NAV_ABORT'
    assert out4.cancel_nav_goal is True


def test_finish_stop_handles_ahead_and_abeam_ackermann_start_gate():
    grid = _make_track_grid()
    start_pose = Pose2D(-0.50, -0.50, 0.0)

    # Case A: Robot finishes lap 1 directly behind start_gate (start_gate is ahead) -> enters FINISH_STOP
    sm_ahead = MissionStateMachine(start_gate_radius_m=0.40, start_exit_radius_m=0.50)
    sm_ahead.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm_ahead.step(0.0, grid=grid, pose=start_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    t = 0.2
    for p in _drive_ccw_lap_poses()[:-5]:
        t += 0.2
        sm_ahead.step(t, grid=grid, pose=p, safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True)

    # Approach start gate straight from behind (-0.75, -0.50, yaw=0.0): dist=0.25 <= 0.40, dx_body=+0.25
    out_fin = sm_ahead.step(
        t + 0.2,
        grid=grid,
        pose=Pose2D(-0.75, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_fin.completed_laps == 1
    assert out_fin.inner_state == INNER_FINISH_STOP
    assert out_fin.goal_to_send is not None

    # Arrive at start_gate -> IDLE(COMPLETED)
    out_done = sm_ahead.step(
        t + 0.4,
        grid=grid,
        pose=start_pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_done.outer_mode == OUTER_IDLE
    assert out_done.stop_reason == 'COMPLETED'

    # Case B: Robot crosses start_gate zone abeam/laterally offset (Ackermann-unreachable sideways)
    sm_abeam = MissionStateMachine(start_gate_radius_m=0.40, start_exit_radius_m=0.50)
    sm_abeam.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm_abeam.step(0.0, grid=grid, pose=start_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    t = 0.2
    for p in _drive_ccw_lap_poses()[:-5]:
        t += 0.2
        sm_abeam.step(t, grid=grid, pose=p, safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True)

    # Corner-cut pose (-0.30, -0.30, yaw=-0.65): dist=0.28 <= 0.40, start_gate is sideways/behind
    out_abeam = sm_abeam.step(
        t + 0.2,
        grid=grid,
        pose=Pose2D(-0.30, -0.30, -0.65),
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_abeam.completed_laps == 1
    assert out_abeam.outer_mode == OUTER_IDLE
    assert out_abeam.inner_state == INNER_NONE
    assert out_abeam.stop_reason == 'COMPLETED'
    assert out_abeam.cancel_nav_goal is True


def test_finish_stop_large_heading_delta_completes_cleanly():
    """Corner-entry pose with large heading delta (1.24 rad) completes without sending infeasible goal."""
    grid = _make_track_grid()
    start_pose = Pose2D(-0.50, -0.50, 0.0)

    sm = MissionStateMachine(start_gate_radius_m=0.40, start_exit_radius_m=0.50)
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm.step(0.0, grid=grid, pose=start_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    t = 0.2
    for p in _drive_ccw_lap_poses()[:-5]:
        t += 0.2
        sm.step(t, grid=grid, pose=p, safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True)

    # Gate is 0.30 m directly ahead along robot's current heading (-1.24 rad),
    # so fwd=0.30, lat=0.0, but heading delta to gate.yaw (0.0) is 1.24 rad (> 0.50 rad).
    entry_yaw = -1.24
    corner_entry = Pose2D(
        start_pose.x - 0.30 * math.cos(entry_yaw),
        start_pose.y - 0.30 * math.sin(entry_yaw),
        entry_yaw,
    )
    out = sm.step(
        t + 0.2,
        grid=grid,
        pose=corner_entry,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out.completed_laps == 1
    assert out.outer_mode == OUTER_IDLE
    assert out.inner_state == INNER_NONE
    assert out.stop_reason == 'COMPLETED'
    assert out.goal_to_send is None
    assert out.cancel_nav_goal is True


def test_finish_stop_nav_aborted_completes_cleanly():
    """NAV_ABORTED while in FINISH_STOP immediately completes mission instead of retrying or latching ESTOP."""
    grid = _make_track_grid()
    start_pose = Pose2D(-0.50, -0.50, 0.0)

    sm = MissionStateMachine(start_gate_radius_m=0.40, start_exit_radius_m=0.50)
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm.step(0.0, grid=grid, pose=start_pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    t = 0.2
    for p in _drive_ccw_lap_poses()[:-5]:
        t += 0.2
        sm.step(t, grid=grid, pose=p, safety=_healthy_safety(), detections=(), nav_state=NAV_ACTIVE, reset_done=True)

    # Straight forward approach from behind enters FINISH_STOP
    approach_pose = Pose2D(-0.75, -0.50, 0.0)
    out_fin = sm.step(
        t + 0.2,
        grid=grid,
        pose=approach_pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_fin.completed_laps == 1
    assert out_fin.inner_state == INNER_FINISH_STOP
    assert out_fin.goal_to_send is not None

    # Nav2 aborts the final approach goal -> must complete cleanly, not retry or ESTOP
    out_aborted = sm.step(
        t + 0.4,
        grid=grid,
        pose=approach_pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ABORTED,
        reset_done=True,
    )
    assert out_aborted.outer_mode == OUTER_IDLE
    assert out_aborted.inner_state == INNER_NONE
    assert out_aborted.stop_reason == 'COMPLETED'
    assert out_aborted.goal_to_send is None
    assert out_aborted.cancel_nav_goal is True


def _teleop_safety() -> SafetySnapshot:
    return SafetySnapshot(
        mode=OUTER_TELEOP,
        block_reason='NONE',
        authorized=True,
        estop_latched=False,
        low_voltage_tripped=False,
    )


def test_teleop_takeover_cancels_navigation_and_never_nav_stalls():
    """AUTONOMOUS -> TELEOP takeover cancels Nav2, and a long manual hold never latches NAV_STALL."""
    grid = _make_track_grid()
    pose = Pose2D(-0.50, -0.50, 0.0)

    sm = MissionStateMachine(nav_stall_timeout_sec=3.0)
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=2, direction='ccw', visual_events_enabled=False)
    out_cruise = sm.step(
        0.0,
        grid=grid,
        pose=pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    assert out_cruise.outer_mode == OUTER_AUTONOMOUS
    assert out_cruise.inner_state == INNER_CRUISE_LAP

    out_takeover = sm.step(
        0.2,
        grid=grid,
        pose=pose,
        safety=_teleop_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_takeover.outer_mode == OUTER_TELEOP
    assert out_takeover.inner_state == INNER_NONE
    assert out_takeover.cancel_nav_goal is True
    assert out_takeover.goal_to_send is None

    # Hold teleop far beyond the stall threshold without moving: no NAV_STALL ESTOP.
    for step in range(1, 16):
        out_hold = sm.step(
            0.2 + step * 1.0,
            grid=grid,
            pose=pose,
            safety=_teleop_safety(),
            detections=(),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
        assert out_hold.outer_mode == OUTER_TELEOP
        assert out_hold.inner_state == INNER_NONE
        assert out_hold.stop_reason != 'NAV_STALL'

    # Releasing teleop makes the safety gate publish IDLE -> mission follows back to IDLE.
    out_release = sm.step(
        20.0,
        grid=grid,
        pose=pose,
        safety=_healthy_safety(OUTER_IDLE),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_release.outer_mode == OUTER_IDLE
    assert out_release.inner_state == INNER_NONE
    assert out_release.cancel_nav_goal is False


def test_idle_follows_safety_teleop_and_back():
    sm = MissionStateMachine()
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm.step(
        0.0,
        grid=_make_track_grid(),
        pose=Pose2D(-0.50, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    sm.set_mode(OUTER_IDLE)

    out_teleop = sm.step(
        1.0,
        grid=None,
        pose=None,
        safety=_teleop_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    assert out_teleop.outer_mode == OUTER_TELEOP
    assert out_teleop.inner_state == INNER_NONE

    out_idle = sm.step(
        2.0,
        grid=None,
        pose=None,
        safety=_healthy_safety(OUTER_IDLE),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    assert out_idle.outer_mode == OUTER_IDLE
    assert out_idle.inner_state == INNER_NONE


def test_arm_from_idle_follows_immediate_teleop_without_trust_skip():
    """Arming from IDLE trusts the next SafetyStatus immediately, even if TELEOP."""
    sm = MissionStateMachine()
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)

    out = sm.step(
        0.0,
        grid=None,
        pose=None,
        safety=_teleop_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    assert out.outer_mode == OUTER_TELEOP
    assert out.inner_state == INNER_NONE


def test_arm_from_teleop_ignores_one_stale_teleop_snapshot():
    """A stale TELEOP SafetyStatus right after arming from TELEOP must not drop AUTONOMOUS."""
    sm = MissionStateMachine()
    assert sm.set_mode(OUTER_TELEOP)[0] is True
    assert sm.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw')[0] is True

    out_stale = sm.step(
        0.0,
        grid=None,
        pose=None,
        safety=_teleop_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    assert out_stale.outer_mode == OUTER_AUTONOMOUS

    out_auto = sm.step(
        0.1,
        grid=None,
        pose=None,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    assert out_auto.outer_mode == OUTER_AUTONOMOUS
    assert out_auto.inner_state == INNER_START_INIT


def test_arm_from_teleop_guard_expires_after_a_non_teleop_snapshot():
    """After a non-TELEOP snapshot, a later TELEOP status is a real takeover."""
    sm = MissionStateMachine()
    assert sm.set_mode(OUTER_TELEOP)[0] is True
    assert sm.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw')[0] is True

    out_idle = sm.step(
        0.0,
        grid=None,
        pose=None,
        safety=_healthy_safety(OUTER_IDLE),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    assert out_idle.outer_mode == OUTER_AUTONOMOUS

    out_teleop = sm.step(
        1.0,
        grid=None,
        pose=None,
        safety=_teleop_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_teleop.outer_mode == OUTER_TELEOP
    assert out_teleop.inner_state == INNER_NONE
    assert out_teleop.cancel_nav_goal is True


def test_reset_estop_refused_while_low_voltage_or_feedback_fault_active():
    grid = _make_track_grid()
    pose = Pose2D(-0.50, -0.50, 0.0)

    sm = MissionStateMachine()
    sm.set_mode(OUTER_AUTONOMOUS, target_laps=1, direction='ccw', visual_events_enabled=False)
    sm.step(0.0, grid=grid, pose=pose, safety=_healthy_safety(), detections=(), nav_state=NAV_IDLE, reset_done=True)

    low_voltage = SafetySnapshot(
        mode=OUTER_AUTONOMOUS,
        block_reason='LOW_VOLTAGE',
        authorized=True,
        estop_latched=False,
        low_voltage_tripped=True,
    )
    out_lv = sm.step(
        0.5, grid=grid, pose=pose, safety=low_voltage, detections=(), nav_state=NAV_ACTIVE, reset_done=True
    )
    assert out_lv.outer_mode == OUTER_ESTOP

    ok_lv, msg_lv = sm.reset_estop(low_voltage)
    assert ok_lv is False
    assert 'LOW_VOLTAGE' in msg_lv
    assert sm.outer_mode == OUTER_ESTOP

    feedback_fault = SafetySnapshot(
        mode=OUTER_AUTONOMOUS,
        block_reason='FEEDBACK_TIMEOUT',
        authorized=True,
        estop_latched=False,
        low_voltage_tripped=False,
    )
    ok_fb, msg_fb = sm.reset_estop(feedback_fault)
    assert ok_fb is False
    assert 'FEEDBACK_TIMEOUT' in msg_fb
    assert sm.outer_mode == OUTER_ESTOP

    ok_clear, _ = sm.reset_estop(_healthy_safety(OUTER_IDLE))
    assert ok_clear is True
    assert sm.outer_mode == OUTER_IDLE
