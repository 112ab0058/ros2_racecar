"""Black-box Seam 3 tests for Ticket 09: cross-lap PINK clustering, pocket selection,
rear-axle offset compensation, direct PARK_PINK completion, and FINISH_STOP fallback.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from r550_mission.rolling_goal import (
    POCKET_MAX_LENGTH_M,
    POCKET_MIN_LENGTH_M,
    POCKET_MIN_WIDTH_M,
    REAR_AXLE_TO_CHASSIS_CENTER_M,
    OccupancyGridSnapshot,
    PinkCluster,
    PinkPocket,
    Pose2D,
    compute_pink_parking_goal,
    select_pink_pocket,
)
from r550_mission.state_machine import (
    INNER_CRUISE_LAP,
    INNER_FINISH_STOP,
    INNER_NONE,
    INNER_PARK_PINK,
    NAV_ACTIVE,
    NAV_IDLE,
    NAV_SUCCEEDED,
    OUTER_AUTONOMOUS,
    OUTER_IDLE,
    DetectionItem,
    MissionStateMachine,
    SafetySnapshot,
)


def _healthy_safety(mode: str = OUTER_AUTONOMOUS) -> SafetySnapshot:
    return SafetySnapshot(
        mode=mode,
        block_reason='NONE',
        authorized=True,
        estop_latched=False,
        low_voltage_tripped=False,
    )


def _make_corridor_grid_with_pockets(
    *,
    pocket_a_length_m: float = 0.70,
    pocket_b_length_m: float = 0.44,
    pocket_width_m: float = 0.30,
) -> tuple[OccupancyGridSnapshot, PinkCluster, tuple[PinkCluster, PinkCluster]]:
    """Build a 2D track grid with both a PINK+wall pocket (A) and a PINK+PINK pocket (B).

    Track layout (outer boundary [-1.20, 1.20]^2, inner island [-0.20, 0.20]^2):
    - Pocket A (PINK + east wall) along south wall (y = -1.20) at x_pink_a = 1.20 - pocket_a_length_m
      with divider protruding inward from south wall by pocket_width_m.
    - Pocket B (PINK + PINK) centered along north wall (y = +1.20) between
      x_b1 = -pocket_b_length_m / 2 and x_b2 = +pocket_b_length_m / 2.
    """
    res = 0.02
    width = 140
    height = 140
    ox = -1.4
    oy = -1.4
    data = np.full((height, width), -1, dtype=np.int8)
    xs = ox + (np.arange(width) + 0.5) * res
    ys = oy + (np.arange(height) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)

    in_field = (np.abs(gx) <= 1.20) & (np.abs(gy) <= 1.20)
    in_island = (np.abs(gx) <= 0.20) & (np.abs(gy) <= 0.20)
    outer_wall = ((np.abs(gx) >= 1.20) & (np.abs(gx) <= 1.26) & (np.abs(gy) <= 1.26)) | (
        (np.abs(gy) >= 1.20) & (np.abs(gy) <= 1.26) & (np.abs(gx) <= 1.26)
    )
    island_wall = in_island & ((np.abs(gx) >= 0.16) | (np.abs(gy) >= 0.16))
    data[in_field & ~in_island] = 0
    data[outer_wall | island_wall] = 100

    # Pocket A: PINK divider + east outer wall (x = 1.20) on south wall (y = -1.20)
    x_pink_a = 1.20 - pocket_a_length_m
    div_a = (
        (np.abs(gx - x_pink_a) <= 0.03)
        & (gy >= -1.20)
        & (gy <= -1.20 + pocket_width_m)
    )
    data[div_a] = 100
    pink_a = PinkCluster(x=x_pink_a, y=-1.20 + 0.5 * pocket_width_m, count=1, max_area=1200.0)

    # Pocket B: PINK + PINK dividers centered on north wall (y = +1.20)
    x_b1 = -0.5 * pocket_b_length_m
    x_b2 = 0.5 * pocket_b_length_m
    div_b1 = (
        (np.abs(gx - x_b1) <= 0.03)
        & (gy <= 1.20)
        & (gy >= 1.20 - pocket_width_m)
    )
    div_b2 = (
        (np.abs(gx - x_b2) <= 0.03)
        & (gy <= 1.20)
        & (gy >= 1.20 - pocket_width_m)
    )
    data[div_b1 | div_b2] = 100
    pink_b1 = PinkCluster(x=x_b1, y=1.20 - 0.5 * pocket_width_m, count=1, max_area=1200.0)
    pink_b2 = PinkCluster(x=x_b2, y=1.20 - 0.5 * pocket_width_m, count=1, max_area=1200.0)

    return OccupancyGridSnapshot(width, height, res, ox, oy, data), pink_a, (pink_b1, pink_b2)


def _drive_ccw_lap_poses(steps_per_leg: int = 10) -> list[Pose2D]:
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


def _start_mission_and_finish_init(
    sm: MissionStateMachine,
    grid: OccupancyGridSnapshot,
    start_pose: Pose2D,
    *,
    target_laps: int = 2,
    visual_events_enabled: bool = True,
) -> float:
    ok, msg = sm.set_mode(
        OUTER_AUTONOMOUS,
        target_laps=target_laps,
        direction='ccw',
        visual_events_enabled=visual_events_enabled,
    )
    assert ok, msg
    now = 1.0
    sm.step(
        now,
        grid=grid,
        pose=start_pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=False,
    )
    now += 0.2
    out = sm.step(
        now,
        grid=grid,
        pose=start_pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    assert out.inner_state == INNER_CRUISE_LAP
    return now


def test_constants_match_reference_spec() -> None:
    """Authoritative geometry and pocket thresholds match docs/REFERENCE.md."""
    # Ref: docs/REFERENCE.md#HW-GEOM & docs/PHYSICAL_DEFECTS.md#PHY-15
    assert REAR_AXLE_TO_CHASSIS_CENTER_M == pytest.approx(0.1045, abs=1e-6)
    # Ref: docs/REFERENCE.md#HW-TRACK (0.271 m x 0.190 m chassis)
    assert POCKET_MIN_LENGTH_M == pytest.approx(0.30, abs=1e-6)
    assert POCKET_MAX_LENGTH_M == pytest.approx(0.90, abs=1e-6)
    assert POCKET_MIN_WIDTH_M == pytest.approx(0.22, abs=1e-6)


def test_select_pink_pocket_prefers_smaller_valid_pocket_pink_plus_pink_vs_pink_plus_wall() -> None:
    """When both PINK+wall (0.70 m) and PINK+PINK (0.44 m) are valid, select smaller L_pocket."""
    grid, pink_a, (pink_b1, pink_b2) = _make_corridor_grid_with_pockets(
        pocket_a_length_m=0.70,
        pocket_b_length_m=0.44,
        pocket_width_m=0.30,
    )
    # Robot is right next to Pocket A on the south straight, yet Pocket B is narrower (0.44 < 0.70).
    pose = Pose2D(0.30, -0.50, 0.0)
    pocket = select_pink_pocket(grid, pose, [pink_a, pink_b1, pink_b2])
    assert pocket is not None
    assert POCKET_MIN_LENGTH_M <= pocket.length_m <= POCKET_MAX_LENGTH_M
    assert pocket.width_m >= POCKET_MIN_WIDTH_M
    # Pocket B is on the north wall (y > 0) with length ~0.44 m
    assert pocket.center_y > 0.0
    assert pocket.length_m == pytest.approx(0.44, abs=0.06)


def test_select_pink_pocket_prefers_smaller_valid_pocket_when_pink_plus_wall_is_narrower() -> None:
    """When PINK+wall (0.34 m) is narrower than PINK+PINK (0.68 m), select PINK+wall."""
    grid, pink_a, (pink_b1, pink_b2) = _make_corridor_grid_with_pockets(
        pocket_a_length_m=0.34,
        pocket_b_length_m=0.68,
        pocket_width_m=0.40,
    )
    pose = Pose2D(0.0, 0.50, math.pi)
    pocket = select_pink_pocket(grid, pose, [pink_a, pink_b1, pink_b2])
    assert pocket is not None
    # Pocket A is on the south wall (y < 0) with length ~0.34 m
    assert pocket.center_y < 0.0
    assert pocket.length_m == pytest.approx(0.34, abs=0.08)


def test_select_pink_pocket_filters_out_too_short_or_too_narrow_pockets() -> None:
    """Pockets shorter than 0.30 m or narrower than 0.22 m are rejected."""
    # Pocket B too short (0.20 m < 0.30 m), Pocket A valid (0.60 m)
    grid, pink_a, (pink_b1, pink_b2) = _make_corridor_grid_with_pockets(
        pocket_a_length_m=0.60,
        pocket_b_length_m=0.20,
        pocket_width_m=0.40,
    )
    pocket = select_pink_pocket(grid, Pose2D(0.0, 0.50, 0.0), [pink_a, pink_b1, pink_b2])
    assert pocket is not None
    assert pocket.center_y < 0.0
    assert POCKET_MIN_LENGTH_M <= pocket.length_m <= POCKET_MAX_LENGTH_M

    # A 0.14 m wide dead-end slot (< 0.22 m POCKET_MIN_WIDTH_M) bounded on both sides -> returns None
    res = 0.02
    data = np.full((60, 60), 100, dtype=np.int8)
    # Carve a 0.14 m wide horizontal slot (y in [-0.07, 0.07], x in [-0.50, 0.50])
    # 7 cells * 0.02 m = 0.14 m < 0.22 m
    data[27:34, 5:55] = 0
    narrow_grid = OccupancyGridSnapshot(60, 60, res, -0.60, -0.60, data)
    slot_pink_l = PinkCluster(x=-0.25, y=0.0, count=1, max_area=1200.0)
    slot_pink_r = PinkCluster(x=0.25, y=0.0, count=1, max_area=1200.0)
    assert select_pink_pocket(narrow_grid, Pose2D(0.0, 0.0, 0.0), [slot_pink_l, slot_pink_r]) is None


def test_compute_pink_parking_goal_compensates_rear_axle_offset() -> None:
    """Goal base_link pose is shifted -0.1045 m along pocket heading so chassis center lands at pocket center."""
    pocket = PinkPocket(
        center_x=0.10,
        center_y=0.65,
        heading_yaw=0.0,
        length_m=0.44,
        width_m=0.30,
        clearance_m=0.15,
    )
    goal = compute_pink_parking_goal(pocket, Pose2D(-0.30, 0.50, 0.0))
    assert goal.yaw == pytest.approx(0.0, abs=1e-6)
    assert goal.x == pytest.approx(0.10 - 0.1045, abs=1e-6)
    assert goal.y == pytest.approx(0.65, abs=1e-6)

    # Arbitrary angled pocket (heading_yaw = pi / 3)
    heading = math.pi / 3.0
    angled_pocket = PinkPocket(
        center_x=0.40,
        center_y=-0.40,
        heading_yaw=heading,
        length_m=0.48,
        width_m=0.30,
        clearance_m=0.15,
    )
    angled_goal = compute_pink_parking_goal(angled_pocket, Pose2D(0.0, -0.50, 0.0))
    # Verify chassis geometric center (base_link + 0.1045 * [cos, sin]) coincides with pocket center
    chassis_cx = angled_goal.x + 0.1045 * math.cos(angled_goal.yaw)
    chassis_cy = angled_goal.y + 0.1045 * math.sin(angled_goal.yaw)
    assert chassis_cx == pytest.approx(angled_pocket.center_x, abs=1e-6)
    assert chassis_cy == pytest.approx(angled_pocket.center_y, abs=1e-6)


def test_cross_lap_pink_clustering_and_direct_park_pink_completion() -> None:
    """Cross-lap PINK detections cluster in map frame, pick narrower pocket, compensate 0.1045 m, and complete directly."""
    grid, pink_a, (pink_b1, pink_b2) = _make_corridor_grid_with_pockets(
        pocket_a_length_m=0.70,
        pocket_b_length_m=0.44,
        pocket_width_m=0.30,
    )
    sm = MissionStateMachine()
    lap_poses = _drive_ccw_lap_poses(steps_per_leg=10)
    now = _start_mission_and_finish_init(
        sm, grid, lap_poses[0], target_laps=2, visual_events_enabled=True
    )

    # Drive 2 laps, feeding repeated noisy PINK 3D detections on Lap 1 and Lap 2,
    # plus a 2D-only PINK detection (has_3d_point=False) which must not create a map cluster.
    park_outputs = []
    finish_stop_outputs = []
    for lap_idx in range(2):
        jitter = 0.04 if lap_idx == 0 else -0.04
        for step_idx, pose in enumerate(lap_poses[1:]):
            now += 0.40
            dets: list[DetectionItem] = []
            if step_idx == 5:
                dets.append(
                    DetectionItem(
                        color='PINK',
                        area=1100.0,
                        azimuth_rad=-0.2,
                        has_3d_point=True,
                        map_x=pink_a.x + jitter,
                        map_y=pink_a.y,
                    )
                )
            elif step_idx == 15:
                dets.append(
                    DetectionItem(
                        color='PINK',
                        area=1200.0,
                        azimuth_rad=0.1,
                        has_3d_point=True,
                        map_x=pink_b1.x + jitter,
                        map_y=pink_b1.y,
                    )
                )
                dets.append(
                    DetectionItem(
                        color='PINK',
                        area=1250.0,
                        azimuth_rad=0.2,
                        has_3d_point=True,
                        map_x=pink_b2.x + jitter,
                        map_y=pink_b2.y,
                    )
                )
            elif step_idx == 25:
                # 2D-only detection without 3D map coordinates
                dets.append(
                    DetectionItem(
                        color='PINK',
                        area=900.0,
                        azimuth_rad=0.0,
                        has_3d_point=False,
                        map_x=0.0,
                        map_y=0.0,
                    )
                )

            out = sm.step(
                now,
                grid=grid,
                pose=pose,
                safety=_healthy_safety(),
                detections=dets,
                nav_state=NAV_ACTIVE,
                reset_done=True,
            )
            if out.inner_state == INNER_PARK_PINK:
                park_outputs.append(out)
            if out.inner_state == INNER_FINISH_STOP:
                finish_stop_outputs.append(out)

    assert not finish_stop_outputs
    assert park_outputs
    first_park_out = park_outputs[0]
    assert first_park_out.completed_laps == 2
    assert first_park_out.outer_mode == OUTER_AUTONOMOUS
    assert first_park_out.inner_state == INNER_PARK_PINK
    assert first_park_out.goal_to_send is not None

    park_goal = first_park_out.goal_to_send
    # Selected pocket must be the narrower PINK+PINK pocket (on north wall, y > 0)
    assert park_goal.y > 0.80
    # Verify 0.1045 m rear-axle compensation relative to the pocket center (~0.00, 1.05)
    expected_cx = 0.5 * (pink_b1.x + pink_b2.x)
    chassis_cx = park_goal.x + 0.1045 * math.cos(park_goal.yaw)
    chassis_cy = park_goal.y + 0.1045 * math.sin(park_goal.yaw)
    assert chassis_cx == pytest.approx(expected_cx, abs=0.05)
    assert chassis_cy == pytest.approx(1.05, abs=0.05)

    # Dock inside PARK_PINK far from start_gate (-0.50, -0.50): must complete directly
    # to IDLE ("COMPLETED") without transitioning through FINISH_STOP.
    now += 0.5
    docked_pose = Pose2D(park_goal.x, park_goal.y, park_goal.yaw)
    done_out = sm.step(
        now,
        grid=grid,
        pose=docked_pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_SUCCEEDED,
        reset_done=True,
    )
    assert done_out.outer_mode == OUTER_IDLE
    assert done_out.inner_state == INNER_NONE
    assert done_out.stop_reason == 'COMPLETED'


def test_fallback_to_finish_stop_when_visual_disabled_or_no_pink_cluster() -> None:
    """When visual_events_enabled=False or no PINK cluster exists, lap completion enters FINISH_STOP."""
    grid, pink_a, (pink_b1, pink_b2) = _make_corridor_grid_with_pockets()
    lap_poses = _drive_ccw_lap_poses(steps_per_leg=10)

    # Case A: visual_events_enabled=False even though PINK detections are present
    sm_disabled = MissionStateMachine()
    now = _start_mission_and_finish_init(
        sm_disabled, grid, lap_poses[0], target_laps=1, visual_events_enabled=False
    )
    # Drive up to (-0.50, 0.00) (outside start_gate_radius=0.40 m), then approach
    # start_gate (-0.50, -0.50, 0.0) from (-0.75, -0.50, 0.0) so it enters FINISH_STOP.
    for idx, pose in enumerate(lap_poses[1:35]):
        now += 0.40
        dets = (
            [
                DetectionItem(
                    color='PINK',
                    area=1200.0,
                    azimuth_rad=0.0,
                    has_3d_point=True,
                    map_x=pink_a.x,
                    map_y=pink_a.y,
                )
            ]
            if idx == 5
            else []
        )
        sm_disabled.step(
            now,
            grid=grid,
            pose=pose,
            safety=_healthy_safety(),
            detections=dets,
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
    now += 0.40
    out_finish_stop = sm_disabled.step(
        now,
        grid=grid,
        pose=Pose2D(-0.75, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_finish_stop.completed_laps == 1
    assert out_finish_stop.inner_state == INNER_FINISH_STOP

    now += 0.40
    out_done_a = sm_disabled.step(
        now,
        grid=grid,
        pose=Pose2D(-0.50, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_SUCCEEDED,
        reset_done=True,
    )
    assert out_done_a.outer_mode == OUTER_IDLE
    assert out_done_a.stop_reason == 'COMPLETED'

    # Case B: visual_events_enabled=True, but no 3D PINK cluster was ever observed
    sm_no_pink = MissionStateMachine()
    now = _start_mission_and_finish_init(
        sm_no_pink, grid, lap_poses[0], target_laps=1, visual_events_enabled=True
    )
    for pose in lap_poses[1:35]:
        now += 0.40
        sm_no_pink.step(
            now,
            grid=grid,
            pose=pose,
            safety=_healthy_safety(),
            detections=(),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
    now += 0.40
    out_finish_stop_b = sm_no_pink.step(
        now,
        grid=grid,
        pose=Pose2D(-0.75, -0.50, 0.0),
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ACTIVE,
        reset_done=True,
    )
    assert out_finish_stop_b.completed_laps == 1
    assert out_finish_stop_b.inner_state == INNER_FINISH_STOP
