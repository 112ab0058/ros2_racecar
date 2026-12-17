"""Independent black-box Seam 3 verification tests for Ticket 08.

Covers:
1. Narrow 0.38 m lane adaptive wall_margin_m relaxation down to 0.13 m floor.
2. CORNER_MANEUVER entry from {CRUISE_LAP, PASS_RED_RIGHT, PASS_GREEN_LEFT, PARK_PINK}
   on tight forward clearance + sharp turn + (NAV_ABORTED or short stall), and
   restoration of previous inner_state once the 0.18-0.30 m known-free rear pose is reached.
3. Blind-spot safety (#PHY-02): strictly rejects -1 unknown and >=50 occupied cells;
   latches ESTOP ("CORNER_TRAPPED") when no known-free rear pose exists.
4. Retry exhaustion: exceeding max_corner_maneuvers latches ESTOP ("CORNER_TRAPPED").
5. Architectural & traceability compliance: # Ref annotations, zero _Avoid_ terms,
   zero rclpy in pure core, zero cross-package internal imports, zero cv_bridge/gradio.
"""

from __future__ import annotations

import ast
import math
from pathlib import Path

import numpy as np
import pytest

from r550_mission.rolling_goal import (
    CHASSIS_HALF_WIDTH_FLOOR_M,
    CORNER_REVERSE_MAX_DIST_M,
    CORNER_REVERSE_MIN_DIST_M,
    KNOWN_FREE_MAX_OCCUPANCY,
    OccupancyGridSnapshot,
    Pose2D,
    compute_corner_reverse_pose,
    compute_effective_wall_margin_m,
    compute_rolling_goal,
)
from r550_mission.state_machine import (
    INNER_CORNER_MANEUVER,
    INNER_CRUISE_LAP,
    INNER_PARK_PINK,
    INNER_PASS_GREEN_LEFT,
    INNER_PASS_RED_RIGHT,
    NAV_ABORTED,
    NAV_ACTIVE,
    NAV_IDLE,
    NAV_SUCCEEDED,
    OUTER_AUTONOMOUS,
    OUTER_ESTOP,
    DetectionItem,
    MissionStateMachine,
    SafetySnapshot,
)

# Ref: docs/REFERENCE.md#HW-TRACK (0.38 m minimum compatible lane width, 0.13 m half-width floor)
TRACK_MIN_LANE_WIDTH_M = 0.38
TRACK_ADAPTIVE_THRESHOLD_M = 0.45
TRACK_HALF_WIDTH_FLOOR_M = 0.13

# Ref: docs/PHYSICAL_DEFECTS.md#PHY-02 (rear blind spot; known-free 0..49 only)
REAR_REVERSE_MIN_M = 0.18
REAR_REVERSE_MAX_M = 0.30

MISSION_PKG_ROOT = Path(__file__).resolve().parents[1]
MISSION_CODE_DIR = MISSION_PKG_ROOT / 'r550_mission'


def _healthy_safety() -> SafetySnapshot:
    return SafetySnapshot(
        mode=OUTER_AUTONOMOUS,
        block_reason='NONE',
        authorized=True,
        estop_latched=False,
        low_voltage_tripped=False,
    )


def _make_straight_corridor_grid(
    lane_width_m: float,
    *,
    length_m: float = 2.4,
    resolution: float = 0.01,
) -> OccupancyGridSnapshot:
    """Create a horizontal straight corridor centered on y=0 with exact interior lane_width_m."""
    half_w = lane_width_m / 2.0
    width = int(round((length_m + 0.40) / resolution))
    height = int(round((lane_width_m + 0.60) / resolution))
    ox = -0.60
    oy = -(height * resolution) / 2.0
    data = np.full((height, width), -1, dtype=np.int8)

    xs = ox + (np.arange(width) + 0.5) * resolution
    ys = oy + (np.arange(height) + 0.5) * resolution
    gx, gy = np.meshgrid(xs, ys)

    in_x = (gx >= -0.40) & (gx <= length_m - 0.40)
    in_lane = in_x & (np.abs(gy) < half_w)
    wall = in_x & (np.abs(gy) >= half_w) & (np.abs(gy) <= half_w + 0.08)
    end_cap = (gx > length_m - 0.40) & (gx <= length_m - 0.34) & (np.abs(gy) <= half_w + 0.08)
    back_cap = (gx < -0.40) & (gx >= -0.46) & (np.abs(gy) <= half_w + 0.08)

    data[in_lane] = 0
    data[wall | end_cap | back_cap] = 100
    return OccupancyGridSnapshot(
        width=width,
        height=height,
        resolution=resolution,
        origin_x=ox,
        origin_y=oy,
        data=data,
    )


def _make_corner_trap_grid(
    *,
    rear_fill: int = 0,
    rear_left_free: bool = False,
    resolution: float = 0.02,
) -> OccupancyGridSnapshot:
    """Build an L-shaped corner at robot pose (0, 0, yaw=0) with tight forward wall and sharp left turn.

    - Forward wall at x = +0.26 m (< 0.40 m tight forward clearance).
    - Sharp left (+y) exit corridor open for y > 0, x in [-0.25, +0.25].
    - Rear corridor x in [-0.60, 0.0], y in [-0.25, +0.25] filled with `rear_fill`.
    - Optionally carves a known-free (0) pocket behind-left when rear_left_free=True.
    """
    width = 100
    height = 100
    ox = -1.0
    oy = -1.0
    data = np.full((height, width), -1, dtype=np.int8)

    xs = ox + (np.arange(width) + 0.5) * resolution
    ys = oy + (np.arange(height) + 0.5) * resolution
    gx, gy = np.meshgrid(xs, ys)

    # Known-free junction around robot and left turn exit (+y)
    junction = (gx >= -0.04) & (gx <= 0.24) & (gy >= -0.22) & (gy <= 0.22)
    left_exit = (gx >= -0.22) & (gx <= 0.24) & (gy >= 0.0) & (gy <= 0.90)
    data[junction | left_exit] = 0

    # Rear region x in [-0.60, -0.04), y in [-0.22, +0.22]
    rear_zone = (gx >= -0.60) & (gx < -0.04) & (gy >= -0.22) & (gy <= 0.22)
    data[rear_zone] = rear_fill

    if rear_left_free:
        # Carve a body-sized known-free rear-left pocket centered at (-0.20, 0.06)
        # overlapping junction (x >= -0.04) while keeping rear-right/far-rear unknown (-1).
        pocket = np.hypot(gx - (-0.20), gy - 0.06) <= 0.18
        data[pocket] = 0

    # Outer walls bounding the corner
    front_wall = (gx >= 0.24) & (gx <= 0.32) & (gy >= -0.30) & (gy <= 0.95)
    south_wall = (gx >= -0.65) & (gx <= 0.32) & (gy <= -0.22) & (gy >= -0.30)
    west_wall_x = -0.42 if rear_left_free else -0.22
    west_exit_wall = (gx <= west_wall_x) & (gx >= west_wall_x - 0.08) & (gy >= 0.22) & (gy <= 0.95)
    data[front_wall | south_wall | west_exit_wall] = 100

    return OccupancyGridSnapshot(
        width=width,
        height=height,
        resolution=resolution,
        origin_x=ox,
        origin_y=oy,
        data=data,
    )


def _init_machine_into_cruise(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    *,
    direction: str = 'ccw',
    visual_events_enabled: bool = False,
    target_laps: int = 2,
    max_corner_maneuvers: int = 3,
) -> tuple[MissionStateMachine, float]:
    sm = MissionStateMachine(
        max_corner_maneuvers=max_corner_maneuvers,
        goal_min_update_period_s=0.1,
    )
    ok, msg = sm.set_mode(
        OUTER_AUTONOMOUS,
        target_laps=target_laps,
        direction=direction,
        visual_events_enabled=visual_events_enabled,
    )
    assert ok, msg

    t = 1.0
    sm.step(
        t,
        grid=grid,
        pose=pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=False,
    )
    t += 0.2
    out = sm.step(
        t,
        grid=grid,
        pose=pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_IDLE,
        reset_done=True,
    )
    assert out.inner_state == INNER_CRUISE_LAP
    assert out.goal_to_send is not None
    return sm, t


# ---------------------------------------------------------------------------
# 1. Narrow 0.38 m lane adaptive wall_margin_m & forward goal generation
# ---------------------------------------------------------------------------


def test_narrow_038m_lane_relaxes_wall_margin_smoothly_to_013m_floor():
    """AC1: <0.45 m lane smoothly relaxes wall_margin_m down to 0.13 m floor and yields valid forward goals."""
    pose = Pose2D(0.0, 0.0, 0.0)
    configured_margin = 0.20

    wide_grid = _make_straight_corridor_grid(0.60)
    mid_grid = _make_straight_corridor_grid(0.415)
    narrow_grid = _make_straight_corridor_grid(TRACK_MIN_LANE_WIDTH_M)

    m_wide = compute_effective_wall_margin_m(wide_grid, pose, configured_margin)
    m_mid = compute_effective_wall_margin_m(mid_grid, pose, configured_margin)
    m_narrow = compute_effective_wall_margin_m(narrow_grid, pose, configured_margin)

    assert m_wide == pytest.approx(configured_margin, abs=1e-6)
    assert TRACK_HALF_WIDTH_FLOOR_M < m_mid < configured_margin
    assert m_narrow == pytest.approx(TRACK_HALF_WIDTH_FLOOR_M, abs=1e-6)
    assert CHASSIS_HALF_WIDTH_FLOOR_M == pytest.approx(TRACK_HALF_WIDTH_FLOOR_M, abs=1e-9)

    goal = compute_rolling_goal(
        narrow_grid,
        pose,
        direction='ccw',
        lookahead_m=0.70,
        wall_margin_m=configured_margin,
    )
    assert goal is not None
    assert goal.x > pose.x + 0.20
    assert abs(goal.y) < 0.08
    assert goal.clearance_m >= TRACK_HALF_WIDTH_FLOOR_M - 0.01
    assert goal.path_length_m > 0.0


def test_state_machine_advances_in_038m_narrow_lane_without_stalling():
    """AC1: MissionStateMachine.step() emits valid forward goals in a 0.38 m lane without ESTOP."""
    narrow_grid = _make_straight_corridor_grid(TRACK_MIN_LANE_WIDTH_M, length_m=3.0)
    sm, t = _init_machine_into_cruise(narrow_grid, Pose2D(0.0, 0.0, 0.0), direction='ccw')

    for step_idx in range(1, 6):
        t += 0.5
        pose = Pose2D(0.15 * step_idx, 0.0, 0.0)
        out = sm.step(
            t,
            grid=narrow_grid,
            pose=pose,
            safety=_healthy_safety(),
            detections=(),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
        assert out.outer_mode == OUTER_AUTONOMOUS
        assert out.inner_state == INNER_CRUISE_LAP
        assert out.stop_reason == ''


# ---------------------------------------------------------------------------
# 2. CORNER_MANEUVER entry & restoration across all 4 driving inner states
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    'target_inner_state',
    [
        INNER_CRUISE_LAP,
        INNER_PASS_RED_RIGHT,
        INNER_PASS_GREEN_LEFT,
        INNER_PARK_PINK,
    ],
)
def test_corner_maneuver_entry_and_restore_from_all_inner_states(target_inner_state: str):
    """AC2: Tight forward clearance + sharp turn + NAV_ABORTED enters CORNER_MANEUVER and restores inner_state."""
    corner_grid = _make_corner_trap_grid(rear_fill=0)
    pose = Pose2D(0.0, 0.0, 0.0)

    sm, t = _init_machine_into_cruise(
        corner_grid,
        pose,
        direction='ccw',
        visual_events_enabled=(target_inner_state != INNER_CRUISE_LAP),
        target_laps=1,
    )

    if target_inner_state == INNER_PASS_RED_RIGHT:
        t += 0.2
        out = sm.step(
            t,
            grid=corner_grid,
            pose=pose,
            safety=_healthy_safety(),
            detections=(DetectionItem(color='RED', area=1200.0, azimuth_rad=0.1),),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
        assert out.inner_state == INNER_PASS_RED_RIGHT
    elif target_inner_state == INNER_PASS_GREEN_LEFT:
        t += 0.2
        out = sm.step(
            t,
            grid=corner_grid,
            pose=pose,
            safety=_healthy_safety(),
            detections=(DetectionItem(color='GREEN', area=1200.0, azimuth_rad=-0.1),),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
        assert out.inner_state == INNER_PASS_GREEN_LEFT
    elif target_inner_state == INNER_PARK_PINK:
        # Drive a synthetic lap around start gate so completed_laps reaches target_laps=1,
        # then return to start gate with PINK detected -> transitions directly to PARK_PINK.
        res = 0.02
        data = np.full((100, 100), 0, dtype=np.int8)
        wide_grid = OccupancyGridSnapshot(100, 100, res, -1.0, -1.0, data)
        ring = [
            Pose2D(0.60, 0.0, 0.0),
            Pose2D(0.60, 0.70, math.pi / 2.0),
            Pose2D(-0.60, 0.70, math.pi),
            Pose2D(-0.60, -0.70, -math.pi / 2.0),
            Pose2D(0.0, -0.70, 0.0),
        ]
        for rp in ring:
            t += 0.5
            sm.step(
                t,
                grid=wide_grid,
                pose=rp,
                safety=_healthy_safety(),
                detections=(),
                nav_state=NAV_ACTIVE,
                reset_done=True,
            )
        t += 0.2
        out = sm.step(
            t,
            grid=corner_grid,
            pose=pose,
            safety=_healthy_safety(),
            detections=(DetectionItem(color='PINK', area=1500.0, azimuth_rad=0.0),),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
        assert out.inner_state == INNER_PARK_PINK

    # Trigger CORNER_MANEUVER via NAV_ABORTED at tight corner
    t += 0.2
    out_corner = sm.step(
        t,
        grid=corner_grid,
        pose=pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ABORTED,
        reset_done=True,
    )
    assert out_corner.outer_mode == OUTER_AUTONOMOUS
    assert out_corner.inner_state == INNER_CORNER_MANEUVER
    assert out_corner.goal_to_send is not None

    rear_goal = out_corner.goal_to_send
    rear_dist = math.hypot(rear_goal.x - pose.x, rear_goal.y - pose.y)
    assert REAR_REVERSE_MIN_M - 1e-6 <= rear_dist <= REAR_REVERSE_MAX_M + 1e-6
    # Behind robot (pose yaw=0 -> rear has dx < 0)
    assert rear_goal.x < pose.x
    # Strictly known-free cell (0..49)
    col, row = corner_grid.world_to_cell(rear_goal.x, rear_goal.y)
    assert corner_grid.in_bounds(col, row)
    assert 0 <= int(corner_grid.data[row, col]) <= KNOWN_FREE_MAX_OCCUPANCY

    # Reach the rear staging pose -> must restore exact previous inner_state
    t += 0.5
    reached_pose = Pose2D(rear_goal.x, rear_goal.y, rear_goal.yaw)
    out_restored = sm.step(
        t,
        grid=corner_grid,
        pose=reached_pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_SUCCEEDED,
        reset_done=True,
    )
    assert out_restored.outer_mode == OUTER_AUTONOMOUS
    assert out_restored.inner_state == target_inner_state


def test_corner_maneuver_triggers_on_short_stall_without_nav_abort():
    """AC2: Short stall (>= 2.0 s) at tight corner triggers CORNER_MANEUVER even while nav_state=ACTIVE."""
    corner_grid = _make_corner_trap_grid(rear_fill=0)
    pose = Pose2D(0.0, 0.0, 0.0)
    sm, t = _init_machine_into_cruise(corner_grid, pose, direction='ccw')

    # Robot stays stationary at tight corner for >= 2.0 s
    for _ in range(5):
        t += 0.5
        out = sm.step(
            t,
            grid=corner_grid,
            pose=pose,
            safety=_healthy_safety(),
            detections=(),
            nav_state=NAV_ACTIVE,
            reset_done=True,
        )
        if out.inner_state == INNER_CORNER_MANEUVER:
            break

    assert out.inner_state == INNER_CORNER_MANEUVER
    assert out.goal_to_send is not None
    dist = math.hypot(out.goal_to_send.x - pose.x, out.goal_to_send.y - pose.y)
    assert REAR_REVERSE_MIN_M - 1e-6 <= dist <= REAR_REVERSE_MAX_M + 1e-6


# ---------------------------------------------------------------------------
# 3. Blind-spot safety (#PHY-02): reject -1 unknown & >=50 occupied cells
# ---------------------------------------------------------------------------


def test_blind_spot_never_selects_unknown_or_occupied_rear_cells():
    """AC3: Rear -1 unknown / >=50 occupied cells are strictly rejected; picks only 0..49 known-free."""
    pose = Pose2D(0.0, 0.0, 0.0)

    # All rear cells unknown (-1) -> must return None
    unknown_rear_grid = _make_corner_trap_grid(rear_fill=-1, rear_left_free=False)
    assert compute_corner_reverse_pose(unknown_rear_grid, pose, turn_sign=1.0) is None

    # All rear cells occupied (100) -> must return None
    occupied_rear_grid = _make_corner_trap_grid(rear_fill=100, rear_left_free=False)
    assert compute_corner_reverse_pose(occupied_rear_grid, pose, turn_sign=1.0) is None

    # Straight-back is unknown (-1) except a known-free rear-left pocket -> must only pick known-free
    partial_rear_grid = _make_corner_trap_grid(rear_fill=-1, rear_left_free=True)
    rear_pose = compute_corner_reverse_pose(partial_rear_grid, pose, turn_sign=1.0)
    assert rear_pose is not None
    assert CORNER_REVERSE_MIN_DIST_M - 1e-6 <= math.hypot(rear_pose.x, rear_pose.y) <= CORNER_REVERSE_MAX_DIST_M + 1e-6
    col, row = partial_rear_grid.world_to_cell(rear_pose.x, rear_pose.y)
    assert 0 <= int(partial_rear_grid.data[row, col]) <= KNOWN_FREE_MAX_OCCUPANCY


def test_state_machine_latches_estop_corner_trapped_when_rear_is_unknown():
    """AC3: When rear cells are -1 unknown, CORNER_MANEUVER trigger latches ESTOP ('CORNER_TRAPPED')."""
    trapped_grid = _make_corner_trap_grid(rear_fill=-1, rear_left_free=False)
    pose = Pose2D(0.0, 0.0, 0.0)
    sm, t = _init_machine_into_cruise(trapped_grid, pose, direction='ccw')

    t += 0.2
    out = sm.step(
        t,
        grid=trapped_grid,
        pose=pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ABORTED,
        reset_done=True,
    )
    assert out.outer_mode == OUTER_ESTOP
    assert out.stop_reason == 'CORNER_TRAPPED'
    assert out.cancel_nav_goal is True


# ---------------------------------------------------------------------------
# 4. Retry exhaustion: exceeding max_corner_maneuvers latches ESTOP
# ---------------------------------------------------------------------------


def test_exceeding_max_corner_maneuvers_latches_estop_corner_trapped():
    """AC4: Exceeding max_corner_maneuvers latches ESTOP ('CORNER_TRAPPED')."""
    corner_grid = _make_corner_trap_grid(rear_fill=0)
    pose = Pose2D(0.0, 0.0, 0.0)
    sm, t = _init_machine_into_cruise(
        corner_grid, pose, direction='ccw', max_corner_maneuvers=2
    )

    for attempt in range(1, 3):
        t += 0.2
        out_enter = sm.step(
            t,
            grid=corner_grid,
            pose=pose,
            safety=_healthy_safety(),
            detections=(),
            nav_state=NAV_ABORTED,
            reset_done=True,
        )
        assert out_enter.inner_state == INNER_CORNER_MANEUVER, f'attempt {attempt}'
        assert out_enter.goal_to_send is not None

        t += 0.4
        out_exit = sm.step(
            t,
            grid=corner_grid,
            pose=Pose2D(out_enter.goal_to_send.x, out_enter.goal_to_send.y, out_enter.goal_to_send.yaw),
            safety=_healthy_safety(),
            detections=(),
            nav_state=NAV_SUCCEEDED,
            reset_done=True,
        )
        assert out_exit.inner_state == INNER_CRUISE_LAP

    # 3rd attempt exceeds max_corner_maneuvers=2 -> must latch ESTOP ("CORNER_TRAPPED")
    t += 0.2
    out_exhausted = sm.step(
        t,
        grid=corner_grid,
        pose=pose,
        safety=_healthy_safety(),
        detections=(),
        nav_state=NAV_ABORTED,
        reset_done=True,
    )
    assert out_exhausted.outer_mode == OUTER_ESTOP
    assert out_exhausted.stop_reason == 'CORNER_TRAPPED'
    assert out_exhausted.cancel_nav_goal is True


# ---------------------------------------------------------------------------
# 5. Architectural, Ref-tag, and Glossary compliance checks
# ---------------------------------------------------------------------------


def test_ticket08_ref_annotations_glossary_and_purity_invariants():
    """AC5: Verify # Ref tags, zero _Avoid_ terms, zero rclpy in pure core, zero cross-pkg imports."""
    rolling_text = (MISSION_CODE_DIR / 'rolling_goal.py').read_text(encoding='utf-8')
    sm_text = (MISSION_CODE_DIR / 'state_machine.py').read_text(encoding='utf-8')
    yaml_text = (MISSION_PKG_ROOT / 'config' / 'mission.yaml').read_text(encoding='utf-8')
    combined = rolling_text + '\n' + sm_text + '\n' + yaml_text

    # Required # Ref annotations
    assert '# Ref: docs/REFERENCE.md#HW-TRACK' in rolling_text
    assert '# Ref: docs/PHYSICAL_DEFECTS.md#PHY-08' in rolling_text
    assert '# Ref: docs/PHYSICAL_DEFECTS.md#PHY-02' in rolling_text

    # Zero _Avoid_ glossary terms across r550_mission Python & config files
    avoid_terms = (
        '執行目錄',
        '開發工作區',
        '運動控制器',
        'AI 駕駛',
        '定點巡航',
        '離線預先建圖',
        '視覺直接控車',
        '原地旋轉脫困',
        '盲目開環倒車',
        '緊急煞車腳本',
        '統一控制台',
        '多席位搶佔式遙控頁',
        '獨立重複訂閱之第二橋接程序',
        '具控車權限之監控頁',
        '視覺語言規劃器',
    )
    for term in avoid_terms:
        assert term not in combined, f'Forbidden _Avoid_ term found: {term}'

    # Pure core must have zero rclpy, cv_bridge, gradio, or cross-package imports
    other_pkgs = {
        'r550_base',
        'r550_lidar',
        'r550_sim',
        'r550_navigation',
        'r550_web',
        'r550_vlm',
        'r550_hsv',
        'r550_fusion',
        'r550_bringup',
    }
    for py_path in (MISSION_CODE_DIR / 'rolling_goal.py', MISSION_CODE_DIR / 'state_machine.py'):
        tree = ast.parse(py_path.read_text(encoding='utf-8'), filename=str(py_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                names = [alias.name.split('.')[0] for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module:
                names = [node.module.split('.')[0]]
            else:
                continue
            for root_mod in names:
                assert root_mod != 'rclpy', f'rclpy imported in pure core {py_path.name}'
                assert root_mod not in {'cv_bridge', 'gradio'}, f'Forbidden import {root_mod}'
                assert root_mod not in other_pkgs, f'Cross-package import {root_mod} in {py_path.name}'
