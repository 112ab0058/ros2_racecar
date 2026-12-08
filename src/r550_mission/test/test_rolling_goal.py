"""Tests for pure-Python corridor direction detection and rolling goal generation."""

from __future__ import annotations

import math

import numpy as np
import pytest

from r550_mission.rolling_goal import (
    OccupancyGridSnapshot,
    Pose2D,
    VisualTarget,
    compute_rolling_goal,
    detect_open_direction,
)


def _make_track_grid(
    *,
    partial_max_y: float | None = None,
    unknown_outside: bool = True,
    origin_shift: tuple[float, float] = (0.0, 0.0),
) -> OccupancyGridSnapshot:
    """Build a synthetic 1.60x1.60 m R550 track grid (0.40x0.40 m island, 0.60 m lanes)."""
    res = 0.02
    width = 100
    height = 100
    ox = -1.0 + origin_shift[0]
    oy = -1.0 + origin_shift[1]
    data = np.full((height, width), -1 if unknown_outside else 0, dtype=np.int8)

    xs = ox + (np.arange(width) + 0.5) * res - origin_shift[0]
    ys = oy + (np.arange(height) + 0.5) * res - origin_shift[1]
    gx, gy = np.meshgrid(xs, ys)

    in_field = (np.abs(gx) <= 0.80) & (np.abs(gy) <= 0.80)
    in_island = (np.abs(gx) <= 0.20) & (np.abs(gy) <= 0.20)
    outer_wall = ((np.abs(gx) >= 0.80) & (np.abs(gx) <= 0.86) & (np.abs(gy) <= 0.86)) | (
        (np.abs(gy) >= 0.80) & (np.abs(gy) <= 0.86) & (np.abs(gx) <= 0.86)
    )
    island_wall = in_island & ((np.abs(gx) >= 0.16) | (np.abs(gy) >= 0.16))

    data[in_field & ~in_island] = 0
    data[outer_wall | island_wall] = 100

    if partial_max_y is not None:
        data[gy > partial_max_y] = -1

    return OccupancyGridSnapshot(
        width=width,
        height=height,
        resolution=res,
        origin_x=ox,
        origin_y=oy,
        data=data,
    )


def _min_wall_distance(grid: OccupancyGridSnapshot, x: float, y: float) -> float:
    occ_y, occ_x = np.where(grid.data >= 50)
    if len(occ_x) == 0:
        return float('inf')
    wx = grid.origin_x + (occ_x + 0.5) * grid.resolution
    wy = grid.origin_y + (occ_y + 0.5) * grid.resolution
    return float(np.min(np.hypot(wx - x, wy - y)))


def test_detect_open_direction_ccw_and_cw_on_full_and_partial_maps():
    full_grid = _make_track_grid()
    partial_grid = _make_track_grid(partial_max_y=0.25)

    # South lane facing east (+x) -> turns left (north) => CCW
    assert detect_open_direction(full_grid, Pose2D(-0.60, -0.50, 0.0)) == 'ccw'
    assert detect_open_direction(full_grid, Pose2D(0.0, -0.50, 0.0)) == 'ccw'
    assert detect_open_direction(partial_grid, Pose2D(-0.60, -0.50, 0.0)) == 'ccw'

    # South lane facing west (-x) -> turns right (north) => CW
    assert detect_open_direction(full_grid, Pose2D(0.60, -0.50, math.pi)) == 'cw'
    assert detect_open_direction(full_grid, Pose2D(0.0, -0.50, math.pi)) == 'cw'
    assert detect_open_direction(partial_grid, Pose2D(0.55, -0.50, math.pi)) == 'cw'

    # East lane facing north (+y) -> turns left (west) => CCW
    assert detect_open_direction(full_grid, Pose2D(0.50, -0.40, math.pi / 2)) == 'ccw'
    # West lane facing north (+y) -> turns right (east) => CW
    assert detect_open_direction(full_grid, Pose2D(-0.50, -0.40, math.pi / 2)) == 'cw'

    # Explicit override is always respected
    assert detect_open_direction(full_grid, Pose2D(-0.60, -0.50, 0.0), requested='cw') == 'cw'
    assert detect_open_direction(full_grid, Pose2D(0.60, -0.50, math.pi), requested='ccw') == 'ccw'


def test_rolling_goal_follows_centerline_around_ccw_and_cw_corners():
    grid = _make_track_grid()

    # Approaching SE corner in CCW -> goal turns into east lane (+y)
    goal_ccw = compute_rolling_goal(
        grid, Pose2D(0.0, -0.50, 0.0), direction='ccw', lookahead_m=0.85, wall_margin_m=0.16
    )
    assert goal_ccw is not None
    assert goal_ccw.x > 0.25
    assert goal_ccw.y > -0.35  # turned north past the corner
    assert abs(goal_ccw.yaw - math.pi / 2.0) < 0.45
    assert _min_wall_distance(grid, goal_ccw.x, goal_ccw.y) >= 0.16

    # Approaching SW corner in CW -> goal turns into west lane (+y)
    goal_cw = compute_rolling_goal(
        grid, Pose2D(0.0, -0.50, math.pi), direction='cw', lookahead_m=0.85, wall_margin_m=0.16
    )
    assert goal_cw is not None
    assert goal_cw.x < -0.25
    assert goal_cw.y > -0.35  # turned north past the corner
    assert abs(goal_cw.yaw - math.pi / 2.0) < 0.45
    assert _min_wall_distance(grid, goal_cw.x, goal_cw.y) >= 0.16


def test_rolling_goal_handles_partial_slam_map_and_shifted_origin():
    # Shifted origin (like slam_toolbox starting at robot spawn) + unknown beyond y=0.05
    shift = (0.60, 0.55)
    partial_grid = _make_track_grid(partial_max_y=0.05, origin_shift=shift)
    # Put an unknown blind-spot patch directly under the robot
    c0, r0 = partial_grid.world_to_cell(-0.20 + shift[0], -0.50 + shift[1])
    partial_grid.data[r0 - 2 : r0 + 3, c0 - 2 : c0 + 3] = -1

    pose = Pose2D(-0.20 + shift[0], -0.50 + shift[1], 0.0)
    goal = compute_rolling_goal(
        partial_grid, pose, direction='ccw', lookahead_m=0.85, wall_margin_m=0.16
    )
    assert goal is not None
    # Must advance forward into east corner (within explored region y <= 0.05 + shift)
    assert goal.x > 0.20 + shift[0]
    assert goal.y <= 0.06 + shift[1]
    assert _min_wall_distance(partial_grid, goal.x, goal.y) >= 0.16


def test_rolling_goal_breaks_t_junction_by_direction():
    # T-junction: corridor goes east (+x) then opens both north (CCW) and south (CW)
    res = 0.02
    data = np.full((100, 100), 100, dtype=np.int8)
    xs = -1.0 + (np.arange(100) + 0.5) * res
    ys = -1.0 + (np.arange(100) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)
    # Stem: x in [-0.8, 0.2], y in [-0.3, 0.3]; Crossbar: x in [0.2, 0.8], y in [-0.8, 0.8]
    stem = (gx >= -0.80) & (gx <= 0.20) & (np.abs(gy) <= 0.30)
    cross = (gx >= 0.20) & (gx <= 0.80) & (np.abs(gy) <= 0.80)
    data[stem | cross] = 0
    grid = OccupancyGridSnapshot(100, 100, res, -1.0, -1.0, data)

    pose = Pose2D(-0.10, 0.0, 0.0)
    goal_ccw = compute_rolling_goal(grid, pose, direction='ccw', lookahead_m=0.85, wall_margin_m=0.16)
    goal_cw = compute_rolling_goal(grid, pose, direction='cw', lookahead_m=0.85, wall_margin_m=0.16)
    assert goal_ccw is not None and goal_cw is not None
    assert goal_ccw.y > 0.15  # left branch
    assert goal_cw.y < -0.15  # right branch


def test_rolling_goal_visual_offsets_preserve_wall_clearance():
    grid = _make_track_grid()
    pose = Pose2D(-0.50, -0.50, 0.0)  # south lane facing east

    base = compute_rolling_goal(grid, pose, direction='ccw', lookahead_m=0.85, wall_margin_m=0.15)
    assert base is not None

    # PASS_RED_RIGHT with 3D map_point on centerline -> shifts right (-y) while staying >= 0.15 m from wall
    red_3d = compute_rolling_goal(
        grid,
        pose,
        direction='ccw',
        lookahead_m=0.85,
        wall_margin_m=0.15,
        visual_offset=VisualTarget(mode='PASS_RED_RIGHT', has_3d_point=True, map_x=0.10, map_y=-0.50),
    )
    assert red_3d is not None
    assert red_3d.y < -0.52
    assert _min_wall_distance(grid, red_3d.x, red_3d.y) >= 0.15

    # PASS_GREEN_LEFT with azimuth fallback -> shifts left (+y) while staying >= 0.15 m from island
    green_az = compute_rolling_goal(
        grid,
        pose,
        direction='ccw',
        lookahead_m=0.85,
        wall_margin_m=0.15,
        visual_offset=VisualTarget(mode='PASS_GREEN_LEFT', azimuth_rad=0.1, has_3d_point=False),
    )
    assert green_az is not None
    assert green_az.y > base.y + 0.04
    assert _min_wall_distance(grid, green_az.x, green_az.y) >= 0.15

    # PARK_PINK with 3D map_point -> targets pink parking zone safely
    pink_3d = compute_rolling_goal(
        grid,
        pose,
        direction='ccw',
        lookahead_m=0.85,
        wall_margin_m=0.15,
        visual_offset=VisualTarget(mode='PARK_PINK', has_3d_point=True, map_x=0.05, map_y=-0.48),
    )
    assert pink_3d is not None
    assert math.hypot(pink_3d.x - 0.05, pink_3d.y - (-0.48)) < 0.08
    assert _min_wall_distance(grid, pink_3d.x, pink_3d.y) >= 0.15

