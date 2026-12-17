"""Pure-Python occupancy-grid corridor direction detection and rolling goal planner."""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from typing import Sequence

import numpy as np

VALID_DIRECTIONS = frozenset({'auto', 'ccw', 'cw'})
RESOLVED_DIRECTIONS = frozenset({'ccw', 'cw'})

VISUAL_NONE = 'NONE'
VISUAL_RED_RIGHT = 'PASS_RED_RIGHT'
VISUAL_GREEN_LEFT = 'PASS_GREEN_LEFT'
VISUAL_PARK_PINK = 'PARK_PINK'

# Ref: docs/REFERENCE.md#HW-TRACK (0.38-0.39 m narrow lane compatibility; 0.13 m half-width floor)
# Ref: docs/PHYSICAL_DEFECTS.md#PHY-08 (adaptive wall margin floor for narrow black-foam lanes)
CHASSIS_HALF_WIDTH_FLOOR_M = 0.13
NARROW_CORRIDOR_THRESHOLD_M = 0.45
NARROW_CORRIDOR_FLOOR_WIDTH_M = 0.38

# Ref: docs/PHYSICAL_DEFECTS.md#PHY-02 (168-222 deg rear lidar blind spot: only known-free 0..49 cells)
# Ref: docs/adr/0005-reeds-shepp-and-known-free-corner-reverse-maneuver.md (bounded reverse distance & pre-orient)
KNOWN_FREE_MAX_OCCUPANCY = 49
CORNER_REVERSE_MIN_DIST_M = 0.18
CORNER_REVERSE_MAX_DIST_M = 0.30
CORNER_PRE_ORIENT_RAD = 0.35

# Ref: docs/REFERENCE.md#HW-GEOM (rear axle to chassis geometric center offset)
# Ref: docs/PHYSICAL_DEFECTS.md#PHY-15 (compensate rear-axle origin so chassis center sits in pocket)
REAR_AXLE_TO_CHASSIS_CENTER_M = 0.1045

# Ref: docs/REFERENCE.md#HW-TRACK (pink pocket must fit 0.271 m x 0.190 m chassis)
POCKET_MIN_LENGTH_M = 0.30
POCKET_MAX_LENGTH_M = 0.90
POCKET_MIN_WIDTH_M = 0.22

# Ref: docs/REFERENCE.md#HW-TRACK (spatial clustering radius for deduplicating cross-lap PINK 3D observations)
PINK_CLUSTER_RADIUS_M = 0.25
DIVIDER_SKIP_MAX_M = 0.14


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians to (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


@dataclass(frozen=True, slots=True)
class Pose2D:
    """2D pose in map coordinates (meters, radians)."""

    x: float
    y: float
    yaw: float


@dataclass(frozen=True, slots=True)
class RollingGoal:
    """Computed rolling lookahead goal in map frame."""

    x: float
    y: float
    yaw: float
    clearance_m: float
    path_length_m: float


@dataclass(frozen=True, slots=True)
class VisualTarget:
    """Visual event target passed from mission state machine to rolling goal."""

    mode: str  # PASS_RED_RIGHT | PASS_GREEN_LEFT | PARK_PINK
    azimuth_rad: float = 0.0
    has_3d_point: bool = False
    map_x: float = 0.0
    map_y: float = 0.0
    lateral_shift_m: float = 0.13


@dataclass(frozen=True, slots=True)
class PinkCluster:
    """Clustered 3D PINK divider landmark in map coordinates."""

    x: float
    y: float
    count: int = 1
    max_area: float = 0.0


@dataclass(frozen=True, slots=True)
class PinkPocket:
    """Valid parking pocket bounded by a PINK divider and a wall or second PINK divider."""

    center_x: float
    center_y: float
    heading_yaw: float
    length_m: float
    width_m: float
    clearance_m: float


@dataclass(slots=True)
class OccupancyGridSnapshot:
    """Lightweight occupancy grid container decoupled from ROS nav_msgs/OccupancyGrid."""

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: np.ndarray  # shape (height, width), int8/int16: -1 unknown, 0..49 free, >=50 occupied

    def __post_init__(self) -> None:
        arr = np.asarray(self.data)
        if arr.ndim == 1:
            arr = arr.reshape((self.height, self.width))
        elif arr.shape != (self.height, self.width):
            raise ValueError(
                f'Grid data shape {arr.shape} does not match ({self.height}, {self.width})'
            )
        if self.resolution <= 0.0:
            raise ValueError('Grid resolution must be > 0')
        self.data = arr

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        """Convert world (x, y) meters to (col, row) grid indices."""
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        return col, row

    def cell_to_world(self, col: int, row: int) -> tuple[float, float]:
        """Convert (col, row) grid indices to world (x, y) cell center in meters."""
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, col: int, row: int) -> bool:
        """Return True if (col, row) lies within the grid."""
        return 0 <= col < self.width and 0 <= row < self.height


def compute_wall_distance_m(
    occupied: np.ndarray,
    resolution: float,
    max_radius_m: float = 0.60,
) -> np.ndarray:
    """Compute exact Euclidean distance in meters to nearest occupied cell up to max_radius_m."""
    height, width = occupied.shape
    if not np.any(occupied):
        return np.full((height, width), float('inf'), dtype=np.float32)

    inf_cells = float(max(width, height) * 2 + 10)
    dx = np.where(occupied, 0.0, inf_cells).astype(np.float32)
    for col in range(1, width):
        dx[:, col] = np.minimum(dx[:, col], dx[:, col - 1] + 1.0)
    for col in range(width - 2, -1, -1):
        dx[:, col] = np.minimum(dx[:, col], dx[:, col + 1] + 1.0)

    dx2 = dx * dx
    best2 = dx2.copy()
    max_r = max(1, int(math.ceil(max_radius_m / resolution)))
    for dy in range(1, max_r + 1):
        dy2 = float(dy * dy)
        if dy < height:
            best2[dy:, :] = np.minimum(best2[dy:, :], dx2[:-dy, :] + dy2)
            best2[:-dy, :] = np.minimum(best2[:-dy, :], dx2[dy:, :] + dy2)

    return np.sqrt(best2) * float(resolution)


def _cast_openness_m(
    grid: OccupancyGridSnapshot,
    start_x: float,
    start_y: float,
    angle: float,
    *,
    max_dist_m: float = 1.8,
    occupied_threshold: int = 50,
    unknown_weight: float = 0.35,
) -> float:
    """Measure openness along a ray, stopping at occupied walls and discounting unknown cells."""
    step = max(0.01, 0.5 * grid.resolution)
    cos_a = math.cos(angle)
    sin_a = math.sin(angle)
    score = 0.0
    dist = step
    while dist <= max_dist_m:
        px = start_x + dist * cos_a
        py = start_y + dist * sin_a
        col, row = grid.world_to_cell(px, py)
        if not grid.in_bounds(col, row):
            break
        val = int(grid.data[row, col])
        if val >= occupied_threshold:
            break
        if val >= 0:
            score += step
        else:
            score += unknown_weight * step
        dist += step
    return score


def _cast_free_distance_m(
    grid: OccupancyGridSnapshot,
    start_x: float,
    start_y: float,
    angle: float,
    *,
    max_dist_m: float = 2.0,
    occupied_threshold: int = 50,
) -> float:
    """Return distance along ray until hitting an occupied cell or boundary."""
    step = max(0.01, 0.5 * grid.resolution)
    cos_a = math.cos(angle)
    sin_a = math.sin(angle)
    dist = step
    while dist <= max_dist_m:
        px = start_x + dist * cos_a
        py = start_y + dist * sin_a
        col, row = grid.world_to_cell(px, py)
        if not grid.in_bounds(col, row):
            return dist - step
        if int(grid.data[row, col]) >= occupied_threshold:
            return dist - step
        dist += step
    return max_dist_m


def detect_open_direction(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    *,
    requested: str = 'auto',
    occupied_threshold: int = 50,
) -> str:
    """Resolve lap direction ('ccw' or 'cw') from requested override or corridor geometry."""
    req = requested.strip().lower()
    if req in RESOLVED_DIRECTIONS:
        return req
    if req not in VALID_DIRECTIONS:
        raise ValueError(f'Invalid direction {requested!r}; expected auto, ccw, or cw')

    fwd_dist = _cast_free_distance_m(
        grid, pose.x, pose.y, pose.yaw, max_dist_m=2.0, occupied_threshold=occupied_threshold
    )
    probe_base = max(0.0, fwd_dist - 0.20)
    fractions: Sequence[tuple[float, float]] = (
        (0.0, 0.5),
        (0.45, 0.8),
        (0.75, 1.3),
        (0.95, 2.0),
    )

    left_score = 0.0
    right_score = 0.0
    cos_y = math.cos(pose.yaw)
    sin_y = math.sin(pose.yaw)
    left_angle = pose.yaw + math.pi / 2.0
    right_angle = pose.yaw - math.pi / 2.0

    for frac, weight in fractions:
        d = frac * probe_base
        px = pose.x + d * cos_y
        py = pose.y + d * sin_y
        col, row = grid.world_to_cell(px, py)
        if not grid.in_bounds(col, row) or int(grid.data[row, col]) >= occupied_threshold:
            continue
        left_open = _cast_openness_m(
            grid, px, py, left_angle, occupied_threshold=occupied_threshold
        )
        right_open = _cast_openness_m(
            grid, px, py, right_angle, occupied_threshold=occupied_threshold
        )
        left_score += weight * left_open
        right_score += weight * right_open

    if right_score > left_score + 0.05:
        return 'cw'
    return 'ccw'


def _find_seed_cell(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    wall_dist: np.ndarray,
    occupied: np.ndarray,
) -> tuple[int, int] | None:
    col0, row0 = grid.world_to_cell(pose.x, pose.y)
    if grid.in_bounds(col0, row0) and not occupied[row0, col0] and grid.data[row0, col0] >= 0:
        return col0, row0

    search_cells = max(2, int(math.ceil(0.35 / grid.resolution)))
    best: tuple[float, int, int] | None = None
    for dr in range(-search_cells, search_cells + 1):
        r = row0 + dr
        if not (0 <= r < grid.height):
            continue
        for dc in range(-search_cells, search_cells + 1):
            c = col0 + dc
            if not (0 <= c < grid.width):
                continue
            if occupied[r, c] or grid.data[r, c] < 0:
                continue
            dist_cells = math.hypot(dc, dr)
            score = dist_cells - 4.0 * float(wall_dist[r, c])
            if best is None or score < best[0]:
                best = (score, c, r)
    if best is not None:
        return best[1], best[2]

    if grid.in_bounds(col0, row0) and not occupied[row0, col0]:
        return col0, row0
    return None


def _run_corridor_dijkstra(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    seed: tuple[int, int],
    wall_dist: np.ndarray,
    occupied: np.ndarray,
    *,
    wall_margin_m: float,
    max_path_m: float,
) -> tuple[dict[tuple[int, int], float], dict[tuple[int, int], float], dict[tuple[int, int], tuple[int, int]]]:
    """Run centerline-attracted Dijkstra forward from seed through known-free corridor."""
    res = grid.resolution
    diag_len = res * math.sqrt(2.0)
    neighbors = (
        (1, 0, res),
        (-1, 0, res),
        (0, 1, res),
        (0, -1, res),
        (1, 1, diag_len),
        (1, -1, diag_len),
        (-1, 1, diag_len),
        (-1, -1, diag_len),
    )

    fx = math.cos(pose.yaw)
    fy = math.sin(pose.yaw)
    fwd_free = _cast_free_distance_m(grid, pose.x, pose.y, pose.yaw, max_dist_m=0.8)
    # Tight forward cone when straight ahead is open; widen at corner dead-ends
    min_fwd_cos = 0.50 if fwd_free > 0.45 else -0.15
    optimal_clearance = max(wall_margin_m + 0.14, 0.30)

    seed_wd = float(wall_dist[seed[1], seed[0]])
    g_cost: dict[tuple[int, int], float] = {seed: 0.0}
    path_len: dict[tuple[int, int], float] = {seed: 0.0}
    parent: dict[tuple[int, int], tuple[int, int]] = {}
    heap: list[tuple[float, int, int]] = [(0.0, seed[0], seed[1])]

    while heap:
        cost, col, row = heapq.heappop(heap)
        node = (col, row)
        if cost > g_cost.get(node, float('inf')):
            continue
        cur_len = path_len[node]
        if cur_len >= max_path_m:
            continue
        cur_wd = float(wall_dist[row, col])

        for dc, dr, step_m in neighbors:
            nc = col + dc
            nr = row + dr
            if not (0 <= nc < grid.width and 0 <= nr < grid.height):
                continue
            if occupied[nr, nc]:
                continue

            wx, wy = grid.cell_to_world(nc, nr)
            dx = wx - pose.x
            dy = wy - pose.y
            euclid = math.hypot(dx, dy)

            val = int(grid.data[nr, nc])
            # Allow unknown (-1) only inside the immediate chassis blind-spot radius
            if val < 0 and euclid > 0.20:
                continue

            # Enforce forward departure cone near the robot (prevents backward/sideways escape)
            if cur_len < 0.40 and euclid > 0.10:
                if (dx * fx + dy * fy) / euclid < min_fwd_cos:
                    continue

            n_wd = float(wall_dist[nr, nc])
            # Allow stepping out of tight start cells only if clearance does not worsen
            if n_wd < wall_margin_m:
                if euclid > 0.30:
                    continue
                if n_wd < min(cur_wd, seed_wd) - 1e-4:
                    continue

            clearance_deficit = max(0.0, optimal_clearance - n_wd)
            step_cost = step_m * (1.0 + 3.0 * clearance_deficit)
            if val < 0:
                step_cost += step_m * 0.8

            new_cost = cost + step_cost
            nxt = (nc, nr)
            if new_cost < g_cost.get(nxt, float('inf')):
                g_cost[nxt] = new_cost
                path_len[nxt] = cur_len + step_m
                parent[nxt] = node
                heapq.heappush(heap, (new_cost, nc, nr))

    return g_cost, path_len, parent


def _goal_tangent_yaw(
    grid: OccupancyGridSnapshot,
    goal_cell: tuple[int, int],
    parent: dict[tuple[int, int], tuple[int, int]],
    fallback_yaw: float,
    backtrack_steps: int = 10,
) -> float:
    anc = goal_cell
    for _ in range(backtrack_steps):
        if anc not in parent:
            break
        anc = parent[anc]
    if anc == goal_cell:
        return fallback_yaw
    gx, gy = grid.cell_to_world(goal_cell[0], goal_cell[1])
    ax, ay = grid.cell_to_world(anc[0], anc[1])
    if math.hypot(gx - ax, gy - ay) < 1e-4:
        return fallback_yaw
    return math.atan2(gy - ay, gx - ax)


def _snap_to_safe_corridor(
    grid: OccupancyGridSnapshot,
    target_x: float,
    target_y: float,
    reachable_safe: list[tuple[int, int]],
    wall_dist: np.ndarray,
    wall_margin_m: float,
    max_snap_dist_m: float = 0.55,
) -> tuple[float, float, float] | None:
    best_score = float('inf')
    best_pt: tuple[float, float, float] | None = None
    for col, row in reachable_safe:
        wd = float(wall_dist[row, col])
        if wd < wall_margin_m:
            continue
        wx, wy = grid.cell_to_world(col, row)
        d = math.hypot(wx - target_x, wy - target_y)
        if d > max_snap_dist_m:
            continue
        score = d - 0.15 * min(wd, 0.35)
        if score < best_score:
            best_score = score
            best_pt = (wx, wy, wd)
    return best_pt


def _apply_visual_offset(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    base_goal: RollingGoal,
    visual_offset: VisualTarget,
    reachable_safe: list[tuple[int, int]],
    wall_dist: np.ndarray,
    wall_margin_m: float,
) -> RollingGoal:
    mode = visual_offset.mode
    if mode == VISUAL_NONE or not reachable_safe:
        return base_goal

    if mode == VISUAL_PARK_PINK:
        if visual_offset.has_3d_point:
            snapped = _snap_to_safe_corridor(
                grid,
                visual_offset.map_x,
                visual_offset.map_y,
                reachable_safe,
                wall_dist,
                wall_margin_m,
                max_snap_dist_m=0.80,
            )
            if snapped is not None:
                sx, sy, wd = snapped
                yaw = math.atan2(sy - pose.y, sx - pose.x) if math.hypot(sx - pose.x, sy - pose.y) > 0.05 else base_goal.yaw
                return RollingGoal(sx, sy, yaw, wd, base_goal.path_length_m)
        target_yaw = pose.yaw + visual_offset.azimuth_rad
        approach_dist = min(0.55, max(0.25, base_goal.path_length_m))
        tx = pose.x + approach_dist * math.cos(target_yaw)
        ty = pose.y + approach_dist * math.sin(target_yaw)
        snapped = _snap_to_safe_corridor(
            grid, tx, ty, reachable_safe, wall_dist, wall_margin_m, max_snap_dist_m=0.60
        )
        if snapped is not None:
            sx, sy, wd = snapped
            return RollingGoal(sx, sy, target_yaw, wd, approach_dist)
        return base_goal

    # PASS_RED_RIGHT shifts toward -pi/2 relative to travel heading; PASS_GREEN_LEFT toward +pi/2
    sign = -1.0 if mode == VISUAL_RED_RIGHT else 1.0
    shift = abs(visual_offset.lateral_shift_m)

    if visual_offset.has_3d_point:
        heading = math.atan2(visual_offset.map_y - pose.y, visual_offset.map_x - pose.x)
        if math.hypot(visual_offset.map_x - pose.x, visual_offset.map_y - pose.y) < 0.05:
            heading = base_goal.yaw
        anchor_x = visual_offset.map_x
        anchor_y = visual_offset.map_y
        # Advance slightly past obstacle while offsetting laterally
        tx = anchor_x + 0.15 * math.cos(heading) - sign * shift * math.sin(heading)
        ty = anchor_y + 0.15 * math.sin(heading) + sign * shift * math.cos(heading)
        out_yaw = heading
    else:
        heading = base_goal.yaw
        tx = base_goal.x - sign * shift * math.sin(heading)
        ty = base_goal.y + sign * shift * math.cos(heading)
        out_yaw = base_goal.yaw

    snapped = _snap_to_safe_corridor(
        grid, tx, ty, reachable_safe, wall_dist, wall_margin_m, max_snap_dist_m=0.55
    )
    if snapped is not None:
        sx, sy, wd = snapped
        return RollingGoal(sx, sy, out_yaw, wd, base_goal.path_length_m)
    return base_goal


def compute_effective_wall_margin_m(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    wall_margin_m: float,
    *,
    occupied_threshold: int = 50,
) -> float:
    """Smoothly relax wall_margin_m down to CHASSIS_HALF_WIDTH_FLOOR_M in <0.45 m narrow lanes."""
    floor_m = min(float(wall_margin_m), CHASSIS_HALF_WIDTH_FLOOR_M)
    if wall_margin_m <= floor_m:
        return float(wall_margin_m)
    corridor_width = estimate_local_corridor_width_m(
        grid, pose, occupied_threshold=occupied_threshold
    )
    if not math.isfinite(corridor_width) or corridor_width >= NARROW_CORRIDOR_THRESHOLD_M:
        return float(wall_margin_m)
    if corridor_width <= NARROW_CORRIDOR_FLOOR_WIDTH_M:
        return floor_m
    alpha = (corridor_width - NARROW_CORRIDOR_FLOOR_WIDTH_M) / (
        NARROW_CORRIDOR_THRESHOLD_M - NARROW_CORRIDOR_FLOOR_WIDTH_M
    )
    return floor_m + alpha * (float(wall_margin_m) - floor_m)


def estimate_local_corridor_width_m(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    *,
    occupied_threshold: int = 50,
) -> float:
    """Estimate local corridor width (m) perpendicular to heading at pose and just ahead."""
    fwd_free = _cast_free_distance_m(
        grid, pose.x, pose.y, pose.yaw, max_dist_m=0.80, occupied_threshold=occupied_threshold
    )
    probe_dists = [0.0]
    if fwd_free > 0.35:
        probe_dists.append(min(0.25, fwd_free - 0.15))

    left_angle = pose.yaw + math.pi / 2.0
    right_angle = pose.yaw - math.pi / 2.0
    cos_y = math.cos(pose.yaw)
    sin_y = math.sin(pose.yaw)

    min_width = float('inf')
    for d in probe_dists:
        px = pose.x + d * cos_y
        py = pose.y + d * sin_y
        col, row = grid.world_to_cell(px, py)
        if not grid.in_bounds(col, row) or int(grid.data[row, col]) >= occupied_threshold:
            continue
        left_d = _cast_free_distance_m(
            grid, px, py, left_angle, max_dist_m=1.0, occupied_threshold=occupied_threshold
        )
        right_d = _cast_free_distance_m(
            grid, px, py, right_angle, max_dist_m=1.0, occupied_threshold=occupied_threshold
        )
        min_width = min(min_width, left_d + right_d)
    return min_width


def forward_clearance_m(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    *,
    max_dist_m: float = 1.0,
    occupied_threshold: int = 50,
) -> float:
    """Return free distance directly ahead of pose along its heading."""
    return _cast_free_distance_m(
        grid, pose.x, pose.y, pose.yaw, max_dist_m=max_dist_m, occupied_threshold=occupied_threshold
    )


def _is_known_free_cell(grid: OccupancyGridSnapshot, col: int, row: int) -> bool:
    if not grid.in_bounds(col, row):
        return False
    val = int(grid.data[row, col])
    # Why: strictly require 0..49 so -1 unknown cells (rear lidar blind spot) are never entered.
    return 0 <= val <= KNOWN_FREE_MAX_OCCUPANCY


def _is_known_free_disk(
    grid: OccupancyGridSnapshot, x: float, y: float, radius_m: float
) -> bool:
    cell_r = int(math.ceil(radius_m / grid.resolution))
    col0, row0 = grid.world_to_cell(x, y)
    for dr in range(-cell_r, cell_r + 1):
        for dc in range(-cell_r, cell_r + 1):
            c = col0 + dc
            r = row0 + dr
            wx, wy = grid.cell_to_world(c, r)
            if math.hypot(wx - x, wy - y) <= radius_m + 0.5 * grid.resolution:
                if not _is_known_free_cell(grid, c, r):
                    return False
    return True


def _is_known_free_segment(
    grid: OccupancyGridSnapshot, x0: float, y0: float, x1: float, y1: float
) -> bool:
    dist = math.hypot(x1 - x0, y1 - y0)
    steps = max(2, int(math.ceil(dist / max(0.01, 0.5 * grid.resolution))))
    for i in range(steps + 1):
        t = i / float(steps)
        px = x0 + t * (x1 - x0)
        py = y0 + t * (y1 - y0)
        c, r = grid.world_to_cell(px, py)
        if not _is_known_free_cell(grid, c, r):
            return False
    return True


def compute_corner_reverse_pose(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    *,
    turn_sign: float = 1.0,
    min_dist_m: float = CORNER_REVERSE_MIN_DIST_M,
    max_dist_m: float = CORNER_REVERSE_MAX_DIST_M,
    pre_orient_rad: float = CORNER_PRE_ORIENT_RAD,
    occupied_threshold: int = 50,
) -> RollingGoal | None:
    """Compute a known-free (0..49) rear staging pose 0.18-0.30 m behind the robot.

    Pre-orients the target yaw toward turn_sign (+1 left/CCW, -1 right/CW) while
    strictly rejecting any -1 unknown or >=50 occupied cells to protect the rear blind spot.
    """
    if min_dist_m <= 0.0 or max_dist_m < min_dist_m:
        raise ValueError('Invalid reverse distance bounds')
    sign = 1.0 if turn_sign >= 0.0 else -1.0

    occupied = grid.data >= occupied_threshold
    wall_dist = compute_wall_distance_m(occupied, grid.resolution, max_radius_m=0.50)

    mid_dist = 0.5 * (min_dist_m + max_dist_m)
    cand_dists = (
        mid_dist,
        max(min_dist_m, mid_dist - 0.03),
        min(max_dist_m, mid_dist + 0.03),
        min_dist_m,
        max_dist_m,
    )
    # When reversing to turn left (+sign), swinging rear slightly right (-sign) helps pre-orient nose left.
    angle_offsets = (
        -sign * 0.18,
        0.0,
        -sign * 0.32,
        sign * 0.15,
    )

    best_score = -float('inf')
    best_goal: RollingGoal | None = None
    for d in cand_dists:
        for offset in angle_offsets:
            back_angle = pose.yaw + math.pi + offset
            cx = pose.x + d * math.cos(back_angle)
            cy = pose.y + d * math.sin(back_angle)
            actual_dist = math.hypot(cx - pose.x, cy - pose.y)
            if not (min_dist_m - 1e-6 <= actual_dist <= max_dist_m + 1e-6):
                continue
            if not _is_known_free_segment(grid, pose.x, pose.y, cx, cy):
                continue
            if not _is_known_free_disk(grid, cx, cy, CHASSIS_HALF_WIDTH_FLOOR_M):
                continue
            col, row = grid.world_to_cell(cx, cy)
            wd = float(wall_dist[row, col])
            score = min(wd, 0.35) - 0.25 * abs(actual_dist - mid_dist) - 0.10 * abs(offset)
            if score > best_score:
                best_score = score
                best_goal = RollingGoal(
                    x=cx,
                    y=cy,
                    yaw=wrap_angle(pose.yaw + sign * abs(pre_orient_rad)),
                    clearance_m=wd,
                    path_length_m=actual_dist,
                )
    return best_goal


def compute_rolling_goal(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    direction: str = 'ccw',
    lookahead_m: float = 0.70,
    wall_margin_m: float = 0.20,
    visual_offset: VisualTarget | None = None,
    *,
    occupied_threshold: int = 50,
) -> RollingGoal | None:
    """Compute a safe forward rolling lookahead goal along the open corridor centerline."""
    resolved_dir = detect_open_direction(
        grid, pose, requested=direction, occupied_threshold=occupied_threshold
    )
    effective_margin_m = compute_effective_wall_margin_m(
        grid, pose, wall_margin_m, occupied_threshold=occupied_threshold
    )
    occupied = grid.data >= occupied_threshold
    wall_dist = compute_wall_distance_m(
        occupied, grid.resolution, max_radius_m=max(0.60, effective_margin_m + 0.30)
    )
    unknown = grid.data < 0
    # Treat contiguous unknown blocks (>=5 of 3x3 cells) as boundaries, ignoring 1-cell lidar ray speckles
    unk_pad = np.pad(unknown.astype(np.uint8), 1, mode='edge')
    unk_nbrs = sum(
        unk_pad[dr : dr + grid.height, dc : dc + grid.width]
        for dr in range(3)
        for dc in range(3)
    )
    contiguous_unknown = unknown & (unk_nbrs >= 5)
    nonfree_dist = compute_wall_distance_m(
        occupied | contiguous_unknown, grid.resolution, max_radius_m=0.30
    )

    seed = _find_seed_cell(grid, pose, wall_dist, occupied)
    if seed is None:
        return None

    _, path_len, parent = _run_corridor_dijkstra(
        grid,
        pose,
        seed,
        wall_dist,
        occupied,
        wall_margin_m=effective_margin_m,
        max_path_m=max(lookahead_m * 1.8, lookahead_m + 0.6),
    )

    reachable_safe = [
        cell
        for cell, plen in path_len.items()
        if plen > 0.05
        and grid.data[cell[1], cell[0]] >= 0
        and float(wall_dist[cell[1], cell[0]]) >= effective_margin_m
    ]
    if not reachable_safe:
        return None

    max_reach = max(path_len[c] for c in reachable_safe)
    target_dist = min(lookahead_m, max_reach)
    min_dist = min(0.30, 0.5 * max_reach)

    best_score = -float('inf')
    best_cell: tuple[int, int] | None = None
    for col, row in reachable_safe:
        plen = path_len[(col, row)]
        if plen < min_dist:
            continue
        wx, wy = grid.cell_to_world(col, row)
        wd = float(wall_dist[row, col])
        nfd = float(nonfree_dist[row, col])
        rel_ang = wrap_angle(math.atan2(wy - pose.y, wx - pose.x) - pose.yaw)

        dir_penalty = 0.0
        if resolved_dir == 'ccw' and rel_ang < -0.60:
            dir_penalty = 1.5 * abs(rel_ang)
        elif resolved_dir == 'cw' and rel_ang > 0.60:
            dir_penalty = 1.5 * abs(rel_ang)

        unknown_edge_penalty = 0.80 * max(0.0, 0.12 - nfd)
        score = (
            -abs(plen - target_dist)
            + 1.25 * min(wd, 0.30)
            - dir_penalty
            - unknown_edge_penalty
        )
        if score > best_score:
            best_score = score
            best_cell = (col, row)

    if best_cell is None:
        return None

    gx, gy = grid.cell_to_world(best_cell[0], best_cell[1])
    gyaw = _goal_tangent_yaw(grid, best_cell, parent, pose.yaw)
    base_goal = RollingGoal(
        x=gx,
        y=gy,
        yaw=gyaw,
        clearance_m=float(wall_dist[best_cell[1], best_cell[0]]),
        path_length_m=float(path_len[best_cell]),
    )

    if visual_offset is not None:
        return _apply_visual_offset(
            grid, pose, base_goal, visual_offset, reachable_safe, wall_dist, effective_margin_m
        )
    return base_goal


def _estimate_pocket_tangent_angles(
    grid: OccupancyGridSnapshot,
    cluster: PinkCluster,
    pink_clusters: Sequence[PinkCluster],
    occupied: np.ndarray,
    *,
    occupied_threshold: int = 50,
) -> list[float]:
    """Return candidate corridor tangent angles (in [0, pi)) around a PINK landmark."""
    angles: list[float] = []

    # Direct inter-divider axes for pairs within pocket search range.
    for other in pink_clusters:
        if other is cluster:
            continue
        dx = other.x - cluster.x
        dy = other.y - cluster.y
        dist = math.hypot(dx, dy)
        if 0.15 <= dist <= POCKET_MAX_LENGTH_M + 0.25:
            ang = math.atan2(dy, dx) % math.pi
            angles.append(ang)

    # Probe local corridor openness from the corridor centerline near the landmark
    # (maximizing wall_dist so perpendicular rays never hit the divider itself).
    wall_dist = compute_wall_distance_m(occupied, grid.resolution, max_radius_m=0.80)
    col0, row0 = grid.world_to_cell(cluster.x, cluster.y)
    probe_x, probe_y = cluster.x, cluster.y
    best_score = -float('inf')
    search_cells = max(2, int(math.ceil(0.35 / grid.resolution)))
    for dr in range(-search_cells, search_cells + 1):
        r = row0 + dr
        if not (0 <= r < grid.height):
            continue
        for dc in range(-search_cells, search_cells + 1):
            c = col0 + dc
            if not (0 <= c < grid.width):
                continue
            if occupied[r, c] or int(grid.data[r, c]) < 0:
                continue
            wx, wy = grid.cell_to_world(c, r)
            d = math.hypot(wx - cluster.x, wy - cluster.y)
            if d > 0.38:
                continue
            score = float(wall_dist[r, c]) - 0.15 * d
            if score > best_score:
                best_score = score
                probe_x, probe_y = wx, wy

    scored: list[tuple[float, float]] = []
    num_bins = 16
    for k in range(num_bins):
        theta = k * (math.pi / float(num_bins))
        open_pos = _cast_openness_m(
            grid, probe_x, probe_y, theta, max_dist_m=1.8, occupied_threshold=occupied_threshold
        )
        open_neg = _cast_openness_m(
            grid,
            probe_x,
            probe_y,
            theta + math.pi,
            max_dist_m=1.8,
            occupied_threshold=occupied_threshold,
        )
        perp_pos = _cast_free_distance_m(
            grid,
            probe_x,
            probe_y,
            theta + math.pi / 2.0,
            max_dist_m=1.8,
            occupied_threshold=occupied_threshold,
        )
        perp_neg = _cast_free_distance_m(
            grid,
            probe_x,
            probe_y,
            theta - math.pi / 2.0,
            max_dist_m=1.8,
            occupied_threshold=occupied_threshold,
        )
        # Why: corridor tangent maximizes longitudinal openness divided by perpendicular width,
        # preventing diagonal rays across the lane from masquerading as longitudinal pockets.
        aspect = (open_pos + open_neg) / max(0.20, perp_pos + perp_neg)
        scored.append((aspect, theta))

    if scored:
        scored.sort(key=lambda item: item[0], reverse=True)
        best_aspect = scored[0][0]
        for aspect, theta in scored:
            if aspect >= 0.90 * best_aspect:
                if all(abs(wrap_angle(theta - a)) > 0.18 and abs(wrap_angle(theta - a - math.pi)) > 0.18 for a in angles):
                    angles.append(theta)
        if not angles:
            angles.append(scored[0][1])

    return angles


def _scan_pocket_along_ray(
    grid: OccupancyGridSnapshot,
    cluster: PinkCluster,
    dir_angle: float,
    pink_clusters: Sequence[PinkCluster],
    wall_dist: np.ndarray,
    *,
    occupied_threshold: int = 50,
) -> tuple[float, float, float, float, float] | None:
    """Scan from a PINK cluster along dir_angle for a valid parking pocket."""
    ux = math.cos(dir_angle)
    uy = math.sin(dir_angle)
    step = max(0.01, 0.5 * grid.resolution)

    # Why: a 3D PINK landmark often sits on/inside the divider's occupied cells; skip past
    # the divider thickness before measuring the free pocket span.
    d = 0.0
    d_start: float | None = None
    while d <= DIVIDER_SKIP_MAX_M + 1e-9:
        px = cluster.x + d * ux
        py = cluster.y + d * uy
        col, row = grid.world_to_cell(px, py)
        if grid.in_bounds(col, row) and 0 <= int(grid.data[row, col]) < occupied_threshold:
            d_start = d
            break
        d += step
    if d_start is None:
        return None

    other_stop_d = float('inf')
    for other in pink_clusters:
        if other is cluster:
            continue
        dx = other.x - cluster.x
        dy = other.y - cluster.y
        proj_d = dx * ux + dy * uy
        perp_d = -dx * uy + dy * ux
        if proj_d > d_start + 0.05 and abs(perp_d) <= 0.15:
            other_stop_d = min(other_stop_d, max(d_start, proj_d - 0.02))

    max_scan_d = min(other_stop_d, d_start + POCKET_MAX_LENGTH_M + 0.25)
    d_end = d_start
    d = d_start + step
    while d <= max_scan_d + 1e-9:
        px = cluster.x + d * ux
        py = cluster.y + d * uy
        col, row = grid.world_to_cell(px, py)
        if not grid.in_bounds(col, row):
            break
        val = int(grid.data[row, col])
        if val < 0 or val >= occupied_threshold:
            break
        d_end = d
        d += step

    if other_stop_d < float('inf') and d_end >= other_stop_d - step:
        d_end = min(d_end + step, other_stop_d)
    else:
        d_end = d_end + step

    length_m = d_end - d_start
    if not (POCKET_MIN_LENGTH_M - 1e-6 <= length_m <= POCKET_MAX_LENGTH_M + 1e-6):
        return None

    mid_d = 0.5 * (d_start + d_end)
    mx = cluster.x + mid_d * ux
    my = cluster.y + mid_d * uy
    nx = -uy
    ny = ux

    d_pos = _cast_free_distance_m(
        grid, mx, my, dir_angle + math.pi / 2.0, max_dist_m=1.0, occupied_threshold=occupied_threshold
    )
    d_neg = _cast_free_distance_m(
        grid, mx, my, dir_angle - math.pi / 2.0, max_dist_m=1.0, occupied_threshold=occupied_threshold
    )
    width_m = d_pos + d_neg
    if width_m < POCKET_MIN_WIDTH_M - 1e-6:
        return None

    cx, cy = mx, my
    if d_neg < CHASSIS_HALF_WIDTH_FLOOR_M and d_pos > CHASSIS_HALF_WIDTH_FLOOR_M:
        shift = min(CHASSIS_HALF_WIDTH_FLOOR_M - d_neg, 0.5 * (d_pos - d_neg))
        cx = mx + shift * nx
        cy = my + shift * ny
    elif d_pos < CHASSIS_HALF_WIDTH_FLOOR_M and d_neg > CHASSIS_HALF_WIDTH_FLOOR_M:
        shift = min(CHASSIS_HALF_WIDTH_FLOOR_M - d_pos, 0.5 * (d_neg - d_pos))
        cx = mx - shift * nx
        cy = my - shift * ny

    col_c, row_c = grid.world_to_cell(cx, cy)
    if not grid.in_bounds(col_c, row_c) or int(grid.data[row_c, col_c]) >= occupied_threshold:
        return None

    clearance_m = float(wall_dist[row_c, col_c])
    return (cx, cy, length_m, width_m, clearance_m)


def select_pink_pocket(
    grid: OccupancyGridSnapshot,
    pose: Pose2D,
    pink_clusters: Sequence[PinkCluster],
    *,
    occupied_threshold: int = 50,
) -> PinkPocket | None:
    """Select the smallest valid parking pocket adjacent to clustered PINK landmarks."""
    if not pink_clusters:
        return None

    occupied = grid.data >= occupied_threshold
    wall_dist = compute_wall_distance_m(occupied, grid.resolution, max_radius_m=0.60)

    best_pocket: PinkPocket | None = None
    best_key: tuple[float, float, float] | None = None

    for cluster in pink_clusters:
        tangent_angles = _estimate_pocket_tangent_angles(
            grid, cluster, pink_clusters, occupied, occupied_threshold=occupied_threshold
        )
        for theta in tangent_angles:
            for dir_angle in (theta, wrap_angle(theta + math.pi)):
                scanned = _scan_pocket_along_ray(
                    grid,
                    cluster,
                    dir_angle,
                    pink_clusters,
                    wall_dist,
                    occupied_threshold=occupied_threshold,
                )
                if scanned is None:
                    continue
                cx, cy, length_m, width_m, clearance_m = scanned
                dist_to_pose = math.hypot(cx - pose.x, cy - pose.y)
                if dist_to_pose > 0.05:
                    approach_yaw = math.atan2(cy - pose.y, cx - pose.x)
                    heading_yaw = (
                        dir_angle
                        if abs(wrap_angle(dir_angle - approach_yaw)) <= math.pi / 2.0
                        else wrap_angle(dir_angle + math.pi)
                    )
                else:
                    heading_yaw = (
                        dir_angle
                        if abs(wrap_angle(dir_angle - pose.yaw)) <= math.pi / 2.0
                        else wrap_angle(dir_angle + math.pi)
                    )

                pocket = PinkPocket(
                    center_x=cx,
                    center_y=cy,
                    heading_yaw=heading_yaw,
                    length_m=length_m,
                    width_m=width_m,
                    clearance_m=clearance_m,
                )
                # Prefer smallest valid L_pocket, breaking ties by proximity and wall clearance.
                key = (round(length_m, 4), dist_to_pose, -clearance_m)
                if best_key is None or key < best_key:
                    best_key = key
                    best_pocket = pocket

    return best_pocket


def compute_pink_parking_goal(
    pocket: PinkPocket,
    pose: Pose2D,
    grid: OccupancyGridSnapshot | None = None,
    *,
    occupied_threshold: int = 50,
) -> RollingGoal:
    """Compute rear-axle-compensated parking goal so chassis center sits at pocket center."""
    # Why: base_link is at the rear axle (0.1045 m behind chassis center); without subtracting
    # this offset along pocket heading, the front bumper overshoots into the pocket boundary.
    gx = pocket.center_x - REAR_AXLE_TO_CHASSIS_CENTER_M * math.cos(pocket.heading_yaw)
    gy = pocket.center_y - REAR_AXLE_TO_CHASSIS_CENTER_M * math.sin(pocket.heading_yaw)

    if grid is not None:
        col, row = grid.world_to_cell(gx, gy)
        if not grid.in_bounds(col, row) or int(grid.data[row, col]) >= occupied_threshold:
            gx = pocket.center_x
            gy = pocket.center_y

    return RollingGoal(
        x=gx,
        y=gy,
        yaw=pocket.heading_yaw,
        clearance_m=pocket.clearance_m,
        path_length_m=math.hypot(gx - pose.x, gy - pose.y),
    )
