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
    occupied = grid.data >= occupied_threshold
    wall_dist = compute_wall_distance_m(
        occupied, grid.resolution, max_radius_m=max(0.60, wall_margin_m + 0.30)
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
        wall_margin_m=wall_margin_m,
        max_path_m=max(lookahead_m * 1.8, lookahead_m + 0.6),
    )

    reachable_safe = [
        cell
        for cell, plen in path_len.items()
        if plen > 0.05
        and grid.data[cell[1], cell[0]] >= 0
        and float(wall_dist[cell[1], cell[0]]) >= wall_margin_m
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
            grid, pose, base_goal, visual_offset, reachable_safe, wall_dist, wall_margin_m
        )
    return base_goal
