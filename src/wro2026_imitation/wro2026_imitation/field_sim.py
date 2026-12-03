"""
2-D test field for the drive policies (pure numpy, no ROS, no Gazebo).

A loop of walls, our car, a lidar with the black-wall blind spot; for tests and quick
checks, not physics.

Field (2026-11-11 school field, docs FIELD_PLAN_160CM): outer walls 1.6 m square, island
in the middle; corridor 0.39-0.43 m measured, so the default island is 0.80 m (0.40 m).
Other fields (2026-11-30, FIELD_REVIEW 5.2, tools/real/sim_fields.py): wro_field (WRO
2026 open challenge, 3 m, each corridor 1.0 or 0.6 m), rect_field, l_field, or any two
polygons (Field(outer_pts=..., island_pts=...)); the start straight is the bottom one.
Car (R550_HARDWARE.md): base_link = rear axle, front 0.24 m, rear 0.031 m, width 0.18 m,
lidar 0.13 m ahead. Turning (2026-11-23, measured on the field bags): full lock
(commanded 0.35 m) drives 0.403 m to the left and 0.292 m to the right, a commanded 0.5 m
turn 0.496 / 0.373 m, straight drifts left; the servo moves at a limited rate after a
dead time (Car). Until 2026-11-23 this file had 0.40 m both ways and a first-order lag.
Since the firmware of 2026-12-01 left full lock is commanded 0.315 m and drives 0.362 m
(2026-12-02 floor circles); DRIVEN_CMD_1125 / DRIVEN_CURV_1125 keep the car before it.
Lidar: 480 beams, 10 Hz, black foam returns
nothing closer than blind_range (0.4 m measured), small range noise. With `partial` the
blind spot is as measured on 2026-11-13 instead: nothing below 0.29 m, then a return
share rising to 100 % at 0.47 m, random per beam and scan (the edge that fooled run 4).
Camera (camera()): the C70's wall bottoms, as wro2026_camera_c70 publishes them.
"""
import math

import numpy as np

FRONT, REAR, HALF_WIDTH, LASER_X = 0.24, 0.031, 0.09, 0.13
FULL_LOCK_CMD = 0.35       # commanded radius of right full lock (firmware minimum)
FULL_LOCK_CMD_LEFT = 0.315  # left full lock, firmware of 2026-12-01 (was 0.35)
PARTIAL = (0.29, 0.47)     # m: black walls give no return below, always a return above
CAMERA_X = 0.20            # lens in front of base_link (c70_extrinsics.yaml)
CAMERA_HALF_VIEW = math.radians(45.0)   # floor seen within +-45 deg of the lens and
CAMERA_NEAR = 0.26                      # >= 0.26 m from it (real calibration, 2026-11-20)


def square(half):
    """Four wall segments of a square centred on the origin."""
    c = [(-half, -half), (half, -half), (half, half), (-half, half)]
    return polygon(c)


def polygon(points):
    """Return the wall segments round the corner points, in order, closed."""
    return [(tuple(points[i]), tuple(points[(i + 1) % len(points)]))
            for i in range(len(points))]


class Field:
    """
    Walls as segments ((x1, y1), (x2, y2)).

    outer_pts, island_pts: the corners of the outer wall's and the island's inner faces
    (counter-clockwise). The start straight is the bottom one (y below the island).
    """

    def __init__(self, outer=1.6, island=0.80, outer_pts=None, island_pts=None):
        """Build a square field (outer and island sizes, m), or any shape from two polygons."""
        if outer_pts is None:
            h, i = outer / 2.0, island / 2.0
            outer_pts = [(-h, -h), (h, -h), (h, h), (-h, h)]
            island_pts = [(-i, -i), (i, -i), (i, i), (-i, i)]
        self.outer_pts = np.array(outer_pts, dtype=float)
        self.island_pts = np.array(island_pts, dtype=float)
        self.walls = np.array(polygon(outer_pts) + polygon(island_pts), dtype=float)
        self.outer, self.island = outer, island

    def centre_line(self):
        """Length of the loop half way between the walls (m): the mean of the perimeters."""
        def perimeter(p):
            return float(np.hypot(*(np.roll(p, -1, axis=0) - p).T).sum())
        return (perimeter(self.outer_pts) + perimeter(self.island_pts)) / 2.0

    def start_pose(self, direction, start, lat=0.0, head=0.0):
        """
        Rear-axle pose on the bottom straight: (x, y, yaw).

        start m past the island's corner in the driving direction, lat m off the middle
        of the corridor towards the island, head deg towards the island.
        """
        x0, x1 = self.island_pts[:, 0].min(), self.island_pts[:, 0].max()
        ib = self.island_pts[:, 1].min()
        ob = self.outer_pts[:, 1].min()
        y = (ib + ob) / 2.0 + lat
        if direction == 'ccw':
            return x0 + start, y, math.radians(head)
        return x1 - start, y, math.pi - math.radians(head)

    def raycast(self, ox, oy, angles):
        """Distance from (ox, oy) along each world angle to the nearest wall (inf: none)."""
        p, q = self.walls[:, 0], self.walls[:, 1]
        dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
        ex, ey = (q - p)[:, 0][None], (q - p)[:, 1][None]
        wx, wy = (p[:, 0] - ox)[None], (p[:, 1] - oy)[None]
        den = dx * ey - dy * ex
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (wx * ey - wy * ex) / den              # along the beam
            u = (wx * dy - wy * dx) / den              # along the wall, 0..1
        hit = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        return np.where(hit, t, np.inf).min(axis=1)

    def clearance(self, x, y, yaw):
        """Smallest distance from the car outline to a wall (m); negative: they cross."""
        c, s = math.cos(yaw), math.sin(yaw)
        local = [(FRONT, HALF_WIDTH), (FRONT, -HALF_WIDTH), (-REAR, -HALF_WIDTH),
                 (-REAR, HALF_WIDTH)]
        poly = np.array([(x + c * a - s * b, y + s * a + c * b) for a, b in local])
        edges = [(poly[i], poly[(i + 1) % 4]) for i in range(4)]
        best = np.inf
        for p, q in self.walls:
            for a, b in edges:
                if _cross(a, b, p, q):
                    return -1.0
                best = min(best, _seg_dist(a, b, p, q))
        return best


def wro_field(corridors=(1.0, 1.0, 1.0, 1.0), outer=3.0):
    """
    Return the WRO 2026 open challenge track (rules 13.1, 13.16).

    Outer walls 3 m square, the island from the four corridor widths (bottom, right, top,
    left), each 1.0 or 0.6 m by coin toss, so the island is square or rectangular and off
    centre.
    """
    h = outer / 2.0
    bottom, right, top, left = corridors
    return Field(outer, None, [(-h, -h), (h, -h), (h, h), (-h, h)],
                 [(-h + left, -h + bottom), (h - right, -h + bottom), (h - right, h - top),
                  (-h + left, h - top)])


def rect_field(width, height, corridor):
    """Return a rectangular loop: walls width x height (m) inside, one corridor width."""
    w, h, c = width / 2.0, height / 2.0, corridor
    return Field(None, None, [(-w, -h), (w, -h), (w, h), (-w, h)],
                 [(-w + c, -h + c), (w - c, -h + c), (w - c, h - c), (-w + c, h - c)])


def l_field(width, height, notch_w, notch_h, corridor):
    """
    Return an L-shaped loop.

    The outer rectangle width x height with its top-right notch_w x notch_h cut away, the
    island the same shape inset by corridor. Five corners turn the way of the loop, the one
    at the notch turns the other way.
    """
    w, h, c = width / 2.0, height / 2.0, corridor
    xn, yn = w - notch_w, h - notch_h
    out = [(-w, -h), (w, -h), (w, yn), (xn, yn), (xn, h), (-w, h)]
    isl = [(-w + c, -h + c), (w - c, -h + c), (w - c, yn - c), (xn - c, yn - c),
           (xn - c, h - c), (-w + c, h - c)]
    return Field(None, None, out, isl)


def _cross(a, b, p, q):
    def orient(u, v, w):
        return (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])
    return (orient(a, b, p) * orient(a, b, q) < 0) and (orient(p, q, a) * orient(p, q, b) < 0)


def _pt_seg(pt, a, b):
    ab = b - a
    t = np.clip(np.dot(pt - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
    return float(np.hypot(*(a + t * ab - pt)))


def _seg_dist(a, b, p, q):
    return min(_pt_seg(a, p, q), _pt_seg(b, p, q), _pt_seg(p, a, b), _pt_seg(q, a, b))


# Driven curvature (1/m, + = left) for a commanded curvature wz / vx, as measured on the
# field (2026-11-23, steer_lag.py --steering, 11-13 / 11-20 bags): straight drifts left,
# the right side steers ~1.3x harder; full lock is commanded 0.35 m (2.857 1/m) to the
# right and, since 2026-12-01, 0.315 m (3.17 1/m) to the left: 0.362 m driven (12-02).
DRIVEN_CMD = (-1.0 / FULL_LOCK_CMD, -2.0, 0.0, 2.0, 1.0 / FULL_LOCK_CMD_LEFT)
DRIVEN_CURV = (-3.43, -2.68, 0.13, 2.02, 2.76)
DRIVEN_CMD_1125 = (-1.0 / FULL_LOCK_CMD, -2.0, 0.0, 2.0, 1.0 / FULL_LOCK_CMD)
DRIVEN_CURV_1125 = (-3.43, -2.68, 0.13, 2.02, 2.48)


class Car:
    """Rear-axle pose; commands (vx, wz) as base_node gets them; steering lag."""

    def __init__(self, x, y, yaw, steer_dead=0.27, steer_rate=13.0, driven=DRIVEN_CURV,
                 driven_cmd=DRIVEN_CMD):
        """
        Place the car and set its steering.

        Start pose (rear axle, m / rad). The steering, as measured (2026-11-23): the
        curvature a command drives is driven (at the commands driven_cmd, linear in
        between; full lock 0.362 m left / 0.292 m right, DRIVEN_CURV_1125 with
        DRIVEN_CMD_1125: 0.403 m left before 2026-12-01); a rate-limited servo moves the
        curvature towards it at steer_rate (1/m)/s, steer_dead s after the command.
        steer_dead 0.27 = base_node to steering 0.18 s plus the 0.09 s from the lidar
        measuring to bc_node's command, which this simulation does not have (its scans
        are instant and decided at once).
        """
        self.x, self.y, self.yaw = x, y, yaw
        self.curv = 0.0
        self.steer_dead = steer_dead
        self.steer_rate = steer_rate
        self.driven = driven
        self.driven_cmd = driven_cmd
        self.queue = []                    # (time left before it applies, wanted curvature)
        self.want = 0.0

    def step(self, vx, wz, dt):
        """Drive dt seconds."""
        want = 0.0
        if abs(vx) > 1e-6:
            cmd = float(np.clip(wz / vx, self.driven_cmd[0], self.driven_cmd[-1]))
            want = float(np.interp(cmd, self.driven_cmd, self.driven))
        self.queue.append([self.steer_dead, want])
        while self.queue and self.queue[0][0] <= 1e-9:
            self.want = self.queue.pop(0)[1]
        for item in self.queue:
            item[0] -= dt
        lim = self.steer_rate * dt
        self.curv += float(np.clip(self.want - self.curv, -lim, lim))
        self.yaw += vx * self.curv * dt
        self.x += vx * math.cos(self.yaw) * dt
        self.y += vx * math.sin(self.yaw) * dt


def lidar(field, car, n=480, blind_range=0.4, noise=0.003, rng=None, partial=False):
    """
    One scan (ROS order: beam 0 = ahead, counter-clockwise), blind spot applied.

    partial: the measured blind edge (PARTIAL, needs rng) instead of a sharp blind_range.
    """
    lx = car.x + LASER_X * math.cos(car.yaw)
    ly = car.y + LASER_X * math.sin(car.yaw)
    a = 2.0 * math.pi * np.arange(n) / n
    r = field.raycast(lx, ly, a + car.yaw)
    if rng is not None and noise > 0:
        r = r + rng.normal(0.0, noise, n)
    if partial:
        lo, hi = PARTIAL
        r[rng.random(n) >= np.clip((r - lo) / (hi - lo), 0.0, 1.0)] = np.inf
    else:
        r[r < blind_range] = np.inf
    return r


def camera(field, car, n=480, max_range=1.0, noise=0.01, bias=-0.018, rng=None, rays=181):
    """
    Wall bottoms the C70 sees, like camera/wall_scan: per lidar beam, range from the lidar.

    Rays from the lens within CAMERA_HALF_VIEW; a wall bottom nearer to the lens than
    CAMERA_NEAR is below the image. bias: the camera reads 1.8 cm short of the corrected
    lidar (2026-11-19); noise along the range. Farther than max_range: dropped.
    """
    c, s = math.cos(car.yaw), math.sin(car.yaw)
    cx, cy = car.x + CAMERA_X * c, car.y + CAMERA_X * s
    b = np.linspace(-CAMERA_HALF_VIEW, CAMERA_HALF_VIEW, rays) + car.yaw
    d = field.raycast(cx, cy, b)
    ok = np.isfinite(d) & (d >= CAMERA_NEAR)
    # the points in the lidar frame (lidar at LASER_X, same heading)
    dx = cx + d[ok] * np.cos(b[ok]) - (car.x + LASER_X * c)
    dy = cy + d[ok] * np.sin(b[ok]) - (car.y + LASER_X * s)
    x, y = c * dx + s * dy, -s * dx + c * dy
    r = np.hypot(x, y) + bias
    if rng is not None and noise > 0:
        r = r + rng.normal(0.0, noise, len(r))
    out = np.full(n, np.inf)
    k = np.round(np.arctan2(y, x) % (2.0 * math.pi) / (2.0 * math.pi / n)).astype(int) % n
    keep = r <= max_range
    np.minimum.at(out, k[keep], r[keep])
    return out
