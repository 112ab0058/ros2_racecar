"""
Fill the lidar's near blind spot from memory. Pure numpy, no ROS (scan_memory_node wraps it).

Measured on the school field 2026-11-11 (raw N10P bytes): the black foam walls give no
return at all at 0.19-0.4 m, but the same walls return fine at 0.4-1.0 m. So every wall
the car drives past was seen earlier, further ahead. ScanMemory keeps those points in
the odometry frame and, while they are still close, puts them back into the beams where
the lidar now reports nothing.

Rules (all distances in metres):
  remember  valid returns closer than remember_range are stored in the odom frame
  forget    a point is dropped after keep_time seconds or keep_dist metres of driving
  clear     a point is dropped when a new return in its beam lies clear_margin or more
            behind it (the lidar sees through where the point was, so it is gone)
  fill      a beam with no return gets the closest remembered point in it, if that
            point is within fill_range; beams with a return are never changed
Filled beams are marked in the returned mask, so users can tell memory from measurement.

The camera (wro2026_camera_c70, camera/wall_scan) sees the black wall bottoms from about
0.3 m, where the lidar sees them only sometimes (2026-11-13). add_camera stores those
points like lidar returns, placed with the pose of the car when the frame was taken
(PoseHistory); after on_scan, filled_by_camera tells which filled beams came from them.
Since 2026-12-04 the camera also clears, and only its middle counts:
  camera clear  a remembered point the camera sees the floor beyond (its wall bottom
            more than camera_clear behind the point, in the point's beam and both its
            neighbours) is dropped. The lidar
            cannot clear there (no returns from the black walls up close) and its 5 cm
            clear_margin is wider than the 1-3 cm the wrong points sit inside the wall.
  camera view  wall points within camera_bearing_deg of straight ahead are used like the
            lidar's: against the lidar (same beam, same moment, 11-28 / 12-02 field,
            60 000 pairs) the camera reads the wall 1.4 cm short in the middle of the
            image but 4.2-4.4 cm short at 25-40 deg.
  side points  the points beyond camera_bearing_deg (SIDE_CAMERA) only fill what nothing
            else fills: a cell already holding a point keeps it, a beam takes a side point
            only when no other point fills it, and on_scan marks those beams
            (filled_by_side_camera) so the stop and the room checks can leave them out while
            the corner rule still sees the wall whole. Until 2026-12-05 they were dropped:
            with corridors of 40 cm the camera then saw no side wall at all (it reports
            wall bottoms up to 0.5 m, +-25 deg reaches 0.21 m to the side), the island
            beside a car at the start (memory empty, the lidar blind to black walls up
            close) broke off 0.30 m ahead and the rule took that for the island's end:
            replaying the 22 field runs, stops before moving 5 -> 44 (LOGBOOK 12-05).
Replaying the 18 field runs of 11-28 / 12-02 through the predicted stop: 137 stops with
the memory before, 108 with camera clearing, 97 with both (the rest: points at the
car's front corners, 10-18 cm from the lidar, that neither sees when the car stops).
"""
import collections
import math

import numpy as np

LIDAR, CAMERA, SIDE_CAMERA = 0, 1, 2
SPIN_CURV = 4.0    # 1/m: the tightest turn (full lock right 0.29 m = 3.4 1/m) and margin
SPIN_WZ = 0.02     # rad/s: odometry turning more than SPIN_CURV * |vx| + this ...
SPIN_TIME = 0.5    # s: ... for this long has a heading not to be trusted (on_odom)


class ScanMemory:
    """Remember near returns in the odom frame and fill blind beams with them."""

    def __init__(self, laser_x=0.13, remember_range=1.2, fill_range=0.6, keep_time=30.0,
                 keep_dist=1.0, clear_margin=0.05, cell=0.01, point_radius=0.012,
                 max_points=20000, camera_clear=0.01, camera_bearing_deg=25.0):
        """
        Set the rules (see the module docstring); cell = spacing of stored points (m).

        camera_clear (m) / camera_bearing_deg: see "camera clear" / "camera view"; None =
        off (the memory before 2026-12-04).
        """
        if not 0 < fill_range <= remember_range or keep_time <= 0 or keep_dist <= 0:
            raise ValueError('need 0 < fill_range <= remember_range, keep_time, keep_dist > 0')
        self.point_radius = point_radius
        self.laser_x = laser_x
        self.remember_range = remember_range
        self.fill_range = fill_range
        self.keep_time = keep_time
        self.keep_dist = keep_dist
        self.clear_margin = clear_margin
        self.cell = cell
        self.max_points = max_points
        self.camera_clear = camera_clear
        self.camera_bearing = (None if camera_bearing_deg is None
                               else math.radians(camera_bearing_deg))
        self.camera_cleared = 0          # points the camera cleared so far
        self.spinning = False            # odometry turns on the spot: store nothing
        self.spin_since = None           # stamp the turn the wheels cannot explain began
        self.spin_cleared = 0            # points dropped for that so far
        self.pts = np.zeros((0, 2))      # x, y in the odom frame
        self.born = np.zeros(0)          # time the point was stored
        self.born_odo = np.zeros(0)      # driven distance when it was stored
        self.src = np.zeros(0, dtype=np.int8)    # LIDAR, CAMERA or SIDE_CAMERA
        self.pose = None                 # x, y, yaw of base_link in odom
        self.odo = 0.0                   # driven distance so far
        self.filled_by_camera = None     # after on_scan: filled beams that came from the camera

    def on_odom(self, x, y, yaw, vx=None, wz=None, t=None):
        """
        Store the newest base_link pose in the odom frame; adds to the driven distance.

        vx, wz, t: the odometry's twist and stamp (s), if known. An Ackermann car turns
        at most |vx| / (tightest radius): odometry that turns more (|wz| > SPIN_CURV *
        |vx| + SPIN_WZ) for SPIN_TIME has a heading that cannot be trusted (a wrong gyro
        zero, or the car turned by hand). Then the memory is dropped and nothing is stored
        until it ends: placed with that heading, one wall became arcs round the lidar
        (2026-12-05 field, gyro zero -0.086 rad/s: 187 deg in 38 s standing; LOGBOOK 12-06).
        SPIN_TIME keeps a car slowing down in a tight turn (wheel speed and gyro a few
        samples apart) from dropping it: on the 11-28 / 12-02 runs only hands turning the
        car after a lock last that long.
        """
        if self.pose is not None:
            self.odo += math.hypot(x - self.pose[0], y - self.pose[1])
        self.pose = (x, y, yaw)
        if vx is None or wz is None or t is None or abs(wz) <= SPIN_CURV * abs(vx) + SPIN_WZ:
            self.spin_since = None
            self.spinning = False
            return
        if self.spin_since is None:
            self.spin_since = t
        self.spinning = t - self.spin_since >= SPIN_TIME
        if self.spinning and len(self.pts):
            self.spin_cleared += len(self.pts)
            self._keep(np.zeros(len(self.pts), dtype=bool))

    def _laser_pose(self, pose=None):
        x, y, yaw = pose or self.pose
        return x + self.laser_x * math.cos(yaw), y + self.laser_x * math.sin(yaw), yaw

    def _keep(self, keep):
        self.pts, self.born = self.pts[keep], self.born[keep]
        self.born_odo, self.src = self.born_odo[keep], self.src[keep]

    def on_scan(self, t, ranges, angle_min, angle_increment):
        """
        Use one scan taken at time t; return (filled ranges, mask of filled beams).

        Before the first odometry pose the scan is returned unchanged.
        """
        r = np.asarray(ranges, dtype=float)
        self.filled_by_camera = np.zeros(len(r), dtype=bool)
        self.filled_by_side_camera = np.zeros(len(r), dtype=bool)
        if self.pose is None:
            return r.copy(), np.zeros(len(r), dtype=bool)
        lx, ly, yaw = self._laser_pose()
        n = len(r)
        valid = np.isfinite(r) & (r > 0)
        self._forget(t)
        # where the remembered points are, seen from the lidar now
        dist, frac = self._seen_from(lx, ly, yaw, angle_min, angle_increment, n)
        beam = np.round(frac).astype(int) % n
        # clear: a new return clearly behind a remembered point means the point is gone
        seen_behind = valid[beam] & (r[beam] >= dist + self.clear_margin)
        keep = ~seen_behind
        self._keep(keep)
        dist, beam, frac = dist[keep], beam[keep], frac[keep]
        # fill: a beam without a return gets a remembered point within fill_range.
        # A point stands for a patch point_radius wide (points are stored about one cell
        # apart, much wider than one beam close to the car), so it may fill a few beams.
        # Each beam takes the point whose direction is closest to the beam's own (taking the
        # closest distance instead made the filled walls 2 cm too near on 2026-11-11 data).
        out = r.copy()
        near = dist <= self.fill_range
        best = np.full(n, np.inf)
        best_src = np.full(n, LIDAR, dtype=np.int8)
        if near.any():
            d, f, s = dist[near], frac[near], self.src[near]
            b = np.round(f).astype(int)                     # not wrapped: f - b stays small
            spread = np.ceil(np.arctan2(self.point_radius, d) / angle_increment).astype(int)
            idx, err, val, src = [], [], [], []
            for k in range(-spread.max(), spread.max() + 1):
                use = np.abs(k) <= spread
                idx.append((b[use] + k) % n)
                err.append(np.abs(f[use] - (b[use] + k)))
                val.append(d[use])
                src.append(s[use])
            idx, err = np.concatenate(idx), np.concatenate(err)
            val, src = np.concatenate(val), np.concatenate(src)
            # by beam, side camera points last (they only fill what nothing else does),
            # then by direction error
            order = np.lexsort((err, src == SIDE_CAMERA, idx))
            first = np.unique(idx[order], return_index=True)[1]
            best[idx[order][first]] = val[order][first]
            best_src[idx[order][first]] = src[order][first]
        mask = np.isfinite(best) & ~valid
        out[mask] = best[mask]
        self.filled_by_camera = mask & (best_src == CAMERA)
        self.filled_by_side_camera = mask & (best_src == SIDE_CAMERA)
        # remember the new near returns
        new = valid & (r < self.remember_range)
        if new.any() and not self.spinning:
            self._add(_to_odom(r, new, lx, ly, yaw, angle_min, angle_increment), t, LIDAR)
        return out, mask

    def add_camera(self, t, ranges, angle_min, angle_increment, pose=None):
        """
        Remember the wall points of one camera frame (ranges seen from the lidar).

        First the frame clears the remembered points it sees the floor beyond (camera
        clear, beams within camera_bearing_deg of straight ahead only); the beams beyond
        are side points: stored only in cells holding no point (see "side points").
        pose: (x, y, yaw) of base_link in odom when the frame was taken; None = the newest
        pose. Returns how many of the frame's beams were used (0 before the first pose);
        the memory keeps one point per cell, so it may store fewer.
        """
        pose = pose or self.pose
        r = np.asarray(ranges, dtype=float)
        n = len(r)
        ok = np.isfinite(r) & (r > 0)
        side = np.zeros(n, dtype=bool)
        if self.camera_bearing is not None:
            bearing = _wrap(angle_min + angle_increment * np.arange(n))   # 0 = straight ahead
            side = ok & (np.abs(bearing) > self.camera_bearing)
            ok &= ~side
        if pose is None or not (ok.any() or side.any()) or self.spinning:
            return 0
        lx, ly, yaw = self._laser_pose(pose)
        if self.camera_clear is not None and len(self.pts):
            dist, frac = self._seen_from(lx, ly, yaw, angle_min, angle_increment, n)
            beam = np.round(frac).astype(int) % n
            # the nearest wall of the point's beam and its two neighbours: a wall seen at a
            # grazing angle changes its range by 1-4 cm across one 0.75 deg beam, and the
            # beam's own range alone cleared correct points there (code review 2026-12-04)
            wall = np.where(ok, r, np.inf)
            near = np.minimum(np.minimum(wall[(beam - 1) % n], wall[beam]), wall[(beam + 1) % n])
            seen = ok[beam] & (dist < near - self.camera_clear)
            if seen.any():
                self.camera_cleared += int(seen.sum())
                self._keep(~seen)
        if ok.any():
            self._add(_to_odom(r, ok, lx, ly, yaw, angle_min, angle_increment), t, CAMERA)
        if side.any():
            p = _to_odom(r, side, lx, ly, yaw, angle_min, angle_increment)
            if len(self.pts):
                taken = set(map(tuple, np.floor(self.pts / self.cell).astype(np.int64)))
                free = np.array([tuple(k) not in taken
                                 for k in np.floor(p / self.cell).astype(np.int64)], bool)
                p = p[free]
            if len(p):
                self._add(p, t, SIDE_CAMERA)
        return int(ok.sum() + side.sum())

    def _seen_from(self, lx, ly, yaw, angle_min, angle_increment, n):
        """
        Return each remembered point's distance and fractional beam from the lidar there.

        The lidar at (lx, ly) facing yaw (odom); beams angle_min + k * angle_increment, n
        of them covering the full turn (n * angle_increment = 2 pi, as scan_node and
        wall_node publish). The beam is in [0, n); round it for the nearest beam.
        """
        dx, dy = self.pts[:, 0] - lx, self.pts[:, 1] - ly
        frac = ((np.arctan2(dy, dx) - yaw - angle_min) / angle_increment) % n
        return np.hypot(dx, dy), frac

    def _forget(self, t):
        self._keep((t - self.born <= self.keep_time)
                   & (self.odo - self.born_odo <= self.keep_dist))

    def _add(self, p, t, source):
        """Add points, one per cell (the newest wins), and cap the total."""
        pts = np.vstack([self.pts, p])
        born = np.concatenate([self.born, np.full(len(p), t)])
        odo = np.concatenate([self.born_odo, np.full(len(p), self.odo)])
        src = np.concatenate([self.src, np.full(len(p), source, dtype=np.int8)])
        key = np.floor(pts / self.cell).astype(np.int64)
        # keep the last occurrence of each cell: reverse, unique (first), reverse back
        _, idx = np.unique(key[::-1], axis=0, return_index=True)
        idx = np.sort(len(pts) - 1 - idx)[-self.max_points:]
        self.pts, self.born, self.born_odo, self.src = pts[idx], born[idx], odo[idx], src[idx]


def _wrap(a):
    """Return the angle(s) a (rad) within [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _to_odom(r, use, lx, ly, yaw, angle_min, angle_increment):
    """Return the odom points (m, 2 columns) of the beams use of ranges r from the lidar."""
    a = angle_min + angle_increment * np.nonzero(use)[0] + yaw
    return np.stack([lx + r[use] * np.cos(a), ly + r[use] * np.sin(a)], axis=1)


class PoseHistory:
    """The last few seconds of odometry poses, to find where the car was at a given time."""

    def __init__(self, keep=2.0):
        """keep: seconds of poses to keep."""
        self.keep = keep
        self.poses = collections.deque()     # (t, x, y, yaw), t increasing

    def add(self, t, x, y, yaw):
        """Add a pose; a time not after the newest one is ignored."""
        if self.poses and t <= self.poses[-1][0]:
            return
        self.poses.append((t, x, y, yaw))
        while self.poses[0][0] < t - self.keep:
            self.poses.popleft()

    def at(self, t, max_gap=0.2):
        """
        Pose (x, y, yaw) at time t, interpolated; None if t is max_gap past either end.

        Also None inside a gap of more than max_gap between two poses (an odometry stall):
        a straight line across it is wrong for a turning car, and since 2026-12-04 a frame
        placed there also clears points (code review 2026-12-04).
        """
        if not self.poses or t < self.poses[0][0] - max_gap or t > self.poses[-1][0] + max_gap:
            return None
        prev = self.poses[0]
        if t <= prev[0]:
            return prev[1:]
        for cur in self.poses:
            if cur[0] >= t:
                if cur[0] - t < 1e-9:
                    return cur[1:]
                if cur[0] - prev[0] > max_gap:
                    return None
                f = (t - prev[0]) / (cur[0] - prev[0])
                da = math.atan2(math.sin(cur[3] - prev[3]), math.cos(cur[3] - prev[3]))
                return (prev[1] + f * (cur[1] - prev[1]), prev[2] + f * (cur[2] - prev[2]),
                        prev[3] + f * da)
            prev = cur
        return prev[1:]
