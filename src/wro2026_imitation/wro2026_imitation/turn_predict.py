"""
When to go full lock at a corner, by predicting the turn (2026-11-23). Pure numpy, no ROS.

Ray (2026-11-20): stop re-tuning corner_ahead; a fixed "lock this far before the end of
the inner wall" ignores where the car is in the corridor, its heading, the radius it
really drives on that side and the steering lag. On 11-20 the same 0.14 m passed ten
left corners and cut the first right corner: the car turns 0.292 m to the right but
0.403 m to the left (0.362 m since the firmware of 2026-12-01, commanded 0.315 m).

So at every scan near a corner, predict the turn. The path uses only measured physics
(tools/real/steer_lag.py --steering on the 11-13 / 11-20 bags, 266 command changes):
  steering   a rate-limited servo: the curvature moves towards the commanded one at
             rate 13 (1/m)/s (median; p25 10.5, p75 14.6), starting dead 0.27 s after the
             scan = 0.18 s from base_node's command (curvature moved 0.3 1/m after 0.20 s)
             + 0.09 s from the lidar measuring to that command (half a 0.1 s turn of the
             lidar, scan_memory_node 0.018 s, bc_node publishing every 0.05 s)
  full lock  driven curvature 2.48 1/m to the left (radius 0.403 m), -3.43 to the right
             (0.292 m); the 2026-11-20 circles gave 0.394 / 0.293 m. 2026-12-02: left
             2.76 (0.362 m, firmware of 12-01 commanded 0.315 m); right unchanged
  now        the car's curvature now (gyro / speed) and the curvature its current command
             drives (CornerPolicy's table): until the lock acts the steering keeps moving
             to the current command. A car just told to straighten after a right
             correction is still turning right at the scan (11-20 run 6, corner 2: -1.2
             at the command, -2.8 0.3 s before).
The obstacles are the filled scan's points (measured and remembered walls). The clearance
of a turn is the smallest gap between any point and the car's outline anywhere along the
path, measured like the too_close stop (rectangle grown on every side).

ready() decides on every scan. If full lock now would touch something, the side touched
first tells which way is wrong: the inner side (the island) = too early, wait; the outer
side or the bumper (the wall ahead) = too late, lock at once. If it touches nothing, it
compares the clearance of locking now with locking after driving on with the current
command for another d = 0.01, 0.02, ... m: too early, waiting gives more room on the
island side; too late, less on the wall-ahead side. The turn starts on the first scan
where locking now leaves the most room: both sides then get the same room (the top of the
curve), and every scan of waiting would only take room away.

Checked (2026-11-23): 2-D field with the measured car, both ways pass (closest 2.9 cm
ccw, 4.7 cm cw; no single corner_ahead passes both); replaying the 11-20 field runs, it
says the cw lock of run 7 came while the turn would touch the inner side first (the car
did) and the run-1 lock 1 cm early (it latched at the inner corner). Camera wall points
that are 5-15 cm off make it see walls that are not there (run 6 corners 6 and 10).
"""
import math

import numpy as np

# Car outline from the rear axle (base_link) (R550_HARDWARE.md); lidar 0.13 m ahead (urdf).
FRONT, REAR, HALF_WIDTH, LASER_X = 0.24, 0.031, 0.09, 0.13

# Commanded full lock (m): right = the firmware's minimum; left down to 0.315 m since the
# firmware of 2026-12-01 (0.35 m before).
FULL_LOCK_RIGHT, FULL_LOCK_LEFT = 0.35, 0.315

# The measured steering, the one table the corner rule (driven_for), the predicted stop and
# field_sim.Car all use (code review 2026-12-04: it was kept in three places): commanded
# curvature (wz / vx) -> curvature the car drives (1/m, + = left), linear in between.
# Steady gyro z / speed while a command was held >= 0.6 s at 0.1 m/s, median over the
# 11-13 / 11-20 field bags (tools/real/steer_lag.py --steering). Not symmetric: the 0.5 m
# turn drives 0.496 m to the left but 0.373 m to the right, and straight drifts left
# (7.5 m radius). Full lock: right 0.35 m drives 0.292 m; left 0.315 m drives 0.362 m
# (2026-12-02 floor circles, tools/real/orin_floor_turns.sh: 0.363 / 0.361 m). The 2026-12-01
# air test supports the line for the small turns: the front wheels at a 1.0 m left command
# stood at 8.4 / 10.0 deg, between straight and the 0.5 m turn's 15.4 / 16.4.
STEER_CMD = (-1.0 / FULL_LOCK_RIGHT, -2.0, 0.0, 2.0, 1.0 / FULL_LOCK_LEFT)
STEER_CURV = (-3.43, -2.68, 0.13, 2.02, 2.76)
# the car until 2026-12-01: left full lock commanded 0.35 m, driven 0.403 m (0.399 m on the
# 12-02 floor)
STEER_CMD_1125 = (-1.0 / FULL_LOCK_RIGHT, -2.0, 0.0, 2.0, 1.0 / FULL_LOCK_RIGHT)
STEER_CURV_1125 = (-3.43, -2.68, 0.13, 2.02, 2.48)

LONG_AGO = 1e9      # m driven since a command was sent: it acts already
MAX_PATH = 6.0      # m: a path is cut here if done never comes (a turn + unwind is < 1 m)
SENT_KEEP = 0.1     # m: sent commands older than this act already, only the newest of them
#                     is kept; at least twice dead x speed (sent_keep): 0.1 m up to 0.18 m/s


def queued_of(sent, odo, driven, skip=()):
    """
    Return the commands sent as [(m driven since it was sent, driven curvature)].

    sent: [(driven distance when sent, label)] oldest first (remember); odo: driven
    distance now (m); driven: curvature per label (1/m); labels in skip are left out.
    The queued argument of TurnPredictor.schedule.
    """
    return [(odo - o, driven[lab]) for o, lab in sent if lab not in skip]


def sent_keep(speed, dead):
    """
    Return how far back (m) sent commands may still be on their way to the steering.

    A command acts dead s later: twice the distance driven in that time, at least
    SENT_KEEP. Until 2026-12-06 always SENT_KEEP, too short above 0.37 m/s (code review).
    """
    return max(SENT_KEEP, 2.0 * abs(speed) * dead)


def remember(sent, odo, label, keep=SENT_KEEP):
    """
    Add label to sent (in place) if it is a new command; drop what acts already.

    Kept: the commands still on their way to the steering (sent within keep m, see
    sent_keep) and the one before them, which the steering is still turning to.
    """
    if not sent or sent[-1][1] != label:
        sent.append((odo, label))
    while len(sent) > 1 and odo - sent[1][0] > keep:
        sent.pop(0)


class TurnPredictor:
    """Predicted full-lock turn and its clearance; see the module docstring."""

    def __init__(self, k_full_left=2.76, k_full_right=-3.43, dead=0.27, rate=13.0, speed=0.1,
                 sweep_deg=90.0, reach=1.2, step=0.02, wait=0.25, wait_step=0.01, margin=0.2,
                 k_straight=None, sweep_from_now=False):
        """
        Set the measured steering and how the turn is searched.

        k_full_left / k_full_right: driven curvature at full lock (1/m); dead (s), rate
        (1/m/s): the steering, see the module docstring; speed (m/s) turns times into
        distances; sweep_deg: how far round the turn is followed; reach: points farther
        than this from the rear axle are ignored (m); step: path resolution (m; 0.02 m of
        path moves the outline's corners about 3 cm, the gap error between samples is
        < 0.3 mm); wait, wait_step: longest wait looked at and its resolution (m; 0.01 =
        one scan at 0.1 m/s); margin: points farther than this from the swept area are
        skipped (m; a clearance above it is not told apart from 'no point', the field's
        corridors give < 0.12 m).
        k_straight: driven curvature of the straight command (1/m). Given, a turn's path
        goes on after the lock: the straight command sent when the sweep is done acts
        dead s later and the servo comes back at its rate (at 0.3 m/s another 18-24 deg
        over 14-16 cm; 2026-12-04). None: the path ends with the lock (before 12-04).
        sweep_from_now: a sweep counts from the heading now, not from where a later lock
        is commanded. The corner rule ends its lock at a heading (from the walls), so a
        lock after driving on for wait m turns less or more by what that drive turned;
        counted from the lock, the later-lock paths ended 75-119 deg instead of 90
        (code review, 2026-12-04).
        """
        if (k_full_left <= 0 or k_full_right >= 0 or min(speed, step, wait, wait_step, rate) <= 0
                or dead < 0 or wait < wait_step):
            raise ValueError('k_full_left > 0 > k_full_right; speed, steps, wait, rate > 0; '
                             'wait >= wait_step; dead >= 0')
        self.k_full = {1.0: k_full_left, -1.0: k_full_right}
        self.dead, self.rate = dead, rate
        self.speed = speed
        self.sweep = math.radians(sweep_deg)
        self.reach = reach
        self.step = step
        self.substep = 0.0025            # m: steering integration (0.025 s at 0.1 m/s)
        self.margin = margin
        self.waits = np.arange(0.0, wait + 1e-9, wait_step)
        self.k_straight = k_straight
        self.sweep_from_now = sweep_from_now

    def schedule(self, k0, k_cmd=None, queued=None):
        """
        Return where along the path each command already sent starts to act.

        [(path distance from which it acts, m; driven curvature, 1/m)] of the commands
        already sent. queued: [(how far the car has driven since it was sent, m; driven
        curvature)] oldest first, the last one is the current command: a command acts
        dead s after it was sent, so the ones sent within the last dead s are still on
        their way (11-20 run 6 corner 2: "straight" sent 0.15 s before the lock while the
        car was still turning right). k_cmd alone: one command sent long ago. Neither: the
        car keeps its curvature k0.
        """
        if queued is None:
            queued = [(LONG_AGO, k0 if k_cmd is None else k_cmd)]
        dead_m = self.dead * self.speed
        return [(dead_m - age, k) for age, k in queued]

    def path(self, sign, k0=0.0, k_cmd=None, wait=0.0, queued=None, sweep=None):
        """
        Return the rear-axle poses of the predicted turn.

        Rear-axle poses (n, 3: x, y, yaw) in today's base_link frame: drive on with the
        current command for wait m, then full lock to the left (sign +1) or right (-1),
        until the heading has turned sweep_deg (or sweep, rad: the rest of a turn in
        progress) from where the lock was commanded; with k_straight, then the straight
        command until the wheels are straight again (the turn as the corner rule drives
        it: sweep is where it sends straight).
        k0: curvature now (1/m); k_cmd / queued: the commands already sent (schedule).
        """
        sweep = self.sweep if sweep is None else sweep
        sched = self.schedule(k0, k_cmd, queued)
        k_lock = self.k_full[sign]
        sched.append((wait + self.dead * self.speed, k_lock))   # the lock
        yaw_lock = [None]

        def done(s, yaw, k):
            if yaw_lock[0] is None and s >= wait - 1e-9:
                yaw_lock[0] = 0.0 if self.sweep_from_now else yaw
            return yaw_lock[0] is not None and sign * (yaw - yaw_lock[0]) >= sweep

        poses, k_end = self._integrate(sched, k0, done)
        if self.k_straight is None:
            return poses
        dead_m, ks = self.dead * self.speed, self.k_straight
        # the lock still acts until the straight command does (dead m later)
        rest, _ = self._integrate([(0.0, k_lock), (dead_m, ks)], k_end,
                                  lambda s, yaw, k: s >= dead_m - 1e-9 and abs(k - ks) < 1e-9)
        x, y, yaw = poses[-1]
        c, si = math.cos(yaw), math.sin(yaw)
        rest = np.column_stack([x + c * rest[1:, 0] - si * rest[1:, 1],
                                y + si * rest[1:, 0] + c * rest[1:, 1], yaw + rest[1:, 2]])
        return np.vstack([poses, rest])

    def drive_on(self, k0=0.0, k_cmd=None, queued=None, length=0.05, sign=0.0, sweep=None):
        """
        Return the rear-axle poses of driving on with the commands already sent.

        No new command: the path the car takes if nothing changes before it can stop.
        At least length m; with sweep (rad), also until the heading has turned that much
        towards sign (+1 left, -1 right; a turn in progress). Same physics as path.
        """
        sched = self.schedule(k0, k_cmd, queued)

        def done(s, yaw, k):
            return s >= length - 1e-9 and (sweep is None or sign * yaw >= sweep)

        return self._integrate(sched, k0, done)[0]

    def _integrate(self, sched, k0, done):
        """Return the poses (n, 3) with the schedule's commands until done, and k there."""
        starts = [st for st, _ in sched]
        targets = [k0] + [k for _, k in sched]
        h = self.substep                 # the steering is integrated finely: with the 2 cm
        dk = self.rate * h / self.speed  # pose step, the 2.7 cm dead distance became 4 cm
        every = max(1, int(round(self.step / h)))
        x = y = yaw = s = 0.0
        k = k0
        poses = [(0.0, 0.0, 0.0)]
        n = 0
        while s < MAX_PATH:
            if done(s, yaw, k):
                break
            i = 0
            while i < len(starts) and starts[i] <= s + 1e-9:
                i += 1
            target = targets[i]
            k1 = k + min(max(target - k, -dk), dk)
            mid = yaw + 0.25 * (k + k1) * h
            x += h * math.cos(mid)
            y += h * math.sin(mid)
            yaw += 0.5 * (k + k1) * h
            k = k1
            s += h
            n += 1
            if n % every == 0:
                poses.append((x, y, yaw))
        if n % every:                    # the end between two samples
            poses.append((x, y, yaw))
        return np.array(poses), k

    def gaps(self, px, py, poses):
        """
        Return each point's smallest gap to the car outline over the poses (m).

        px, py: points in the base_link frame (nan = none: inf); poses from path /
        drive_on. Measured like the too_close stop (rectangle grown on every side).
        """
        px, py = np.asarray(px, float), np.asarray(py, float)
        out = np.full(len(px), np.inf)
        p = np.asarray(poses, float)
        ext = math.hypot(FRONT, HALF_WIDTH) + self.margin
        keep = (np.isfinite(px) & np.isfinite(py)
                & (px >= p[:, 0].min() - ext) & (px <= p[:, 0].max() + ext)
                & (py >= p[:, 1].min() - ext) & (py <= p[:, 1].max() + ext))
        if not keep.any():
            return out
        dx, dy = px[keep][None, :] - p[:, :1], py[keep][None, :] - p[:, 1:2]
        c, s = np.cos(p[:, 2:3]), np.sin(p[:, 2:3])
        u, w = c * dx + s * dy, -s * dx + c * dy
        g = np.maximum(np.maximum(u - FRONT, -REAR - u), np.abs(w) - HALF_WIDTH)
        out[keep] = g.min(axis=0)
        return out

    def _near(self, px, py, sign, k0, k_cmd, queued, sweep=None):
        """Points that can be the closest one (box round the longest-wait path, + margin)."""
        p = np.vstack([self.path(sign, k0, k_cmd, 0.0, queued, sweep),
                       self.path(sign, k0, k_cmd, self.waits[-1], queued, sweep)])
        ext = math.hypot(FRONT, HALF_WIDTH) + self.margin
        return (np.isfinite(px) & np.isfinite(py) & (np.hypot(px, py) <= self.reach)
                & (px >= p[:, 0].min() - ext) & (px <= p[:, 0].max() + ext)
                & (py >= p[:, 1].min() - ext) & (py <= p[:, 1].max() + ext))

    def _curves(self, sign, px, py, k0, k_cmd, waits, queued=None, island=None, sweep=None,
                corner=None):
        """
        Return the clearance and the side of the first contact, per wait.

        corner (2026-11-30): the island's end (x, y, wall direction) in base_link, if the
        corner rule knows it. A turn whose last pose (with k_straight: once the wheels are
        straight again; without: when the sweep is done) leaves the rear axle less than
        HALF_WIDTH past that end along the wall has not gone round the corner: it counts as
        touching the inner side (too early) by how much it is short. In a 1.0 m WRO
        corridor nothing else stops an early lock: the clockwise turn (0.29 m) fitted in
        the corridor before the island's end and left the car facing the island (2-D
        field, 0 of 12 laps); waits beyond the 0.25 m looked at were never compared.

        Per wait: (clearance, first contact on the inner side?). The side is that of the
        point the outline touches first: with island (a mask like px: the points that are
        the island, from where the corner rule found its wall and end) whether that point
        is the island; without, the sign of its lateral offset in the car frame at that
        pose (a point right ahead of the bumper counts as outer; wrong for a car pointing
        into the island, whose bumper then touches the island's wall right ahead). At the
        first contact the point only just touches the outline, so its side is clear;
        deeper in, a point the path runs straight through has none.
        """
        waits = self.waits if waits is None else np.asarray(waits, float)
        px, py = np.asarray(px, float), np.asarray(py, float)
        keep = self._near(px, py, sign, k0, k_cmd, queued, sweep)
        room = np.full(len(waits), np.inf)
        inner = np.zeros(len(waits), bool)
        if not keep.any():
            for i, d in enumerate(waits if corner is not None else ()):
                short = self._short_of(self.path(sign, k0, k_cmd, d, queued, sweep)[-1], corner)
                if short < 0.0:
                    room[i], inner[i] = short, True
            return room, inner
        isl = None if island is None else np.asarray(island, bool)[keep]
        qx, qy = px[keep][None, :], py[keep][None, :]
        for i, d in enumerate(waits):
            p = self.path(sign, k0, k_cmd, d, queued, sweep)
            dx, dy = qx - p[:, :1], qy - p[:, 1:2]
            c, s = np.cos(p[:, 2:3]), np.sin(p[:, 2:3])
            u, w = c * dx + s * dy, -s * dx + c * dy                 # points in the car frame
            g = np.maximum(np.maximum(u - FRONT, -REAR - u), np.abs(w) - HALF_WIDTH)
            per_pose = g.min(axis=1)
            room[i] = per_pose.min()
            if room[i] < 0.0:
                h = int(np.argmax(per_pose < 0.0))
                j = int(np.argmin(g[h]))
                inner[i] = (isl[j] if isl is not None
                            else sign * w[h, j] > 0.0 and u[h, j] <= FRONT)
            short = self._short_of(p[-1], corner)
            if short < 0.0:                                     # not round the corner yet
                room[i], inner[i] = min(room[i], short), True
        return room, inner

    @staticmethod
    def _short_of(pose, corner):
        """How far the turn's last pose is past the island's end, less HALF_WIDTH (m)."""
        if corner is None:
            return np.inf
        ex, ey, wyaw = corner
        return ((pose[0] - ex) * math.cos(wyaw) + (pose[1] - ey) * math.sin(wyaw)
                - HALF_WIDTH)

    def ready(self, sign, px, py, k0=0.0, k_cmd=None, queued=None, island=None, sweep=None,
              corner=None):
        """
        Decide whether to lock now.

        (lock now?, clearance now, best clearance of a later lock, its wait in m).
        k0, k_cmd, queued: the steering now, see path. island: which points are the
        island (see _curves), if known. sweep: the turn's heading change (rad; default
        sweep_deg), less for the rest of a turn in progress. corner: the island's end, if
        known: a turn that ends before it is too early (see _curves).

        If full lock now would touch something: the inner side first (the island) means
        too early, wait; the outer side or the bumper first (the wall ahead) means too
        late, lock at once (waiting only brings the wall nearer). If it touches nothing:
        lock when no wait looked at leaves more room. (Scores that mixed both cases did
        not work: the depth of the deepest point stops growing at half the car's width,
        so far too early and a little too early looked the same and the car locked 0.2 m
        early in the 2-D field; "distance before the first contact" ties along a long
        inner wall, or prefers driving straight into the wall ahead.)
        """
        room0, inner0 = self._curves(sign, px, py, k0, k_cmd, self.waits[:1], queued, island,
                                     sweep, corner)
        if not np.isfinite(room0[0]):
            return False, float(room0[0]), float(room0[0]), 0.0
        if room0[0] < 0.0:
            return (not inner0[0]), float(room0[0]), float(room0[0]), 0.0
        # a few waits first: before the window one of them already leaves more room
        n = len(self.waits)
        first = sorted({1, n // 5, n // 2, n - 1})
        room = np.full(n, -np.inf)
        room[0] = room0[0]
        room[first] = self._curves(sign, px, py, k0, k_cmd, self.waits[first], queued,
                                   sweep=sweep, corner=corner)[0]
        if not room[first].max() > room[0] + 1e-4:
            rest = [i for i in range(2, n) if i not in first]
            room[rest] = self._curves(sign, px, py, k0, k_cmd, self.waits[rest], queued,
                                      sweep=sweep, corner=corner)[0]
        best = int(np.argmax(room[1:])) + 1
        now_ok = bool(room[0] >= room[best] - 1e-4)
        return now_ok, float(room[0]), float(room[best]), float(self.waits[best])
