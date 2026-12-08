"""
The gyro's scale measured on the field's walls, for the EKF (2026-11-30). Pure numpy.

Why (FIELD_REVIEW A5): the EKF's heading is the gyro integrated, and the gyro reads the
turning a little wrong, by a share that changes from day to day: 0.7 % less (11-13), 0.3 %
(11-20, 11-26), 0.1 % (11-28). A fixed gyro_scale (1.0032, fitted on 11-26) over-corrected
on 11-28 (Ray: a fix that only holds on the day it was fitted is not one). Walls do not
drift: the lidar shows the car's heading against them on every straight.

One scan: while the car turns slower than max_rate, its wall points (real returns
near..far m) are turned until they line up with x and y (the sum of the squared 1 cm
histograms of both is largest; 0.05 deg steps round the expected angle, a parabola
through the top three): the walls' direction, mod 90 deg. Real scans scatter 0.5-0.7 deg.

Why the scale and not the heading itself: the median of one straight is off by up to
+-1 deg (the 50 scans of a straight agree; probably the black foam's returns, like the slam
scan matching that under-counted turns by 2.3 %, FIELD_REVIEW A9). Pulling the EKF to each
second's wall heading (replayed on six 11-26 / 11-28 runs, tools/real/wall_heading_replay.py)
left the heading at the last pass of the start 1.0 deg off on average instead of 2.3 and
the position worse (3.8 instead of 3.0 cm); a 20 % pull 0.75 deg / 2.4 cm. The error grows
with the turning, by the gyro's scale error of that day: that slope is what is fitted.

How the slope is fitted (2026-12-01): each straight is its own reference. The first time
the car is on a straight (the heading turned, mod 360, tells which), its walls' direction
is kept; every later lap the same walls are measured again and the drift since then is
the gyro's error over that lap. k = the slope of drift against heading turned shared by
all straights, each with its own offset (fixed effects, per straight and lap one mean),
once min_repeats straights were seen again. So the walls need not be square to each other
and a straight's own +-1 deg offset cancels. The first version (one reference for all
straights, mod 90 deg, from 3/4 of a lap) was a little better on our field (heading at
the 16 start passes 0.49 deg on average against 1.52 with the gyro alone; this one 0.76,
the first lap still the gyro's) but on a 2-D field whose right wall was 5 deg off square it
fitted k 0.2-2.3 % wrong and left the heading up to 25 deg off, worse than the gyro alone;
this one: k right in three runs of four, not trusted in the fourth. Position at the passes:
2.19 cm (gyro) -> 1.83 (first version) -> 1.38 cm. Through the real EKF (three bags
replayed into ekf_node with config/ekf.yaml of wro2026_bringup and wall_heading_node,
2026-12-01): the 9 passes 1.56 -> 0.46 deg (from the second lap 1.98 -> 0.33), 2.44 ->
2.18 cm; the first version gave 0.27 deg, 1.70 cm.

Trusted only when |k| <= max_k (the gyro is off by 0.1-0.7 %) and no straight's lap is
more than max_resid_deg off the fitted line; otherwise, or before, heading() is None and
the EKF keeps the gyro alone, as before. Walls more than search_deg off where they should
be (a gyro off by more than 1.4 %: 5 deg a lap) are not found: nothing is sent either.

heading(): the gyro heading (integrated here from the EKF's first heading, the same frame)
with k x heading turned taken out, for the EKF as an absolute heading.
"""
from collections import deque
import math

import numpy as np

QUARTER = math.pi / 2.0


def wrap45(a):
    """Angle mod 90 deg, in -45..45 deg (rad)."""
    return (a + QUARTER / 2.0) % QUARTER - QUARTER / 2.0


def wrap(a):
    """Angle in -pi..pi."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def straightness(px, py, ang, bin_m=0.01):
    """How well the points line up with the axes after turning them by -ang (higher: better)."""
    c, s = math.cos(ang), math.sin(ang)
    total = 0.0
    for w in (c * px + s * py, -s * px + c * py):
        h = np.bincount(np.floor((w - w.min()) / bin_m).astype(int))
        total += float((h.astype(float) ** 2).sum())
    return total


def wall_angle(px, py, guess=None, half=math.radians(3.0), step=math.radians(0.05),
               bin_m=0.01):
    """
    Return (angle, at_edge): the turn (rad, mod 90) that lines the points up with the axes.

    guess: search guess +- half; None: a coarse search over 90 deg first (0.5 deg steps),
    then +-1 deg round its best. at_edge: the best was at the end of the search (the
    real one may be outside it).
    """
    if guess is None:
        coarse = np.arange(-QUARTER / 2.0, QUARTER / 2.0, math.radians(0.5))
        guess = coarse[int(np.argmax([straightness(px, py, a, bin_m) for a in coarse]))]
        half = math.radians(1.0)
    grid = guess + np.arange(-half, half + 1e-9, step)
    sc = np.array([straightness(px, py, a, bin_m) for a in grid])
    i = int(np.argmax(sc))
    if i in (0, len(sc) - 1):
        return wrap45(float(grid[i])), True
    a, b, c = sc[i - 1], sc[i], sc[i + 1]
    den = a - 2.0 * b + c
    off = 0.5 * (a - c) / den if den < 0.0 else 0.0
    return wrap45(float(grid[i] + off * step)), False


class WallHeading:
    """See the module docstring: start, on_gyro, on_scan, heading."""

    def __init__(self, laser_x=0.13, near=0.3, far=4.0, min_points=80, max_rate=0.1,
                 gate_deg=10.0, match_deg=20.0, min_scans=100, min_repeats=2, max_k=0.015,
                 max_resid_deg=1.5, keep_s=3.0, search_deg=5.0):
        """Set the limits (m, rad/s, deg, s); see the module docstring."""
        self.search = math.radians(search_deg)
        self.laser_x = laser_x
        self.near, self.far = near, far
        self.min_points = min_points
        self.max_rate = max_rate
        self.gate = math.radians(gate_deg)
        self.match = math.radians(match_deg)
        self.min_scans = min_scans
        self.min_repeats = min_repeats
        self.max_k = max_k
        self.max_resid = math.radians(max_resid_deg)
        self.keep_s = keep_s
        self.yaw0 = None                 # gyro heading at the first message (rad)
        self.yaw = None                  # gyro heading now (rad, unwrapped)
        self.gyro = deque()              # (t, gyro heading, yaw rate)
        self.straights = []              # (heading turned mod 360 there, turned, wall dir.)
        self.rows = []                   # (straight, lap, turned, wall direction - first)
        self.k = None                    # scale error: error / heading turned
        self.k_fit = None                # the last fit, also when not trusted
        self.resid = None                # largest residual of the last fit (rad)
        self.counts = {'used': 0, 'turning': 0, 'few_points': 0, 'no_gyro': 0, 'edge': 0,
                       'gate': 0, 'untrusted': 0}

    def start(self, yaw):
        """Start the gyro heading at yaw (rad): the EKF's heading (its frame)."""
        if self.yaw is None:
            self.yaw0 = self.yaw = yaw

    def on_gyro(self, t, rate):
        """Integrate the gyro's yaw rate (rad/s) at time t (s); needs start() first."""
        if self.yaw is None:
            return
        if self.gyro:
            t1, _, r1 = self.gyro[-1]
            dt = t - t1
            if dt <= 0.0:
                return
            self.yaw += 0.5 * (rate + r1) * min(dt, 0.2)
        self.gyro.append((t, self.yaw, rate))
        while len(self.gyro) > 2 and t - self.gyro[0][0] > self.keep_s:
            self.gyro.popleft()

    def _gyro_at(self, t):
        """(gyro heading, rate) interpolated at t, or None outside the history."""
        if len(self.gyro) < 2 or not self.gyro[0][0] <= t <= self.gyro[-1][0] + 0.05:
            return None
        g = np.array(self.gyro)
        return float(np.interp(t, g[:, 0], g[:, 1])), float(np.interp(t, g[:, 0], g[:, 2]))

    def points(self, ranges, angle_min, angle_increment):
        """Real returns near..far m as (x, y) in base_link (m)."""
        r = np.asarray(ranges, dtype=float)
        a = angle_min + angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > self.near) & (r < self.far)
        return self.laser_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])

    def on_scan(self, t, ranges, angle_min, angle_increment):
        """
        Use one /scan taken at t (s, the middle of its turn).

        Return the gyro heading's error on it (rad) or None (not used, see counts).
        """
        now = self._gyro_at(t)
        if now is None:
            self.counts['no_gyro'] += 1
            return None
        yaw, rate = now
        if abs(rate) > self.max_rate:
            self.counts['turning'] += 1
            return None
        px, py = self.points(ranges, angle_min, angle_increment)
        if len(px) < self.min_points:
            self.counts['few_points'] += 1
            return None
        th = yaw - self.yaw0
        place = th % (2.0 * math.pi)
        near = [i for i, (p, _, _) in enumerate(self.straights)
                if abs(wrap(place - p)) < self.match]
        if not near:                     # a straight not seen before: its own reference
            beta, _ = wall_angle(px, py)
            self.straights.append((place, th, wrap45(yaw + beta)))
            self.rows.append((len(self.straights) - 1, 0, th, 0.0))
            self.counts['used'] += 1
            return 0.0
        i = near[0]
        _, th0, w0 = self.straights[i]
        drift = 0.0 if self.k is None else self.k * (th - th0)
        # search round where its walls should be now (the k so far): round the raw heading,
        # scans with the largest errors fell on the search's edge (replay 11-30)
        beta, edge = wall_angle(px, py, wrap45(w0 + drift - yaw), half=self.search)
        if edge:
            self.counts['edge'] += 1
            return None
        diff = wrap45(yaw + beta - w0)   # this straight's walls now minus the first time
        if abs(diff) > self.gate:
            self.counts['gate'] += 1
            return None
        self.counts['used'] += 1
        self.rows.append((i, int(round((th - th0) / (2.0 * math.pi))), th, diff))
        self._fit()
        return diff

    def _fit(self):
        """
        Fit k on the straights seen on more than one lap (see the module docstring).

        Per straight and lap: the mean heading turned and the median wall drift; k is the
        slope shared by all straights, each with its own offset (fixed effects). Trusted
        when min_repeats straights were seen again a lap later, |k| <= max_k and no lap of
        a straight is more than max_resid off the line.
        """
        if len(self.rows) < self.min_scans:
            return
        r = np.array(self.rows)
        groups = {}
        for i, lap, th, d in r:
            groups.setdefault((int(i), int(lap)), []).append((th, d))
        visits = {}
        for (i, lap), v in groups.items():
            v = np.array(v)
            visits.setdefault(i, []).append((float(v[:, 0].mean()), float(np.median(v[:, 1]))))
        repeated = [np.array(v) for v in visits.values() if len(v) >= 2]
        if len(repeated) < self.min_repeats:
            return
        num = den = 0.0
        for v in repeated:
            x, y = v[:, 0] - v[:, 0].mean(), v[:, 1] - v[:, 1].mean()
            num += float((x * y).sum())
            den += float((x * x).sum())
        if den <= 0.0:
            return
        k = num / den
        resid = max(float(np.abs((v[:, 1] - v[:, 1].mean()) - k * (v[:, 0] - v[:, 0].mean())
                                 ).max()) for v in repeated)
        self.k_fit, self.resid = k, resid
        if abs(k) > self.max_k or resid > self.max_resid:
            self.counts['untrusted'] += 1
            self.k = None                # not a field this can read: the gyro alone
            return
        self.k = k

    def heading(self, t=None):
        """
        Return the gyro heading with the scale error taken out (rad), or None (no k yet).

        t (s): carry it from the last gyro message to t with that message's rate (at most
        0.1 s): the gyro comes at 20 Hz, and in a full-lock turn (0.25 rad/s) a heading
        50 ms old would pull the EKF 0.7 deg back.
        """
        if self.k is None or self.yaw is None or not self.gyro:
            return None
        t1, yaw, rate = self.gyro[-1]
        if t is not None:
            yaw += rate * min(max(t - t1, 0.0), 0.1)
        return wrap(yaw - self.k * (yaw - self.yaw0))
