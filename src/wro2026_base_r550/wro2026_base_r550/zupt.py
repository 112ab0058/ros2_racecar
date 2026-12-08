"""
Zero-velocity update (ZUPT) of the gyro bias. Pure logic, no ROS.

Why: the firmware zeroes the gyro with ONE sample at second 10 after power-on,
and the bias keeps changing while the board warms up (2026-10-20: 0.61 deg/min
right after boot vs 0.25 deg/min an hour later). Each minute of that is
heading error for the EKF.

Idea: an Ackermann car whose rear wheels do not turn cannot yaw (no turning on
the spot). So when the wheels have been still for still_time, whatever the gyro
reads is bias: follow it with a low-pass filter (time_constant) and subtract it.
Every stop re-zeroes the gyro, also after temperature changes.

Safety against learning a real rotation as bias (car carried by hand, wheels
lifted): samples further than max_rate from the current bias are not used.
The bias is clamped to max_bias.

A wrong zero at power-on (2026-12-05 field: -0.086 rad/s, the car was likely moving
at second 10; 1000 x the usual bias) is further than max_rate: the old rule never
learnt it and the EKF heading turned 5 deg/s with the car standing (187 deg in
38 s), which smeared the scan memory into arcs and broke the start (LOGBOOK 12-06).
The gyro alone cannot tell such a zero from a car carried round by hand; the lidar
can: scene_still (ScanStill: the scan 1 s ago lines up with this one without turning
it) says the car does not turn, so a steady reading is bias whatever its size. Then
the bias is re-zeroed at once to the mean of the last rezero_time s (steady: every
axis within rezero_std; at most max_rezero).
"""
import collections

import numpy as np


class GyroBias:
    def __init__(self, enabled=True, still_time=1.0, time_constant=5.0, max_rate=0.01,
                 vx_eps=0.005, wz_eps=0.01, max_bias=0.02, rezero_time=0.5,
                 rezero_std=0.003, max_rezero=0.5):
        if (still_time < 0 or time_constant <= 0 or max_rate <= 0 or max_bias <= 0
                or rezero_time <= 0 or rezero_std <= 0 or max_rezero < max_bias):
            raise ValueError('bad ZUPT settings')
        self.enabled = enabled
        self.still_time = still_time
        self.time_constant = time_constant
        self.max_rate = max_rate
        self.vx_eps = vx_eps
        self.wz_eps = wz_eps
        self.max_bias = max_bias
        self.rezero_time = rezero_time
        self.rezero_std = rezero_std
        self.max_rezero = max_rezero
        self.bias = [0.0, 0.0, 0.0]
        self.still_since = None
        self.last_t = None
        self.updates = 0
        self.rejected = 0
        self.rezeros = 0
        self.window = collections.deque()      # (t, g) far from the bias, scene still

    @property
    def learning(self):
        return self.still_since is not None and self.last_t is not None and \
            self.last_t - self.still_since >= self.still_time

    def update(self, t, vx, wz, gx, gy, gz, scene_still=False):
        """
        One feedback frame at time t (s). Returns the corrected (gx, gy, gz).

        scene_still: the lidar says the car does not turn (ScanStill.still); only then
        is a reading far from the bias taken as a wrong zero (re-zeroed).
        """
        g = (gx, gy, gz)
        dt = 0.0 if self.last_t is None else min(max(t - self.last_t, 0.0), 0.5)
        self.last_t = t
        if not self.enabled:
            return g
        wheels_still = abs(vx) < self.vx_eps and abs(wz) < self.wz_eps
        if not wheels_still:
            self.still_since = None
            self.window.clear()
        else:
            if self.still_since is None:
                self.still_since = t
            if t - self.still_since >= self.still_time and dt > 0:
                if all(abs(g[i] - self.bias[i]) < self.max_rate for i in range(3)):
                    self.window.clear()
                    a = dt / (self.time_constant + dt)
                    limit = self.max_rezero if self.rezeros else self.max_bias
                    for i in range(3):
                        b = self.bias[i] + a * (g[i] - self.bias[i])
                        self.bias[i] = max(-limit, min(limit, b))
                    self.updates += 1
                elif scene_still:
                    self._rezero(t, g)
                else:
                    self.window.clear()
                    self.rejected += 1
        return tuple(g[i] - self.bias[i] for i in range(3))

    def _rezero(self, t, g):
        """Collect a reading the lidar says is no turn; re-zero once rezero_time is steady."""
        self.window.append((t, g))
        while self.window and self.window[0][0] < t - self.rezero_time:
            self.window.popleft()
        if t - self.window[0][0] < 0.9 * self.rezero_time or len(self.window) < 3:
            return
        a = np.array([w[1] for w in self.window])
        mean = a.mean(axis=0)
        if a.std(axis=0).max() <= self.rezero_std and np.abs(mean).max() <= self.max_rezero:
            self.bias = [float(v) for v in mean]
            self.rezeros += 1
            self.window.clear()


class ScanStill:
    """
    Is the car turning? The lidar answers without the gyro.

    The newest scan against the one about window s before: the circular shift of the
    beams (at most max_shift each way) that lines them up best. Still = no shift wins
    and the beams then agree (median |difference| below tol, over at least min_beams
    beams with a return in both, ranges below max_range). A car turning 0.05 rad/s
    turns 2.9 deg (3.8 beams of 0.75 deg) in 1 s; one standing gives shift 0.
    """

    def __init__(self, window=1.0, max_shift=12, tol=0.01, min_beams=40, max_range=3.0,
                 fresh=0.5):
        self.window = window
        self.max_shift = max_shift
        self.tol = tol
        self.min_beams = min_beams
        self.max_range = max_range
        self.fresh = fresh
        self.scans = collections.deque()       # (t, ranges)
        self.last = None                       # (t, still?)

    def add(self, t, ranges):
        """Take one scan at time t (s); return whether the scene is still (or None)."""
        r = np.asarray(ranges, dtype=float)
        r = np.where(np.isfinite(r) & (r > 0.05) & (r < self.max_range), r, np.nan)
        self.scans.append((t, r))
        while len(self.scans) > 1 and self.scans[1][0] <= t - self.window:
            self.scans.popleft()
        t0, old = self.scans[0]
        if t - t0 < 0.8 * self.window or len(old) != len(r):
            return None
        best, best_med = None, None
        for s in range(-self.max_shift, self.max_shift + 1):
            d = np.abs(r - np.roll(old, s))
            ok = np.isfinite(d)
            if ok.sum() < self.min_beams:
                continue
            med = float(np.median(d[ok]))
            if best_med is None or med < best_med:
                best, best_med = s, med
        still = best == 0 and best_med is not None and best_med < self.tol
        self.last = (t, still)
        return still

    def still(self, t):
        """Return True if the newest comparison (at most fresh s old) said still."""
        return self.last is not None and t - self.last[0] <= self.fresh and self.last[1]
