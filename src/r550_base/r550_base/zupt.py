"""Dual gyro-bias estimator (ZUPT + ScanStill) with zero rclpy/serial dependency."""

from __future__ import annotations

import collections

import numpy as np

# Ref: docs/PHYSICAL_DEFECTS.md#PHY-01 (ZUPT + ScanStill boot gyro re-zero bounds)
DEFAULT_ZUPT_MAX_REZERO_RADPS = 0.5
DEFAULT_SCAN_STILL_WINDOW_SEC = 1.0
DEFAULT_SCAN_STILL_TOL_M = 0.01


class GyroBias:
    """Zero-velocity update (ZUPT) gyro bias estimator with ScanStill boot re-zero."""

    def __init__(
        self,
        enabled: bool = True,
        still_time: float = 1.0,
        time_constant: float = 5.0,
        max_rate: float = 0.01,
        vx_eps: float = 0.005,
        wz_eps: float = 0.01,
        max_bias: float = 0.02,
        rezero_time: float = 0.5,
        rezero_std: float = 0.003,
        max_rezero: float = DEFAULT_ZUPT_MAX_REZERO_RADPS,
    ) -> None:
        if (
            still_time < 0
            or time_constant <= 0
            or max_rate <= 0
            or max_bias <= 0
            or rezero_time <= 0
            or rezero_std <= 0
            or max_rezero < max_bias
        ):
            raise ValueError('invalid ZUPT configuration')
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
        self.bias: list[float] = [0.0, 0.0, 0.0]
        self.still_since: float | None = None
        self.last_t: float | None = None
        self.updates = 0
        self.rejected = 0
        self.rezeros = 0
        self._window: collections.deque[tuple[float, tuple[float, float, float]]] = (
            collections.deque()
        )

    @property
    def learning(self) -> bool:
        """True once wheels have been stationary for at least still_time."""
        return (
            self.still_since is not None
            and self.last_t is not None
            and (self.last_t - self.still_since) >= self.still_time
        )

    @property
    def ready(self) -> bool:
        """True once at least one slow LPF update or fast re-zero has occurred."""
        return self.updates > 0 or self.rezeros > 0

    def update(
        self,
        t: float,
        vx: float,
        wz: float,
        gx: float,
        gy: float,
        gz: float,
        scene_still: bool = False,
    ) -> tuple[float, float, float]:
        """Process one gyro sample and return bias-corrected (gx, gy, gz)."""
        g = (gx, gy, gz)
        dt = 0.0 if self.last_t is None else min(max(t - self.last_t, 0.0), 0.5)
        self.last_t = t
        if not self.enabled:
            return g

        wheels_still = abs(vx) < self.vx_eps and abs(wz) < self.wz_eps
        if not wheels_still:
            self.still_since = None
            self._window.clear()
        else:
            if self.still_since is None:
                self.still_since = t
            if t - self.still_since >= self.still_time and dt > 0.0:
                if all(abs(g[i] - self.bias[i]) < self.max_rate for i in range(3)):
                    self._window.clear()
                    alpha = dt / (self.time_constant + dt)
                    limit = self.max_rezero if self.rezeros else self.max_bias
                    for i in range(3):
                        updated = self.bias[i] + alpha * (g[i] - self.bias[i])
                        self.bias[i] = max(-limit, min(limit, updated))
                    self.updates += 1
                elif scene_still:
                    self._rezero(t, g)
                else:
                    self._window.clear()
                    self.rejected += 1

        return (g[0] - self.bias[0], g[1] - self.bias[1], g[2] - self.bias[2])

    def _rezero(self, t: float, g: tuple[float, float, float]) -> None:
        self._window.append((t, g))
        while self._window and self._window[0][0] < t - self.rezero_time:
            self._window.popleft()
        if t - self._window[0][0] < 0.9 * self.rezero_time or len(self._window) < 3:
            return
        samples = np.array([item[1] for item in self._window], dtype=float)
        mean = samples.mean(axis=0)
        if samples.std(axis=0).max() <= self.rezero_std and np.abs(mean).max() <= self.max_rezero:
            self.bias = [float(val) for val in mean]
            self.rezeros += 1
            self._window.clear()


class ScanStill:
    """Lidar circular-shift stillness detector (~1 s window, <1 cm median diff)."""

    def __init__(
        self,
        window: float = DEFAULT_SCAN_STILL_WINDOW_SEC,
        max_shift: int = 12,
        tol: float = DEFAULT_SCAN_STILL_TOL_M,
        min_beams: int = 40,
        max_range: float = 3.0,
        fresh: float = 0.5,
    ) -> None:
        self.window = window
        self.max_shift = max_shift
        self.tol = tol
        self.min_beams = min_beams
        self.max_range = max_range
        self.fresh = fresh
        self._scans: collections.deque[tuple[float, np.ndarray]] = collections.deque()
        self._last: tuple[float, bool] | None = None

    def add(self, t: float, ranges) -> bool | None:
        """Register one LaserScan range array at time t (s) and return stillness or None."""
        arr = np.asarray(ranges, dtype=float)
        filtered = np.where(
            np.isfinite(arr) & (arr > 0.05) & (arr < self.max_range),
            arr,
            np.nan,
        )
        self._scans.append((t, filtered))
        while len(self._scans) > 1 and self._scans[1][0] <= t - self.window:
            self._scans.popleft()

        t0, old = self._scans[0]
        if t - t0 < 0.8 * self.window or len(old) != len(filtered):
            return None

        best_shift: int | None = None
        best_med: float | None = None
        for shift in range(-self.max_shift, self.max_shift + 1):
            diff = np.abs(filtered - np.roll(old, shift))
            valid = np.isfinite(diff)
            if int(valid.sum()) < self.min_beams:
                continue
            med = float(np.median(diff[valid]))
            if best_med is None or med < best_med:
                best_shift = shift
                best_med = med

        still = best_shift == 0 and best_med is not None and best_med < self.tol
        self._last = (t, still)
        return still

    def still(self, t: float) -> bool:
        """Return True if the latest stillness check is fresh and confirmed still."""
        return (
            self._last is not None
            and (t - self._last[0]) <= self.fresh
            and self._last[1]
        )
