"""Planar midpoint odometry integrator and frame rate meter (pure logic, no rclpy)."""

from __future__ import annotations

import collections
import math


def normalize_angle(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    """Return (x, y, z, w) quaternion for planar rotation about +z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class OdomIntegrator:
    """Midpoint planar odometry integration with large-gap protection."""

    def __init__(self, max_gap: float = 0.5) -> None:
        self.max_gap = max_gap
        self.gaps = 0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.wz = 0.0
        self.last_t: float | None = None

    def reset(self) -> None:
        """Reset pose and velocity estimates to the origin."""
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.wz = 0.0
        self.last_t = None

    def update(self, t: float, vx: float, wz: float) -> None:
        """Advance pose to timestamp t (s) using midpoint integration."""
        self.vx, self.wz = vx, wz
        prev_t, self.last_t = self.last_t, t
        if prev_t is None:
            return
        dt = t - prev_t
        if dt <= 0.0:
            return
        if dt > self.max_gap:
            self.gaps += 1
            return
        mid_yaw = self.yaw + wz * dt / 2.0
        self.x += vx * math.cos(mid_yaw) * dt
        self.y += vx * math.sin(mid_yaw) * dt
        self.yaw = normalize_angle(self.yaw + wz * dt)


class RateMeter:
    """Sliding-window event rate estimator in Hz."""

    def __init__(self, window: float = 2.0) -> None:
        self.window = window
        self._times: collections.deque[float] = collections.deque()

    def tick(self, t: float) -> None:
        """Record one sample at time t (s)."""
        self._times.append(t)
        self._trim(t)

    def rate(self, now: float) -> float:
        """Return average frequency (Hz) over the trailing window."""
        self._trim(now)
        return len(self._times) / self.window

    def _trim(self, now: float) -> None:
        cutoff = now - self.window
        while self._times and self._times[0] < cutoff:
            self._times.popleft()
