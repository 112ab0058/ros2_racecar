"""TDD tests for ZUPT + ScanStill dual gyro-bias estimator and OdomIntegrator."""

import math

import numpy as np
import pytest

from r550_base.odom import OdomIntegrator, normalize_angle, quaternion_from_yaw
from r550_base.zupt import GyroBias, ScanStill

DT = 0.05  # 20 Hz feedback


def _run_zupt(zupt, seconds, vx=0.0, wz=0.0, gz=0.0, t0=0.0, still=False):
    out = None
    steps = int(round(seconds / DT))
    for i in range(steps):
        t = t0 + i * DT
        g = gz(t) if callable(gz) else gz
        out = zupt.update(t, vx, wz, 0.0, 0.0, g, scene_still=still)
    return out, t0 + steps * DT


def _synthetic_scan(t, rate_rad_s):
    """Simulate a 480-beam scan in a structured room turning at rate_rad_s."""
    shift = int(round(rate_rad_s * t / (2.0 * math.pi / 480.0)))
    angles = np.radians((np.arange(480) + shift) * 0.75)
    return 1.2 + 0.5 * np.sin(3.0 * angles) + 0.3 * np.cos(7.0 * angles)


def test_learns_small_still_drift_and_subtracts_it():
    zupt = GyroBias(still_time=1.0, time_constant=5.0)
    out, _ = _run_zupt(zupt, 30.0, gz=0.0003)
    assert zupt.learning
    assert zupt.bias[2] == pytest.approx(0.0003, rel=0.01)
    assert abs(out[2]) < 3e-6


def test_waits_still_time_and_resets_on_motion():
    zupt = GyroBias(still_time=1.0)
    _, t = _run_zupt(zupt, 0.9, gz=0.001)
    assert zupt.bias[2] == 0.0
    assert not zupt.learning
    _, t = _run_zupt(zupt, 0.2, vx=0.1, gz=0.001, t0=t)
    _run_zupt(zupt, 0.9, gz=0.001, t0=t)
    assert zupt.bias[2] == 0.0


def test_no_learning_while_wheels_turning():
    zupt = GyroBias()
    out, _ = _run_zupt(zupt, 10.0, vx=0.15, gz=0.25)
    assert zupt.bias == [0.0, 0.0, 0.0]
    assert out[2] == pytest.approx(0.25)


def test_hand_carry_rotation_is_rejected():
    """Wheels still while carried/rotated by hand: gyro bias must NOT be corrupted."""
    zupt = GyroBias(max_rate=0.01)
    _run_zupt(zupt, 10.0, gz=0.45, still=False)
    assert zupt.bias[2] == 0.0
    assert zupt.rezeros == 0
    assert zupt.rejected > 0


def test_boot_wrong_zero_recovers_in_about_2s_when_scan_still_confirms():
    """2026-12-05 field failure (-0.086 rad/s wrong zero) recovers rapidly when ScanStill=True."""
    zupt = GyroBias()
    scan_still = ScanStill()
    out = None
    for i in range(40):  # 2.0 s at 20 Hz
        t = i * DT
        if i % 2 == 0:  # 10 Hz lidar scan
            scan_still.add(t, _synthetic_scan(t, 0.0))
        out = zupt.update(t, 0.0, 0.0, 0.0, 0.0, -0.0861, scene_still=scan_still.still(t))
    assert zupt.rezeros == 1
    assert zupt.bias[2] == pytest.approx(-0.0861)
    assert abs(out[2]) < 1e-9

    # Bias stays latched even if lidar scene_still later lapses
    out2, _ = _run_zupt(zupt, 10.0, gz=-0.0861, t0=2.0, still=False)
    assert zupt.bias[2] == pytest.approx(-0.0861)
    assert abs(out2[2]) < 1e-6


def test_unsteady_handling_not_rezeroed_even_if_scene_still():
    zupt = GyroBias()
    _run_zupt(zupt, 5.0, gz=lambda t: 0.08 * math.sin(7.0 * t), still=True)
    assert zupt.rezeros == 0
    assert abs(zupt.bias[2]) < 0.005


def test_bias_clamp_and_disabled_passthrough():
    zupt = GyroBias(max_rate=1.0, max_bias=0.02)
    _run_zupt(zupt, 60.0, gz=0.015)
    _run_zupt(zupt, 60.0, gz=0.030, t0=60.0)
    assert zupt.bias[2] == pytest.approx(0.02)

    off = GyroBias(enabled=False)
    out, _ = _run_zupt(off, 5.0, gz=0.005)
    assert out[2] == pytest.approx(0.005)
    assert off.bias == [0.0, 0.0, 0.0]


@pytest.mark.parametrize('rate, expected_still', [
    (0.0, True),
    (0.05, False),
    (0.086, False),
    (-0.3, False),
])
def test_scan_still_distinguishes_standing_from_rotating(rate, expected_still):
    scan_still = ScanStill()
    latest = None
    for i in range(20):
        t = i * 0.1
        latest = scan_still.add(t, _synthetic_scan(t, rate))
    assert latest is expected_still
    assert scan_still.still(1.9) is expected_still
    assert not scan_still.still(2.6)  # stale past fresh=0.5s


def test_scan_still_rejects_sparse_or_large_diff_scans():
    scan_still = ScanStill(min_beams=40, tol=0.01)
    sparse = np.full(480, float('inf'))
    sparse[:20] = 1.0
    for i in range(15):
        got = scan_still.add(i * 0.1, sparse)
    assert got is False

    # Same 0 shift, but median range diff >= 1 cm -> not still
    s2 = ScanStill(tol=0.01)
    base = np.full(480, 1.5)
    for i in range(12):
        s2.add(i * 0.1, base if i < 6 else base + 0.02)
    assert s2.still(1.1) is False


def test_odom_integrator_midpoint_and_gap_protection():
    odom = OdomIntegrator(max_gap=0.5)
    odom.update(0.0, 0.2, 0.0)
    odom.update(0.5, 0.2, 0.0)
    assert odom.x == pytest.approx(0.1)
    assert odom.y == pytest.approx(0.0)
    assert odom.yaw == pytest.approx(0.0)

    # Gap > 0.5 s does not integrate pose across the gap
    odom.update(1.5, 0.2, 0.5)
    assert odom.gaps == 1
    assert odom.x == pytest.approx(0.1)

    # Turn 90 deg midpoint check
    odom.update(2.0, 0.0, math.pi)
    assert odom.yaw == pytest.approx(math.pi / 2.0)
    assert normalize_angle(3.0 * math.pi) == pytest.approx(-math.pi)
    qx, qy, qz, qw = quaternion_from_yaw(math.pi / 2.0)
    assert (qx, qy) == (0.0, 0.0)
    assert qz == pytest.approx(math.sqrt(0.5))
    assert qw == pytest.approx(math.sqrt(0.5))
