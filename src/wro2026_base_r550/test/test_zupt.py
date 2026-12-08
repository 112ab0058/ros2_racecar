"""Gyro bias by zero-velocity update (zupt.py), with a fake clock."""
import math

import numpy as np
import pytest

from wro2026_base_r550.zupt import GyroBias, ScanStill

DT = 0.05   # 20 Hz feedback


def run(z, seconds, vx=0.0, wz=0.0, gz=0.0, t0=0.0, still=False):
    out = None
    n = int(round(seconds / DT))
    for i in range(n):
        g = gz(t0 + i * DT) if callable(gz) else gz
        out = z.update(t0 + i * DT, vx, wz, 0.0, 0.0, g, scene_still=still)
    return out, t0 + n * DT


def test_learns_bias_when_still_and_removes_it():
    z = GyroBias(still_time=1.0, time_constant=5.0)
    out, _ = run(z, 30.0, gz=0.0002)              # 30 s still, bias 0.0002 rad/s
    assert z.bias[2] == pytest.approx(0.0002, rel=0.01)
    assert abs(out[2]) < 2e-6


def test_waits_still_time_before_learning():
    z = GyroBias(still_time=1.0)
    run(z, 0.9, gz=0.001)
    assert z.bias[2] == 0.0 and not z.learning


def test_no_learning_while_wheels_turn():
    z = GyroBias()
    out, _ = run(z, 10.0, vx=0.1, gz=0.3)         # driving in a curve
    assert z.bias == [0.0, 0.0, 0.0] and out[2] == pytest.approx(0.3)


def test_rotation_while_wheels_still_is_rejected():
    """Car carried by hand: wheels still but the body turns."""
    z = GyroBias(max_rate=0.01)
    run(z, 10.0, gz=0.5)
    assert z.bias[2] == 0.0 and z.rejected > 0


def test_bias_is_clamped():
    z = GyroBias(max_rate=1.0, max_bias=0.02)
    run(z, 60.0, gz=0.009)
    run(z, 60.0, gz=0.018, t0=60.0)
    run(z, 60.0, gz=0.027, t0=120.0)
    assert z.bias[2] == pytest.approx(0.02)


def test_disabled_passes_through():
    z = GyroBias(enabled=False)
    out, _ = run(z, 10.0, gz=0.001)
    assert out[2] == 0.001 and z.bias[2] == 0.0


def test_motion_resets_the_still_timer():
    z = GyroBias(still_time=1.0)
    _, t = run(z, 0.8, gz=0.001)
    _, t = run(z, 0.2, vx=0.1, gz=0.001, t0=t)
    run(z, 0.8, gz=0.001, t0=t)
    assert z.bias[2] == 0.0


def test_a_wrong_zero_is_re_zeroed_when_the_lidar_sees_no_turn():
    """
    12-05 field: the gyro read -0.086 rad/s standing (a wrong zero at power-on).

    The old rule never learnt it (further than max_rate): the EKF turned 5 deg/s with
    the car standing. With the lidar saying the scene does not turn it is re-zeroed
    within still_time + rezero_time.
    """
    z = GyroBias()
    out, t = run(z, 1.6, gz=-0.0861, still=True)
    assert z.bias[2] == pytest.approx(-0.0861) and z.rezeros == 1
    assert abs(out[2]) < 1e-9
    out, t = run(z, 30.0, gz=-0.0861, t0=t)          # the lidar check may lapse: it stays
    assert z.bias[2] == pytest.approx(-0.0861) and abs(out[2]) < 1e-6


def test_a_turn_the_lidar_sees_is_not_learnt():
    """Carried round by hand: the gyro reads a turn, the lidar scene turns too."""
    z = GyroBias()
    run(z, 10.0, gz=0.5, still=False)
    assert z.bias[2] == 0.0 and z.rezeros == 0 and z.rejected > 0


def test_an_unsteady_reading_is_not_re_zeroed():
    """Even with a still scene, only a steady reading is a zero (not a car being handled)."""
    z = GyroBias()
    run(z, 5.0, gz=lambda t: 0.08 * math.sin(7.0 * t), still=True)
    assert z.rezeros == 0
    assert abs(z.bias[2]) < 0.005        # only the near-zero passes go into the low-pass


def scan(t, rate):
    """Return the room a car turning rate rad/s sees at t: 480 beams, walls 0.5-2 m."""
    shift = int(round(rate * t / (2 * math.pi / 480)))
    a = np.radians((np.arange(480) + shift) * 0.75)
    return 1.0 + 0.5 * np.sin(3 * a) + 0.3 * np.cos(7 * a)


@pytest.mark.parametrize('rate, still',
                         [(0.0, True), (0.05, False), (0.086, False), (-0.3, False)])
def test_the_lidar_tells_a_standing_car_from_a_turning_one(rate, still):
    """Scan 1 s ago against now: shift 0 = no turn (0.05 rad/s = 3.8 beams in 1 s)."""
    s = ScanStill()
    got = None
    for i in range(20):
        got = s.add(i * 0.1, scan(i * 0.1, rate))
    assert got is still and s.still(1.9) is still
    assert not s.still(3.0)                            # an old answer counts for nothing
