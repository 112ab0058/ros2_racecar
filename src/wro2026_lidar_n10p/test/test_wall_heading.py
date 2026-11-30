"""The gyro's scale from the square walls (wall_heading.py), on a synthetic room."""
import math

import numpy as np
import pytest
from wro2026_lidar_n10p.wall_heading import wall_angle, WallHeading, wrap, wrap45

N = 480
INC = 2.0 * math.pi / N
ROOM = [(-0.8, -0.8, 0.8, -0.8), (0.8, -0.8, 0.8, 0.8), (0.8, 0.8, -0.8, 0.8),
        (-0.8, 0.8, -0.8, -0.8)]                       # 1.6 m square, inner faces


def scan(x, y, yaw, walls=ROOM):
    """Ranges (480 beams, ROS order) from the lidar 0.13 m ahead of (x, y, yaw), no noise."""
    lx, ly = x + 0.13 * math.cos(yaw), y + 0.13 * math.sin(yaw)
    a = yaw + np.arange(N) * INC
    c, s = np.cos(a), np.sin(a)
    r = np.full(N, np.inf)
    for x0, y0, x1, y1 in walls:
        dx, dy = x1 - x0, y1 - y0
        den = c * dy - s * dx
        with np.errstate(divide='ignore', invalid='ignore'):
            t = ((x0 - lx) * dy - (y0 - ly) * dx) / den
            u = ((x0 - lx) * s - (y0 - ly) * c) / den
        hit = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
        r = np.where(hit, np.minimum(r, t), r)
    return r


@pytest.mark.parametrize('deg', [0.0, 12.3, -30.0, 44.0])
def test_wall_angle_finds_the_heading_mod_90(deg):
    wh = WallHeading()
    px, py = wh.points(scan(0.1, -0.2, math.radians(deg)), 0.0, INC)
    angle, edge = wall_angle(px, py)
    assert not edge
    # 1 cm histogram bins, 480 noise-free beams: within 0.22 deg (real scans scatter 0.6)
    assert math.degrees(wrap45(angle + math.radians(deg))) == pytest.approx(0.0, abs=0.3)


def drive(scale, turns=5, rate=0.5, quarter=math.pi / 2.0, walls=ROOM, **kw):
    """
    Turn 90 deg and stand 2 s (scans), `turns` times, in the room.

    The gyro reads rate x scale; kw: WallHeading's. Return it and the true heading.
    """
    wh = WallHeading(**dict({'min_scans': 20}, **kw))
    wh.start(0.0)
    yaw, t, dt = 0.0, 0.0, 0.05
    hold = 2.0
    for k in range(turns + 1):
        if k:
            for _ in range(int(round(quarter / rate / dt))):     # turning: no scans used
                t += dt
                yaw += rate * dt
                wh.on_gyro(t, rate * scale)
        for i in range(int(hold / dt)):                        # standing: scans at 10 Hz
            t += dt
            wh.on_gyro(t, 0.0)
            if i % 2:
                wh.on_scan(t, scan(0.1, -0.2, yaw, walls), 0.0, INC)
    return wh, yaw


def test_the_scale_error_of_a_gyro_that_reads_low():
    """A gyro 0.3 % short (11-26): k -0.003, the corrected heading right to 0.1 deg."""
    wh, yaw = drive(0.997)
    assert wh.k == pytest.approx(-0.003, abs=0.0003)
    assert math.degrees(wrap(wh.heading() - yaw)) == pytest.approx(0.0, abs=0.1)
    assert math.degrees(wh.yaw - yaw) == pytest.approx(-0.3 * 4.5, abs=0.05)   # raw: 1.35 off


def test_no_scale_before_straights_are_seen_again():
    """The scale comes from a straight's walls a lap later: not before (here 270 deg)."""
    wh, _ = drive(0.997, turns=3)
    assert wh.k is None and wh.heading() is None and len(wh.straights) == 4


def test_a_field_whose_walls_are_not_square():
    """
    One wall of the room 5 deg off: each straight is its own reference, k still right.

    The first version (one reference mod 90 for all straights) got k wrong by up to 2.3 %
    on such a field in the 2-D sim, the heading 25 deg off.
    """
    room = [(-0.8, -0.8, 0.8, -0.8), (0.8, -0.8, 0.8 - 1.6 * math.tan(math.radians(5)), 0.8),
            (0.8 - 1.6 * math.tan(math.radians(5)), 0.8, -0.8, 0.8), (-0.8, 0.8, -0.8, -0.8)]
    wh, yaw = drive(0.997, walls=room)
    assert wh.k == pytest.approx(-0.003, abs=0.0003)


def test_a_scale_above_max_k_is_not_used():
    """|k| above max_k: not a field this can read, no heading (the EKF keeps the gyro)."""
    wh, _ = drive(0.997, max_k=0.002)
    assert wh.k is None and wh.heading() is None and wh.counts['untrusted'] > 0
    assert wh.k_fit == pytest.approx(-0.003, abs=0.0005)     # searched without a k: +-0.05 %


def test_walls_out_of_the_search_give_no_heading():
    """A gyro 3 % short: a lap later the walls are 10.8 deg off, outside +-5: nothing sent."""
    wh, _ = drive(0.97)
    assert wh.k is None and wh.heading() is None and wh.counts['edge'] > 0


def test_scans_while_turning_are_not_used():
    wh = WallHeading()
    wh.start(0.0)
    wh.on_gyro(0.0, 0.5)
    wh.on_gyro(0.05, 0.5)
    assert wh.on_scan(0.05, scan(0.1, -0.2, 0.0), 0.0, INC) is None
    assert wh.counts['turning'] == 1


def test_the_heading_is_carried_to_the_time_asked():
    """The gyro comes at 20 Hz: 50 ms at 0.25 rad/s is 0.7 deg."""
    wh, _ = drive(1.0)
    wh.on_gyro(wh.gyro[-1][0] + 0.05, 0.25)
    t1, yaw1, _ = wh.gyro[-1]
    assert wh.heading(t1 + 0.05) - wh.heading(t1) == pytest.approx(
        0.25 * 0.05 * (1.0 - wh.k), abs=1e-6)
    assert wh.heading(t1 + 1.0) - wh.heading(t1) == pytest.approx(
        0.25 * 0.1 * (1.0 - wh.k), abs=1e-6)                 # at most 0.1 s ahead
