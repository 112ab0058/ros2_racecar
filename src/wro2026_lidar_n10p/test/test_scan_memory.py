"""ScanMemory: fill the near blind beams (black walls, 2026-11-11) from earlier returns."""
import math

import numpy as np
import pytest
from wro2026_lidar_n10p.scan_memory import (CAMERA, LIDAR, PoseHistory, ScanMemory,
                                            SIDE_CAMERA)

N = 480
INC = 2 * math.pi / N
LASER_X = 0.13


def corridor_scan(x, half_width=0.2, blind=0.4, length=3.0):
    """Scan of a straight corridor along +x, lidar at base_link x; returns < blind are lost."""
    lx = x + LASER_X
    r = np.full(N, np.inf)
    for k in range(N):
        a = k * INC
        s = math.sin(a)
        if abs(s) > 1e-6:
            d = half_width / abs(s)
            if (lx + d * math.cos(a)) < length:
                r[k] = d
        if math.cos(a) > 1e-6:      # end wall at x = length
            d_end = (length - lx) / math.cos(a)
            r[k] = min(r[k], d_end)
    r[r < blind] = np.inf            # black wall: nothing comes back up close
    return r


def beam(deg):
    return int(round(math.radians(deg % 360) / INC)) % N


def drive(mem, xs, t0=0.0, dt=0.1):
    out = mask = None
    for i, x in enumerate(xs):
        mem.on_odom(x, 0.0, 0.0)
        out, mask = mem.on_scan(t0 + i * dt, corridor_scan(x), 0.0, INC)
    return out, mask


def test_side_walls_come_back_after_driving():
    mem = ScanMemory(laser_x=LASER_X)
    raw = corridor_scan(0.6)
    assert np.isinf(raw[beam(90)]) and np.isinf(raw[beam(-90)])     # blind beside the car
    out, mask = drive(mem, np.arange(0.0, 0.61, 0.01))
    for deg in (90, -90, 70, -110):
        assert mask[beam(deg)]
        expected = 0.2 / abs(math.sin(math.radians(deg)))
        assert out[beam(deg)] == pytest.approx(expected, abs=0.02)


def test_measured_beams_are_never_changed():
    mem = ScanMemory(laser_x=LASER_X)
    out, mask = drive(mem, np.arange(0.0, 0.61, 0.01))
    raw = corridor_scan(0.6)
    seen = np.isfinite(raw)
    assert np.array_equal(out[seen], raw[seen]) and not mask[seen].any()


def test_no_odometry_passes_the_scan_through():
    mem = ScanMemory()
    raw = corridor_scan(0.0)
    out, mask = mem.on_scan(0.0, raw, 0.0, INC)
    assert np.array_equal(out, raw) and not mask.any()


def test_points_are_forgotten_after_driving_or_time():
    mem = ScanMemory(laser_x=LASER_X, keep_dist=0.3)
    drive(mem, np.arange(0.0, 0.61, 0.01))
    assert len(mem.pts) and (mem.odo - mem.born_odo).max() <= 0.3 + 1e-9
    mem = ScanMemory(laser_x=LASER_X, keep_time=1.0)
    drive(mem, np.arange(0.0, 0.61, 0.01))           # 6 s of scans
    mem.on_odom(0.6, 0.0, 0.0)
    out, mask = mem.on_scan(100.0, np.full(N, np.inf), 0.0, INC)
    assert not mask.any() and len(mem.pts) == 0


def test_a_return_behind_a_remembered_point_clears_it():
    mem = ScanMemory(laser_x=0.0)
    mem.on_odom(0.0, 0.0, 0.0)
    r = np.full(N, np.inf)
    r[beam(0)] = 0.5                                  # an obstacle 0.5 m ahead
    mem.on_scan(0.0, r, 0.0, INC)
    assert len(mem.pts) == 1
    r[beam(0)] = 1.0                                  # it moved away: wall at 1.0 m now
    out, mask = mem.on_scan(0.1, r, 0.0, INC)
    assert out[beam(0)] == 1.0 and not mask.any()
    assert np.allclose(mem.pts, [[1.0, 0.0]])        # only the new return is remembered


def test_turning_keeps_the_wall_in_the_right_place():
    """Points stored, then the car turns 90 deg left on the spot: the wall moves to the right."""
    mem = ScanMemory(laser_x=0.0)
    mem.on_odom(0.0, 0.0, 0.0)
    r = np.full(N, np.inf)
    r[beam(0)] = 0.3                                  # wall point 0.3 m ahead
    mem.on_scan(0.0, r, 0.0, INC)
    mem.on_odom(0.0, 0.0, math.pi / 2)
    out, mask = mem.on_scan(0.1, np.full(N, np.inf), 0.0, INC)
    assert mask[beam(-90)] and out[beam(-90)] == pytest.approx(0.3, abs=1e-6)


def test_bad_parameters():
    with pytest.raises(ValueError):
        ScanMemory(fill_range=2.0, remember_range=1.0)


def test_beam_zero_wraps_around():
    """A point just right of straight ahead (angle near 360 deg) fills beam 0's neighbours."""
    mem = ScanMemory(laser_x=0.0)
    mem.on_odom(0.0, 0.0, 0.0)
    r = np.full(N, np.inf)
    r[N - 1] = 0.3                                    # last beam, 0.75 deg right of ahead
    mem.on_scan(0.0, r, 0.0, INC)
    out, mask = mem.on_scan(0.1, np.full(N, np.inf), 0.0, INC)
    assert mask[N - 1] and out[N - 1] == pytest.approx(0.3, abs=1e-6)
    assert mask[0] and out[0] == pytest.approx(0.3, abs=1e-6)   # within point_radius


def test_fill_is_not_pulled_closer_by_neighbours():
    """Wall seen at a slant: each beam keeps the distance in its own direction."""
    mem = ScanMemory(laser_x=0.0)
    mem.on_odom(0.0, 0.0, 0.0)
    r = np.full(N, np.inf)
    ks = np.arange(beam(20), beam(60))
    r[ks] = 0.2 / np.sin(ks * INC)                    # wall y = 0.2, beams 20-60 deg
    mem.on_scan(0.0, r, 0.0, INC)
    out, mask = mem.on_scan(0.1, np.full(N, np.inf), 0.0, INC)
    inner = ks[5:-5]
    assert mask[inner].all()
    assert np.allclose(out[inner], r[inner], atol=0.012)      # points are kept 1 cm apart


def test_camera_points_fill_blind_beams_and_are_marked():
    """The camera saw the wall 0.3 m away 20 deg to the left from where the car was 0.1 m ago."""
    mem = ScanMemory(laser_x=0.0)
    mem.on_odom(0.1, 0.0, 0.0)
    cam = np.full(N, np.inf)
    cam[beam(20)] = 0.3
    assert mem.add_camera(0.0, cam, 0.0, INC, pose=(0.0, 0.0, 0.0)) == 1
    a = beam(20) * INC
    assert np.allclose(mem.pts, [[0.3 * math.cos(a), 0.3 * math.sin(a)]])   # the given pose
    out, mask = mem.on_scan(0.1, np.full(N, np.inf), 0.0, INC)
    k = int(np.argmin(out))
    assert mask[k] and mem.filled_by_camera[k]
    assert out[k] == pytest.approx(math.hypot(0.3 * math.cos(a) - 0.1, 0.3 * math.sin(a)),
                                   abs=0.005)
    lidar = np.full(N, np.inf)
    lidar[beam(-90)] = 0.3                                     # a lidar point on the right
    mem.on_scan(0.2, lidar, 0.0, INC)
    out, mask = mem.on_scan(0.3, np.full(N, np.inf), 0.0, INC)
    assert mask[beam(-90)] and not mem.filled_by_camera[beam(-90)]


def test_camera_points_without_odometry_are_not_stored():
    mem = ScanMemory()
    cam = np.full(N, np.inf)
    cam[0] = 0.5
    assert mem.add_camera(0.0, cam, 0.0, INC) == 0 and len(mem.pts) == 0


def test_a_lidar_return_behind_a_camera_point_clears_it():
    """E.g. a dark mark on the floor: the lidar sees over it to the wall behind."""
    mem = ScanMemory(laser_x=0.0)
    mem.on_odom(0.0, 0.0, 0.0)
    cam = np.full(N, np.inf)
    cam[beam(0)] = 0.4
    mem.add_camera(0.0, cam, 0.0, INC)
    r = np.full(N, np.inf)
    r[beam(0)] = 0.9
    mem.on_scan(0.1, r, 0.0, INC)
    assert np.allclose(mem.pts, [[0.9, 0.0]])


def test_the_camera_clears_a_point_it_sees_the_floor_beyond():
    """
    A remembered point more than 1 cm in front of the camera's wall bottom is gone.

    The lidar cannot clear it there (no returns from the black walls up close); 11-28 /
    12-02 field replays: 137 -> 108 stops with this, 97 with the camera's middle only.
    """
    for wall, kept in ((0.33, False), (0.305, True)):
        mem = ScanMemory(laser_x=0.0)
        mem.on_odom(0.0, 0.0, 0.0)
        r = np.full(N, np.inf)
        r[beam(10)] = 0.3                                        # a lidar point 0.3 m ahead
        mem.on_scan(0.0, r, 0.0, INC)
        cam = np.full(N, np.inf)
        cam[beam(10)] = wall
        mem.add_camera(0.1, cam, 0.0, INC)
        d = np.hypot(mem.pts[:, 0], mem.pts[:, 1])
        assert bool(np.any(np.abs(d - 0.3) < 1e-6)) == kept      # the old point
        assert np.any(np.abs(d - wall) < 1e-6)                   # the camera's own point
        assert mem.camera_cleared == (0 if kept else 1)


def test_a_wall_seen_at_a_grazing_angle_is_not_cleared():
    """
    The neighbour beams count too: a grazing wall's range changes 1-4 cm across one beam.

    The point's own beam alone cleared correct wall points there (code review 2026-12-04).
    """
    mem = ScanMemory(laser_x=0.0)
    mem.on_odom(0.0, 0.0, 0.0)
    r = np.full(N, np.inf)
    r[beam(10)] = 0.3
    mem.on_scan(0.0, r, 0.0, INC)
    cam = np.full(N, np.inf)
    cam[beam(9)], cam[beam(10)], cam[beam(11)] = 0.295, 0.32, 0.345     # the same wall
    mem.add_camera(0.1, cam, 0.0, INC)
    assert mem.camera_cleared == 0


@pytest.mark.parametrize('deg, kw, cleared', [
    (10, {}, 1), (35, {}, 0), (10, {'camera_clear': None}, 0)])
def test_the_camera_clears_only_with_its_middle_and_when_set(deg, kw, cleared):
    """Beyond camera_bearing_deg (25) the camera does not clear; camera_clear None: never."""
    mem = ScanMemory(laser_x=0.0, **kw)
    mem.on_odom(0.0, 0.0, 0.0)
    r = np.full(N, np.inf)
    r[beam(deg)] = 0.3
    mem.on_scan(0.0, r, 0.0, INC)
    cam = np.full(N, np.inf)
    cam[beam(deg)] = 0.36
    mem.add_camera(0.1, cam, 0.0, INC)
    assert mem.camera_cleared == cleared


def test_the_camera_clears_from_where_the_frame_was_taken():
    """
    add_camera(pose=...): the frame's own pose (PoseHistory), not the newest one.

    The frame was taken at the start and sees the wall 0.5 cm behind the point there
    (kept); placed at the newest pose, 10 cm on, it would see 10 cm of floor beyond it.
    """
    for pose, cleared in (((0.0, 0.0, 0.0), 0), (None, 1)):
        mem = ScanMemory(laser_x=0.0)
        mem.on_odom(0.0, 0.0, 0.0)
        r = np.full(N, np.inf)
        r[beam(10)] = 0.3
        mem.on_scan(0.0, r, 0.0, INC)
        mem.on_odom(0.1, 0.0, 0.0)                               # driven on since
        mem.add_camera(0.1, np.full(N, 0.305), 0.0, INC, pose=pose)
        assert mem.camera_cleared == cleared


def test_the_side_of_the_camera_image_is_kept_apart():
    """
    At 25-40 deg the camera reads the wall 4.2-4.4 cm short (11-28 / 12-02 field).

    Those points are stored as SIDE_CAMERA (12-04 to 12-05 they were dropped, and with
    40 cm corridors the camera then saw no side wall at all: LOGBOOK 12-05 field).
    """
    cam = np.full(N, np.inf)
    cam[beam(20)] = cam[beam(-20)] = 0.3
    cam[beam(30)] = cam[beam(-35)] = 0.3
    mem = ScanMemory(laser_x=0.0)
    mem.on_odom(0.0, 0.0, 0.0)
    assert mem.add_camera(0.0, cam, 0.0, INC) == 4
    assert sorted(mem.src.tolist()) == [CAMERA, CAMERA, SIDE_CAMERA, SIDE_CAMERA]
    every = ScanMemory(laser_x=0.0, camera_bearing_deg=None, camera_clear=None)
    every.on_odom(0.0, 0.0, 0.0)
    assert every.add_camera(0.0, cam, 0.0, INC) == 4             # before 2026-12-04
    assert set(every.src.tolist()) == {CAMERA}


def test_side_points_only_fill_what_nothing_else_fills():
    """A side point never replaces a stored point, and a beam takes it only as the last."""
    mem = ScanMemory(laser_x=0.0)
    mem.on_odom(0.0, 0.0, 0.0)
    r = np.full(N, np.inf)
    r[beam(30)] = 0.40                                       # a lidar point at 30 deg
    mem.on_scan(0.0, r, 0.0, INC)
    cam = np.full(N, np.inf)
    cam[beam(30)] = 0.40                                     # the same cell: not stored
    cam[beam(35)] = 0.40                                     # an empty cell: stored
    mem.add_camera(0.1, cam, 0.0, INC)
    assert sorted(mem.src.tolist()) == [LIDAR, SIDE_CAMERA]
    out, mask = mem.on_scan(0.2, np.full(N, np.inf), 0.0, INC)
    assert mask[beam(30)] and not mem.filled_by_side_camera[beam(30)]
    assert mask[beam(35)] and mem.filled_by_side_camera[beam(35)]
    assert not mem.filled_by_camera[beam(35)]


def test_pose_history_interpolates_and_refuses_gaps():
    h = PoseHistory(keep=2.0)
    assert h.at(0.0) is None
    h.add(10.0, 0.0, 0.0, math.radians(170))
    h.add(10.1, 0.01, 0.0, math.radians(-170))               # heading crossed +-180 deg
    x, y, yaw = h.at(10.05)
    assert x == pytest.approx(0.005) and abs(abs(yaw) - math.pi) < 1e-9
    assert h.at(10.0) == pytest.approx((0.0, 0.0, math.radians(170)))
    assert h.at(10.25) == pytest.approx((0.01, 0.0, math.radians(-170)))   # newest, 0.15 s
    assert h.at(10.35) is None and h.at(9.7) is None
    h.add(10.6, 0.02, 0.0, 0.0)                               # 0.5 s without odometry
    assert h.at(10.35) is None                                # inside the gap: no guess
    assert h.at(10.6) == pytest.approx((0.02, 0.0, 0.0))
    h.add(10.05, 9.0, 9.0, 0.0)                               # out of order: ignored
    h.add(13.0, 1.0, 0.0, 0.0)
    assert len(h.poses) == 1                                  # older than 2 s dropped


def test_odometry_turning_on_the_spot_drops_the_memory():
    """
    An Ackermann car cannot turn standing: such odometry has a heading not to be trusted.

    12-05 field: a wrong gyro zero turned the standing car's heading 5 deg/s and the
    memory smeared one wall into arcs round the lidar (LOGBOOK 12-06).
    """
    mem = ScanMemory()
    mem.on_odom(0.0, 0.0, 0.0, 0.0, 0.0, 10.0)
    drive(mem, [0.0])
    assert len(mem.pts) > 0 and not mem.spinning
    mem.on_odom(0.0, 0.0, 0.01, 0.0, -0.086, 10.1)          # standing, the heading turns
    assert not mem.spinning and len(mem.pts) > 0            # not yet SPIN_TIME
    mem.on_odom(0.0, 0.0, 0.05, 0.0, -0.086, 10.6)
    assert mem.spinning and len(mem.pts) == 0 and mem.spin_cleared > 0
    mem.on_scan(0.2, corridor_scan(0.0), 0.0, INC)
    assert len(mem.pts) == 0                                # nothing stored meanwhile
    cam = np.full(N, np.inf)
    cam[beam(10)] = 0.3
    assert mem.add_camera(0.3, cam, 0.0, INC) == 0
    mem.on_odom(0.0, 0.0, 0.05, 0.0, 0.0, 10.7)             # the heading holds again
    mem.on_scan(0.4, corridor_scan(0.0), 0.0, INC)
    assert len(mem.pts) > 0 and not mem.spinning


def test_a_tight_turn_slowing_down_keeps_the_memory():
    """
    Full lock right (0.29 m) turns 3.4 x vx; slowing down, wheels and gyro differ a moment.

    11-28 / 12-02 runs: single samples with vx < 0.01 m/s and wz > 0.02 rad/s while
    driving; dropping the memory there changed the replayed stops (LOGBOOK 12-06).
    """
    mem = ScanMemory()
    mem.on_odom(0.0, 0.0, 0.0, 0.0, 0.0, 10.0)
    drive(mem, [0.0])
    n = len(mem.pts)
    for i, (vx, wz) in enumerate([(0.1, 0.34), (0.03, 0.10), (0.008, 0.06), (0.0, 0.03),
                                  (0.0, 0.0)]):
        mem.on_odom(0.0, 0.0, 0.0, vx, wz, 10.05 + 0.05 * i)
        assert not mem.spinning
    assert len(mem.pts) == n and mem.spin_cleared == 0
    mem.on_odom(0.0, 0.0, 0.0, 0.1, 0.9, 11.0)              # turns 9 x vx ...
    mem.on_odom(0.0, 0.0, 0.0, 0.1, 0.9, 11.6)              # ... for 0.6 s: by hand
    assert mem.spinning and len(mem.pts) == 0
