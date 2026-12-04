#!/usr/bin/env python3
"""
Orin: replay the wall heading (wro2026_lidar_n10p wall_heading.py) on recorded runs and
show what it does to the EKF's error (E1). READ ONLY (bags in, text out).

    python3 ~/racecar_ws/tools/wall_heading_replay.py RUN_DIR ...

For bags recorded without wall_heading_node (before 2026-11-30): the bag's EKF heading is
the gyro integrated (it fuses no other heading), so WallHeading gets its yaw rate; from
the moment WallHeading knows the scale error k, the heading is the one it gives the EKF
(the EKF follows it: an absolute heading, the only one), the positions are integrated
again with it from the EKF's own steps. Then the start passes of field_report's scan
truth (scan_align: the car's real pose each time it passes its start) for the bag's EKF
and for the corrected one.

Prints per run: the scale error found, the scans used, and per pass the EKF's position
and heading error, raw and corrected.

2026-11-30 / 12-01, six runs (11-26 21:43 / 22:02 / 22:48, 11-28 18:30 / 18:49 / 19:14),
all 16 passes: heading 1.52 -> 0.76 deg on average, position 2.19 -> 1.38 cm with the
scale fitted per straight (each straight its own reference); the first version (one
reference mod 90 for all straights) 0.49 deg, 1.83 cm, but wrong on fields whose walls
are not square (wall_heading.py). Pulling the EKF to each second's wall heading instead
(last passes): 1.01 deg, 3.8 cm; 20 % of it: 0.75 deg, 2.4 cm.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from field_report import read_bag, scan_truth, wrap  # noqa: E402  (tools/real)
from wro2026_lidar_n10p.wall_heading import WallHeading  # noqa: E402


def corrected(bag, **kw):
    """Return (EKF track with the wall-scaled heading, [(t, k)] when k changed, WallHeading)."""
    e = np.asarray(bag['ekf'], dtype=float)
    uy = np.unwrap(e[:, 3])
    rate = np.gradient(uy, e[:, 0])
    wh = WallHeading(**kw)
    wh.start(uy[0])
    events = [(t, 0, i) for i, t in enumerate(e[:, 0])]
    events += [(s[0], 1, k) for k, s in enumerate(bag['scans'])]
    events.sort()
    yc = uy.copy()
    sent = []
    for t, kind, i in events:
        if kind == 0:
            wh.on_gyro(t, rate[i])
            if wh.k is not None:
                yc[i] = uy[i] - wh.k * (uy[i] - uy[0])
        else:
            _, r, amin, ainc = bag['scans'][i]
            k = wh.k
            wh.on_scan(t, r, amin, ainc)
            if wh.k is not None and wh.k != k and (not sent or t - sent[-1][0] > 5.0):
                sent.append((t, wh.k))
    d = np.diff(e[:, 1:3], axis=0)
    c, s = np.cos(uy[:-1]), np.sin(uy[:-1])
    fwd, left = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
    c2, s2 = np.cos(yc[:-1]), np.sin(yc[:-1])
    track = e[:, :4].copy()
    track[:, 1] = e[0, 1] + np.concatenate([[0.0], np.cumsum(c2 * fwd - s2 * left)])
    track[:, 2] = e[0, 2] + np.concatenate([[0.0], np.cumsum(s2 * fwd + c2 * left)])
    track[:, 3] = yc
    return track, sent, wh


def pass_errors(passes):
    """[(driven m, position error m, heading error deg)] of the passes with a truth."""
    out = []
    for dist, got, ekf in passes:
        if got is None:
            continue
        (tx, ty, th), *_ = got
        out.append((dist, math.hypot(ekf[0] - tx, ekf[1] - ty),
                    math.degrees(wrap(ekf[2] - th))))
    return out


def main(runs):
    """Entry point."""
    for run in runs:
        name = os.path.basename(run.rstrip('/'))
        bag = read_bag(os.path.join(run, 'bag'))
        if len(bag['ekf']) < 10 or len(bag['scans']) < 20:
            print('== %s: no data' % name)
            continue
        _, raw = scan_truth(bag)
        track, sent, wh = corrected(bag)
        fixed = dict(bag, ekf=[tuple(row) for row in track])
        _, cor = scan_truth(fixed)
        t0 = bag['t0'] or 0.0
        print('== %s: gyro scale error %s; scans used %d (turning %d, edge %d, gate %d, '
              'few points %d)' % (name, '%+.3f %%' % (100 * wh.k) if wh.k is not None else
                                  'not found', wh.counts['used'], wh.counts['turning'],
                                  wh.counts['edge'], wh.counts['gate'],
                                  wh.counts['few_points']))
        if sent:
            print('   k over the run (s: %%): ' + '  '.join(
                '%.0f: %+.3f' % (t - t0, 100 * k) for t, k in sent[::max(1, len(sent) // 8)]))
        print('   start passes: driven m | EKF error cm, deg | with wall heading cm, deg')
        for (d0, p0, h0), (_, p1, h1) in zip(pass_errors(raw), pass_errors(cor)):
            print('      %6.2f | %5.1f %+6.2f | %5.1f %+6.2f' % (d0, 100 * p0, h0, 100 * p1, h1))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
