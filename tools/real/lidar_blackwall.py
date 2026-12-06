#!/usr/bin/env python3
"""
Windows / Orin: how far off the lidar and the camera read a black wall seen at an angle.

READ ONLY, files only; nothing touches the lidar, the camera or the motors.

    python tools/real/lidar_blackwall.py DIR TAPE.csv [--out OUT_DIR] [--no-camera]
    python3 ~/racecar_ws/tools/lidar_blackwall.py ~ TAPE.csv --out ~/r550_blackwall   # Orin
    python tools/real/lidar_blackwall.py --selftest [--out DIR]

On the Orin it reads ~/r550_lidartest and ~/r550_camfield where lidar_snap.py / cam_snap.py
put them, so only the report and the pictures have to come back (the field's network was
~1 KB/s on 12-06).

Why (LOGBOOK 12-05 evening): in a 0.40 m corridor the lidar sees the black side walls
only at an angle (incidence >= 48 deg) and the scan memory keeps those points; head-on
the lidar reads the black wall right (0.29-0.44 m within 0.6 cm of the tape), at an
angle it was never measured. The turns have 1-3 cm of room: an angle error of that size
is the wrong points that latch too_close.

DIR/r550_lidartest/LABEL.npy: lidar_snap.py (raw points: ROS deg, mm, intensity; the
driver's range_offset_m is taken off here as in scan_node). DIR/r550_camfield/LABEL_*.jpg:
cam_snap.py, the camera wall bottoms found by the node's own code (wro2026_camera_c70
wall.py, needs opencv-python, pyyaml, pillow; --no-camera skips them).

TAPE.csv, one row per LABEL (what the tape said at the field):
    label,wall,center_cm,near_cm,far_cm,front_cm,rear_cm
  wall       left / right / front: where the wall is, seen from the car
  center_cm  wall -> lidar centre; or near_cm and far_cm: wall -> the lidar drum's near and
             far edge (centre = their mean)
  front_cm, rear_cm  (left / right walls) wall -> front / rear wheel outside: the car's yaw
             to the wall (asin((rear - front) / wheelbase), + = nose towards the wall);
             blank = parallel
  ahead_cm, behind_cm  (optional) along the wall from the lidar to where the straight wall
             ends (corner, seam) ahead / behind (a wall in front: to the left / right).
             Without them the end is where another surface (the next wall at a corner)
             comes between; EXTENT_MARGIN (10 cm) is kept off either end

Two wall lines per label:
  tape  the centre distance and the yaw from the wheels;
  scan  a line fitted to the lidar's own head-on points (incidence <= 15 deg, where it is
        right; needs >= 20 points over >= 8 deg, else none: black walls closer than ~0.3 m
        give no head-on return). Its distance minus the tape's checks the tape and the
        0.036 m offset; the errors below are measured from it when there is one.
  symmetric  without head-on returns: the tape's distance, turned until the returns at
        30-60 deg ahead of and behind the normal read alike (fit_symmetric: the wheels give
        the yaw only to ~2 deg, and 2 deg moves a 60 deg point by centimetres).
Every lidar beam (also those without a return) and camera beam that crosses the wall within
75 deg of incidence and 1.2 m: error = measured range - the line's range along that beam
(cm; - = reads short = a point on the car's side of the wall, the kind that latches).
Points further than 10 cm from the line are counted as off the wall (another wall, a
person), not as errors.

Writes OUT_DIR/report.txt (also printed), points.csv, LABEL.png (top view: wall lines,
points coloured by error). The report: per label the line check; per incidence x range
cell the median error, the middle half, the return share; per incidence the median of
each label (the same error in every placement can be corrected in scan_node; one that
changes from placement to placement cannot).
"""
import argparse
import csv
import math
import os
import re
import sys

import numpy as np


def _root():
    """Return the folder with src/: the repo (tools/real/..), the Orin's ~/racecar_ws."""
    here = os.path.dirname(os.path.abspath(__file__))
    for root in (os.path.dirname(os.path.dirname(here)), os.path.dirname(here),
                 os.path.expanduser('~/racecar_ws')):
        if os.path.isdir(os.path.join(root, 'src', 'wro2026_lidar_n10p')):
            return root
    return os.path.dirname(os.path.dirname(here))


ROOT = _root()
LASER_X = 0.13             # m, lidar ahead of base_link (urdf)
WHEELBASE = 0.144          # m, front to rear axle (firmware)
RANGE_OFFSET = 0.036       # m, n10p.yaml range_offset_m (scan_node subtracts it)
NORMAL_DEG = 15.0          # head-on points for the scan line
MAX_INC_DEG = 75.0
MAX_RANGE = 1.2            # m: the scan memory keeps returns closer than this
WINDOW = 0.10              # m: further from the line = not this wall
INC_BINS = (0.0, 15.0, 30.0, 45.0, 60.0, 75.0)
RANGE_BINS = (0.15, 0.30, 0.45, 0.60, 0.80, 1.20)
EXTENT_MARGIN = 0.10       # m kept off a wall's end (a corner's mixed returns)
# car outline in the lidar frame (m): front 0.11 ahead, rear 0.161 behind, half width 0.09
BODY = (-0.17, 0.12, 0.10)


def mask_sectors():
    """Return the lidar's self-mask (n10p.yaml mask_sectors_deg): [(lo, hi)] ROS deg."""
    path = os.path.join(ROOT, 'src', 'wro2026_lidar_n10p', 'config', 'n10p.yaml')
    try:
        text = open(path, encoding='utf-8').read()
        spec = re.search(r"mask_sectors_deg:\s*'([^']*)'", text).group(1)
    except (OSError, AttributeError):
        return []
    return [tuple(float(v) for v in part.split(':')) for part in spec.split(',') if part]


def masked(deg, sectors):
    """Return True per angle (ROS deg) inside the self-mask."""
    d = np.mod(deg, 360.0)
    out = np.zeros(len(d), dtype=bool)
    for lo, hi in sectors:
        out |= (d >= lo) & (d <= hi)
    return out


def load_tape(path):
    """Return {label: (wall, centre m, yaw rad or None, (behind, ahead) m or None)}."""
    rows = {}
    with open(path, encoding='utf-8-sig', newline='') as f:
        for row in csv.DictReader(f):
            row = {k.strip(): (v or '').strip() for k, v in row.items() if k}
            if not row.get('label'):
                continue

            def num(key):
                return float(row[key]) / 100.0 if row.get(key) else None
            wall = row.get('wall', '').lower()
            if wall not in ('left', 'right', 'front'):
                raise ValueError('%s: wall must be left, right or front' % row['label'])
            centre = num('center_cm')
            if centre is None:
                near, far = num('near_cm'), num('far_cm')
                if near is None or far is None:
                    raise ValueError('%s: give center_cm or near_cm and far_cm' % row['label'])
                centre = 0.5 * (near + far)
            front, rear = num('front_cm'), num('rear_cm')
            yaw = None
            if wall != 'front' and front is not None and rear is not None:
                yaw = math.asin(max(-1.0, min(1.0, (rear - front) / WHEELBASE)))
            ahead, behind = num('ahead_cm'), num('behind_cm')
            rows[row['label']] = (wall, centre, yaw,
                                  (-behind if behind is not None else None, ahead))
    return rows


def tape_line(wall, centre, yaw):
    """Return (normal angle rad in the lidar frame, distance m) of the tape's wall line."""
    psi = yaw or 0.0
    phi = {'left': math.pi / 2 - psi, 'right': -math.pi / 2 + psi, 'front': 0.0}[wall]
    return phi, centre


def lidar_points(path, offset=RANGE_OFFSET):
    """lidar_snap.py rows -> (angle rad, range m or nan, intensity) per point."""
    a = np.load(path)
    rng = np.where(a[:, 1] > 0, a[:, 1] / 1000.0 - offset, np.nan)
    return np.radians(a[:, 0]), rng, a[:, 2]


def geometry(theta, phi, d):
    """Return (incidence rad, expected range m) of beams theta on the line (phi, d)."""
    c = np.cos(theta - phi)
    with np.errstate(divide='ignore', invalid='ignore'):
        r_exp = np.where(c > 1e-6, d / c, np.inf)
    return np.arccos(np.clip(c, -1.0, 1.0)), r_exp


def tangent(phi):
    """Return the unit vector along the wall: + = ahead (side walls), left (a front wall)."""
    if math.sin(phi) > 0.5:
        return math.sin(phi), -math.cos(phi)
    return -math.sin(phi), math.cos(phi)


def along(theta, phi, d):
    """Where each beam meets the line, along the wall (m, + = ahead); inf if never."""
    _, r_exp = geometry(theta, phi, d)
    tx, ty = tangent(phi)
    with np.errstate(invalid='ignore'):
        return r_exp * (np.cos(theta) * tx + np.sin(theta) * ty)


def in_body(theta, rng):
    """Return True per return inside the car outline (+1 cm)."""
    x, y = rng * np.cos(theta), rng * np.sin(theta)
    return np.isfinite(rng) & (x > BODY[0]) & (x < BODY[1]) & (np.abs(y) < BODY[2])


def wall_extent(theta, rng, phi, d, given=None, sectors=()):
    """
    Return (behind, ahead): the straight wall's usable part along it (m, behind < 0 < ahead).

    A return off the line on the car's side of it, further along (the next wall at a
    corner, a person), ends the wall there; EXTENT_MARGIN is kept off that end (a corner's
    returns mix both walls). given: the tape's (behind, ahead) to the wall's ends, if
    measured (the margin is kept off them too). Returns in the self-mask (sectors: the
    car's own cables and parts) do not end it.
    """
    nx, ny = math.cos(phi), math.sin(phi)
    tx, ty = tangent(phi)
    x, y = rng * np.cos(theta), rng * np.sin(theta)
    q, s = x * nx + y * ny, x * tx + y * ty
    other = (np.isfinite(rng) & ~in_body(theta, rng) & (q < d - WINDOW) & (q > -0.05)
             & (np.abs(s) > 0.05) & ~masked(np.degrees(theta), sectors))
    ahead = s[other & (s > 0)].min() if (other & (s > 0)).any() else np.inf
    behind = s[other & (s < 0)].max() if (other & (s < 0)).any() else -np.inf
    if given is not None:
        if given[1] is not None:
            ahead = min(ahead, given[1])
        if given[0] is not None:
            behind = max(behind, given[0])
    return behind + EXTENT_MARGIN, ahead - EXTENT_MARGIN


def within(theta, phi, d, extent):
    """Return True per beam meeting the line inside extent (or everywhere if None)."""
    if extent is None:
        return np.ones(len(theta), dtype=bool)
    s = along(theta, phi, d)
    return (s >= extent[0]) & (s <= extent[1])


def fit_scan_line(theta, rng, phi, d, extent=None, rounds=4):
    """
    Fit the wall line to the head-on returns near (phi, d); return (phi, d, n) or None.

    Total least squares on the returns within NORMAL_DEG of the normal and 5 cm of the
    current line, a few rounds (the normal moves with the fit).
    """
    ok = np.isfinite(rng)
    x, y = rng * np.cos(theta), rng * np.sin(theta)
    for _ in range(rounds):
        inc, r_exp = geometry(theta, phi, d)
        sel = (ok & (inc <= math.radians(NORMAL_DEG)) & (np.abs(rng - r_exp) <= 0.05)
               & within(theta, phi, d, extent))
        if sel.sum() < 20:
            return None
        span = np.ptp(np.degrees(np.unwrap(theta[sel])))
        if span < 8.0:
            return None
        p = np.c_[x[sel], y[sel]]
        c = p.mean(axis=0)
        w, v = np.linalg.eigh(np.cov((p - c).T))
        n = v[:, 0]
        if n @ c < 0:
            n = -n
        phi, d = math.atan2(n[1], n[0]), float(n @ c)
    return phi, d, int(sel.sum())


def fit_symmetric(theta, rng, phi, d, extent=None, span_deg=6.0, step_deg=0.05):
    """
    Turn the line (distance kept) until both sides of its normal read alike; (phi, n) or None.

    For a label without head-on returns: the wheels' tape gives the yaw only to ~2 deg
    (0.3 cm over the 0.144 m wheelbase) and 2 deg moves a 60 deg point by centimetres. The
    black foam is the same seen from ahead or behind, so the yaw is where the returns at
    30-60 deg of incidence ahead and behind the normal have the same median error, compared
    at the same incidence (3 deg cells: the share of points per incidence differs per side).
    """
    ok = np.isfinite(rng)
    best = None
    for dphi in np.radians(np.arange(-span_deg, span_deg + 1e-9, step_deg)):
        p = phi + dphi
        inc, r_exp = geometry(theta, p, d)
        err = rng - r_exp
        sel = (ok & (inc >= math.radians(30.0)) & (inc <= math.radians(60.0))
               & (r_exp <= MAX_RANGE) & (np.abs(err) <= WINDOW) & within(theta, p, d, extent))
        ahead = along(theta, p, d) > 0
        deg = np.degrees(inc)
        diffs = []
        for lo in np.arange(30.0, 60.0, 3.0):
            cell = sel & (deg >= lo) & (deg < lo + 3.0)
            a, b = cell & ahead, cell & ~ahead
            if a.sum() >= 5 and b.sum() >= 5:
                diffs.append(np.median(err[a]) - np.median(err[b]))
        if len(diffs) < 3:
            continue
        gap = abs(np.mean(diffs))
        if best is None or gap < best[0]:
            best = (gap, p, int(sel.sum()))
    if best is None or abs(best[1] - phi) >= math.radians(span_deg) - 1e-6:
        return None                                   # no data, or at the edge: not found
    return best[1], best[2]


def camera_points(field, label):
    """Camera beams (angle rad, range m) from DIR/r550_camfield/LABEL_*.jpg, or None."""
    import glob
    photos = sorted(glob.glob(os.path.join(field, 'r550_camfield', label + '_*.jpg')))
    if not photos:
        return None
    try:
        import cv2
        pkg = os.path.join(ROOT, 'src', 'wro2026_camera_c70')
        if pkg not in sys.path:
            sys.path.insert(0, pkg)
        from wro2026_camera_c70.wall import FloorCamera, to_ranges, wall_bottom
    except ImportError as e:
        print('camera skipped (%s)' % e)
        return None
    cfg = os.path.join(ROOT, 'src', 'wro2026_camera_c70', 'config')
    cam = FloorCamera.from_files(os.path.join(cfg, 'c70_ost_1280x720.yaml'),
                                 os.path.join(cfg, 'c70_extrinsics.yaml'))
    th, rr = [], []
    for path in photos:
        ranges = to_ranges(cam.floor_points(wall_bottom(cv2.imread(path))), LASER_X, 480, 1.0)
        k = np.nonzero(np.isfinite(ranges))[0]
        th.append(k * 2.0 * math.pi / len(ranges))
        rr.append(ranges[k])
    return np.concatenate(th), np.concatenate(rr)


def errors(theta, rng, phi, d, inten=None, sectors=(), extent=None):
    """
    Per beam that crosses the wall: dict of arrays (deg, inc deg, r_exp, err m or nan, hit).

    hit: 1 = a return within WINDOW of the line, 0 = no return, -1 = a return off the wall
    (further than WINDOW, e.g. another wall; or the car itself). Beams in the self-mask
    are left out, and beams meeting the line outside extent (wall_extent).
    """
    deg = np.degrees(theta)
    inc, r_exp = geometry(theta, phi, d)
    use = ((inc <= math.radians(MAX_INC_DEG)) & (r_exp <= MAX_RANGE) & ~masked(deg, sectors)
           & within(theta, phi, d, extent) & ~in_body(theta, rng))
    err = rng - r_exp
    hit = np.where(~np.isfinite(rng), 0, np.where(np.abs(err) <= WINDOW, 1, -1))
    out = {'deg': deg[use], 'inc': np.degrees(inc[use]), 'r_exp': r_exp[use],
           'err': np.where(hit[use] == 1, err[use], np.nan), 'hit': hit[use]}
    out['inten'] = (inten[use] if inten is not None else np.full(use.sum(), np.nan))
    # which side of the wall's normal the beam lies: ahead of it (left / right walls), or
    # left of it (a wall in front). A car turned by a few degrees makes one side short and
    # the other long; an error of the angle itself is on both sides alike.
    out['ahead'] = along(theta[use], phi, d) > 0
    return out


def cells(e):
    """Per incidence x range cell: (n beams, return share, median err, q25, q75)."""
    table = {}
    for i in range(len(INC_BINS) - 1):
        for j in range(len(RANGE_BINS) - 1):
            sel = ((e['inc'] >= INC_BINS[i]) & (e['inc'] < INC_BINS[i + 1])
                   & (e['r_exp'] >= RANGE_BINS[j]) & (e['r_exp'] < RANGE_BINS[j + 1])
                   & (e['hit'] >= 0))
            n = int(sel.sum())
            if n == 0:
                continue
            good = sel & (e['hit'] == 1)
            v = e['err'][good]
            q = np.percentile(v, [50, 25, 75]) if len(v) else (np.nan,) * 3
            table[(i, j)] = (n, good.sum() / n, *q)
    return table


def cell_text(table, kind):
    """Lines of the incidence x range table: err cm (middle half) / return share."""
    head = '  入射角＼距離  ' + ''.join(
        '%-17s' % ('%.2f–%.2f m' % (RANGE_BINS[j], RANGE_BINS[j + 1]))
        for j in range(len(RANGE_BINS) - 1))
    lines = [head]
    for i in range(len(INC_BINS) - 1):
        row = '  %3.0f–%2.0f°     ' % (INC_BINS[i], INC_BINS[i + 1])
        for j in range(len(RANGE_BINS) - 1):
            c = table.get((i, j))
            if c is None:
                row += '%-17s' % '—'
            elif kind == 'err':
                row += '%-17s' % ('—' if not np.isfinite(c[2]) else '%+.1f (%+.1f~%+.1f)' % (
                    100 * c[2], 100 * c[3], 100 * c[4]))
            else:
                row += '%-17s' % ('%3.0f%% (%d)' % (100 * c[1], c[0]))
        lines.append(row)
    return lines


def draw(path, label, theta, rng, lines, e_lid, cam=None, extent=None):
    """Top view from the lidar (forward = up), points coloured by error."""
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        return
    s, w, h = 400, 640, 720
    cx, cy = w // 2, 460
    img = Image.new('RGB', (w, h), '#fcfcfb')
    g = ImageDraw.Draw(img)

    def p(x, y):
        return cx - y * s, cy - x * s
    for rad in (0.3, 0.45, 0.6, 1.0):
        g.ellipse([cx - rad * s, cy - rad * s, cx + rad * s, cy + rad * s], outline='#e4e3df')
    g.rectangle([*p(BODY[1], BODY[2] - 0.01), *p(BODY[0] + 0.01, -BODY[2] + 0.01)],
                outline='#0b0b0b', width=2)
    for (phi, d), colour in lines:
        n, t = np.array([math.cos(phi), math.sin(phi)]), np.array([-math.sin(phi), math.cos(phi)])
        a, b = n * d - t * 1.2, n * d + t * 1.2
        g.line([p(*a), p(*b)], fill=colour, width=2)
    x, y = rng * np.cos(theta), rng * np.sin(theta)
    phi, d = lines[0][0]
    err = x * math.cos(phi) + y * math.sin(phi) - d       # perpendicular: - = car side
    if extent is not None:                                # the usable part's ends
        n, t = np.array([math.cos(phi), math.sin(phi)]), np.array(tangent(phi))
        for s_end in extent:
            if np.isfinite(s_end):
                g.line([p(*(n * (d - 0.06) + t * s_end)), p(*(n * (d + 0.06) + t * s_end))],
                       fill='#0b0b0b', width=3)
    for xi, yi, ei in zip(x, y, err):
        if not np.isfinite(xi) or abs(xi) > 1.1 or abs(yi) > 0.75:
            continue
        colour = ('#9a9893' if abs(ei) > WINDOW else '#d63b2a' if ei < -0.01
                  else '#2a78d6' if ei > 0.01 else '#3a3936')
        a, b = p(xi, yi)
        g.ellipse([a - 1.5, b - 1.5, a + 1.5, b + 1.5], fill=colour)
    if cam is not None:
        for th, r in zip(*cam):
            a, b = p(r * math.cos(th), r * math.sin(th))
            g.rectangle([a - 2, b - 2, a + 2, b + 2], outline='#e08a00')
    try:
        f = ImageFont.truetype('C:/Windows/Fonts/msjh.ttc', 15)
    except OSError:
        f = ImageFont.load_default()
    g.text((10, 8), label, font=f, fill='#0b0b0b')
    g.text((10, 30), '線：綠 = 正對擬合距離　橘 = 捲尺距離（角度都用前後對稱細調）　灰 = 捲尺', font=f,
           fill='#52514e')
    g.text((10, 52), '點：紅 = 比牆近 > 1 cm　藍 = 比牆遠 > 1 cm　黑 = ±1 cm　淺灰 = 不在這面牆',
           font=f, fill='#52514e')
    g.text((10, 74), '橘框 = 相機牆腳　黑短線 = 牆段的兩端　虛圓 30/45/60/100 cm', font=f,
           fill='#52514e')
    img.save(path)


def analyse(field, tape, out, camera=True, tape_path=''):
    """Run everything (tape: load_tape's dict); return the report lines."""
    sectors = mask_sectors()
    os.makedirs(out, exist_ok=True)
    report = ['斜看黑牆：光達（%s）和相機的距離誤差；誤差 = 量到 − 牆線（cm，− = 比牆近）'
              % ('已扣 %.3f m，和 scan_node 一樣' % RANGE_OFFSET),
              '資料：%s　捲尺：%s' % (field, tape_path), '']
    report.append('一、牆線：距離用光達正對 ±%.0f° 擬合（沒有正對回波時用捲尺），角度用前後對稱細調'
                  % NORMAL_DEG)
    report.append('  標籤       牆    捲尺 距離 / 角度    正對擬合 距離 / 角度（點數）   擬合−捲尺   '
                  '前後對稱角度（−正對）   用的牆線')
    pooled, pooled_cam, per_label = [], [], {}
    rows = []
    for label, (wall, centre, yaw, given) in tape.items():
        npy = os.path.join(field, 'r550_lidartest', label + '.npy')
        if not os.path.exists(npy):
            report.append('  %-10s 沒有 %s' % (label, npy))
            continue
        theta, rng, inten = lidar_points(npy)
        phi_t, d_t = tape_line(wall, centre, yaw)
        ext0 = wall_extent(theta, rng, phi_t, d_t, given, sectors)
        fit = fit_scan_line(theta, rng, phi_t, d_t, ext0)
        base = {'left': 90.0, 'right': -90.0, 'front': 0.0}[wall]

        def yaw_of(p):
            return (base - math.degrees(p)) * (1 if wall != 'right' else -1)
        yaw_t = '—' if yaw is None else '%+.1f°' % math.degrees(yaw)
        if fit is not None:
            phi_f, d, n = fit
            # head-on fit: the distance is right; its yaw only to ~0.2 deg (15 deg of wall)
            sym = fit_symmetric(theta, rng, phi_f, d, ext0, span_deg=2.0, step_deg=0.02)
            col = '%5.1f cm / %+5.1f°（%d）' % (100 * d, yaw_of(phi_f), n)
            dd = '%+5.1f cm' % (100 * (d - d_t))
        else:
            phi_f, d = phi_t, d_t
            sym = fit_symmetric(theta, rng, phi_t, d_t, ext0)
            col, dd = '正對沒有回波', ''
        if sym is not None:
            phi = sym[0]
            sym_txt = ('%+5.1f°（%+.2f°）' % (yaw_of(phi), yaw_of(phi) - yaw_of(phi_f))
                       if fit is not None else '%+5.1f°' % yaw_of(phi))
            if fit is not None and abs(yaw_of(phi) - yaw_of(phi_f)) > 0.5:
                phi = phi_f                    # sides differ beyond the fit's own error
                sym_txt += ' 前後不對稱！用正對角度'
                used = '正對擬合'
            else:
                used = ('正對距離＋對稱角度' if fit is not None else '捲尺距離＋對稱角度')
        else:
            phi = phi_f
            sym_txt = '—（斜看的點不夠）'
            used = '正對擬合' if fit is not None else '捲尺'
        report.append('  %-10s %-5s %5.1f cm / %-6s  %-28s %-10s %-22s %s' % (
            label, wall, 100 * d_t, yaw_t, col, dd, sym_txt, used))
        lines = [((phi, d), '#1f9e5a' if fit is not None else '#e08a00'),
                 ((phi_t, d_t), '#9a9893')]
        ext = wall_extent(theta, rng, phi, d, given, sectors)
        report.append('  %-10s     牆段（離轉角或別的面 %.0f cm 以上）：後 %s ～ 前 %s' % (
            '', 100 * EXTENT_MARGIN, '%.2f m' % -ext[0] if np.isfinite(ext[0]) else '到底',
            '%.2f m' % ext[1] if np.isfinite(ext[1]) else '到底'))
        e = errors(theta, rng, phi, d, inten, sectors, ext)
        e['label'] = label
        pooled.append(e)
        per_label[label] = e
        cam = camera_points(field, label) if camera else None
        if cam is not None:
            ce = errors(cam[0], cam[1], phi, d, extent=ext)
            ce['label'] = label
            pooled_cam.append(ce)
        for k in range(len(e['deg'])):
            rows.append((label, 'lidar', '%.2f' % e['deg'][k], '%.1f' % e['inc'][k],
                         '%.4f' % e['r_exp'][k], '' if np.isnan(e['err'][k]) else
                         '%.4f' % e['err'][k], int(e['hit'][k]), '%.0f' % e['inten'][k]
                         if np.isfinite(e['inten'][k]) else '', int(e['ahead'][k])))
        draw(os.path.join(out, label + '.png'), '%s（%s 牆）' % (label, wall), theta, rng, lines,
             e, cam, ext)
    if not pooled:
        report.append('沒有可用的資料')
        return report

    def merge(es):
        keys = ('deg', 'inc', 'r_exp', 'err', 'hit', 'inten', 'ahead')
        return {k: np.concatenate([x[k] for x in es]) for k in keys}
    lid = merge(pooled)
    t = cells(lid)
    report += ['', '二、光達誤差：中位數（中間一半），cm'] + cell_text(t, 'err')
    report += ['', '三、光達回波比例（有回波 / 打到這面牆的光束，括號 = 光束數）'] + cell_text(t, 'share')
    report += ['', '四、每個擺放各自的中位數（cm，同一格每次都一樣 = 可以在 scan_node 修正）']
    labels = [x['label'] for x in pooled]
    report.append('  入射角     ' + ''.join('%-9s' % lb[:8] for lb in labels) + '  最小～最大')
    for i in range(len(INC_BINS) - 1):
        vals = []
        for x in pooled:
            sel = (x['inc'] >= INC_BINS[i]) & (x['inc'] < INC_BINS[i + 1]) & (x['hit'] == 1)
            vals.append(np.median(x['err'][sel]) if sel.sum() >= 10 else np.nan)
        fin = [v for v in vals if np.isfinite(v)]
        report.append('  %3.0f–%2.0f°   ' % (INC_BINS[i], INC_BINS[i + 1]) + ''.join(
            '%-9s' % ('—' if not np.isfinite(v) else '%+.1f' % (100 * v)) for v in vals)
            + ('  %+.1f～%+.1f' % (100 * min(fin), 100 * max(fin)) if fin else ''))
    report += ['', '五、前後拆開（cm）：兩邊的平均 = 斜看本身的誤差；兩邊的差的一半 = 車子擺歪',
               '    （擺歪 δ 度時，斜看那一側短、另一側長；真正的斜看誤差兩側一樣）',
               '  入射角     ' + ''.join('%-9s' % lb[:8] for lb in labels) + '  最小～最大（平均）']
    for i in range(len(INC_BINS) - 1):
        sym, line_anti = [], []
        for x in pooled:
            sel = (x['inc'] >= INC_BINS[i]) & (x['inc'] < INC_BINS[i + 1]) & (x['hit'] == 1)
            a, b = sel & x['ahead'], sel & ~x['ahead']
            if a.sum() >= 10 and b.sum() >= 10:
                ma, mb = np.median(x['err'][a]), np.median(x['err'][b])
                sym.append(0.5 * (ma + mb))
                line_anti.append(0.5 * (ma - mb))
            else:
                sym.append(np.nan)
                line_anti.append(np.nan)
        fin = [v for v in sym if np.isfinite(v)]
        report.append('  %3.0f–%2.0f°   ' % (INC_BINS[i], INC_BINS[i + 1]) + ''.join(
            '%-9s' % ('—' if not np.isfinite(v) else '%+.1f' % (100 * v)) for v in sym)
            + ('  %+.1f～%+.1f' % (100 * min(fin), 100 * max(fin)) if fin else ''))
        report.append('     擺歪的一半' + ''.join(
            '%-9s' % ('' if not np.isfinite(v) else '%+.1f' % (100 * v)) for v in line_anti))
    off = (lid['hit'] == -1).sum()
    report.append('')
    report.append('  不在牆線 %.0f cm 內的回波（另一面牆、人、轉角）：%d 束，沒算進誤差' % (
        100 * WINDOW, off))
    if pooled_cam:
        cam = merge([dict(x, inten=np.full(len(x['deg']), np.nan)) for x in pooled_cam])
        report += ['', '六、相機牆腳誤差：中位數（中間一半），cm'] + cell_text(cells(cam), 'err')
    else:
        report += ['', '六、相機：沒有照片（或 --no-camera）']
    with open(os.path.join(out, 'points.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(('label', 'sensor', 'deg', 'incidence_deg', 'expected_m', 'error_m', 'hit',
                    'intensity', 'ahead'))
        w.writerows(rows)
    with open(os.path.join(out, 'report.txt'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(report) + '\n')
    return report


def selftest(out):
    """
    Synthetic snapshots with a known error: the analysis must give it back.

    Left walls 0.27 / 0.35 / 0.50 m away (0.35: the car 4 deg towards it, the wheels give
    it); beams 0.33 deg apart, 30 turns; the lidar reads 2 cm short beyond 45 deg of
    incidence and returns nothing head-on closer than 0.30 m (black wall); 3 mm noise.
    skew: 0.27 m, the car turned 2 deg but the tape says parallel (no wheels, no head-on
    return): fit_symmetric finds the 2 deg. corner: 0.30 m, the next wall across 0.45 m
    ahead, the returns within 6 cm of the corner 4 cm short more (mixed): wall_extent
    leaves them out.
    """
    rng = np.random.default_rng(0)
    folder = os.path.join(out, 'selftest_field')
    os.makedirs(os.path.join(folder, 'r550_lidartest'), exist_ok=True)
    tape_rows = [('label', 'wall', 'center_cm', 'near_cm', 'far_cm', 'front_cm', 'rear_cm')]
    for label, d, yaw_deg, corner in (('near', 0.27, 0.0, None), ('mid', 0.35, 4.0, None),
                                      ('far', 0.50, 0.0, None), ('skew', 0.27, 2.0, None),
                                      ('corner', 0.30, 0.0, 0.45)):
        yaw = math.radians(yaw_deg)
        phi = math.pi / 2 - yaw
        deg = np.tile(np.arange(-180.0, 180.0, 1.0 / 3.0), 30)
        th = np.radians(deg)
        inc, r_exp = geometry(th, phi, d)
        r = r_exp + np.where(inc > math.radians(45.0), -0.02, 0.0) + rng.normal(0, 0.003, len(th))
        if corner is not None:                     # the next wall, across, corner ahead
            with np.errstate(divide='ignore'):
                r_front = np.where(np.cos(th) > 1e-6, corner / np.cos(th), np.inf)
            s_hit = r_exp * np.cos(th)
            r = np.where(r_front < r_exp, r_front + rng.normal(0, 0.003, len(th)),
                         r - np.where(s_hit > corner - 0.06, 0.04, 0.0))
            r_exp = np.minimum(r_exp, r_front)
        r = np.where(np.isfinite(r_exp) & (r_exp < 3.0), r, 2.5)  # elsewhere: far walls
        blind = (inc < math.radians(30.0)) & (d < 0.30)
        mm = np.where(blind, 0.0, (r + RANGE_OFFSET) * 1000.0)
        np.save(os.path.join(folder, 'r550_lidartest', label + '.npy'),
                np.c_[deg, mm, np.full(len(deg), 40.0)])
        side = 0.5 * WHEELBASE * math.sin(yaw)
        wheels = (('', '') if label == 'skew' else
                  ('%.2f' % (100 * (0.17 - side)), '%.2f' % (100 * (0.17 + side))))
        tape_rows.append((label, 'left', '%.1f' % (100 * d), '', '', *wheels))
    tape = os.path.join(folder, 'tape.csv')
    with open(tape, 'w', newline='', encoding='utf-8') as f:
        csv.writer(f).writerows(tape_rows)
    report = analyse(folder, load_tape(tape), os.path.join(out, 'selftest_out'), camera=False,
                     tape_path=tape)
    with open(os.path.join(out, 'selftest_out', 'points.csv'), encoding='utf-8') as f:
        pts = [r for r in csv.DictReader(f) if r['error_m']]
    ok = True
    for label in ('near', 'mid', 'far', 'skew', 'corner'):
        inc = np.array([float(r['incidence_deg']) for r in pts if r['label'] == label])
        err = np.array([float(r['error_m']) for r in pts if r['label'] == label])
        head_on = np.median(err[inc < 40.0]) if (inc < 40.0).any() else 0.0
        oblique = np.median(err[(inc > 50.0) & (inc < 75.0)])
        far_side = np.median(err[(inc > 60.0) & (inc < 75.0)])
        good = (abs(head_on) < 0.002 and abs(oblique + 0.02) < 0.002
                and abs(far_side + 0.02) < 0.003)
        ok &= good
        report.append('自我測試 %-4s：正對中位數 %+.2f cm（應為 0）、斜看 %+.2f cm（應為 −2.00）→ %s'
                      % (label, 100 * head_on, 100 * oblique, '通過' if good else '不通過'))
    return report, ok


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('field', nargs='?', help='folder with r550_lidartest/ (and r550_camfield/)')
    ap.add_argument('tape', nargs='?', help='TAPE.csv (see the docstring)')
    ap.add_argument('--out', default=None, help='output folder (default FIELD/blackwall)')
    ap.add_argument('--no-camera', action='store_true')
    ap.add_argument('--selftest', action='store_true',
                    help='synthetic snapshots with a known error (writes to --out or .)')
    a = ap.parse_args()
    if a.selftest:
        report, ok = selftest(a.out or '.')
        print('\n'.join(report))
        return 0 if ok else 1
    if not (a.field and a.tape):
        ap.error('give FIELD and TAPE.csv, or --selftest')
    out = a.out or os.path.join(a.field, 'blackwall')
    print('\n'.join(analyse(a.field, load_tape(a.tape), out, camera=not a.no_camera,
                            tape_path=a.tape)))
    print('\n-> %s' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
