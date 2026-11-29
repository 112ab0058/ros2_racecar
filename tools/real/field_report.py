#!/usr/bin/env python3
"""
Orin: field results of orin_auto.sh runs, for the report. READ ONLY (bags, logs in; text out).

    bash ~/racecar_ws/tools/orin_field_report.sh [RUN_DIR ...]   # default: today's runs

Per run:
  driver     corner rule (direction, timing) or network (bc.log); 自動 presses and hand
             keys (web.log)
  moving     time and distance the car moved (EKF speed > 2 cm/s)
  laps       turned heading / 360 deg (EKF), so the same count for the rule and the network;
             corners: the rule's 'corner policy: turn' lines; done: stopped at the start
  latches    too_close stops (bc.log)
  hand-over  network with the rule start (option D, rule_start.py, 2026-11-30): where the
             rule handed the car to the network ('handed to the network' in bc.log);
             latches, laps and standing time are split before / after it (a network run
             without one is all network: E4 compares the network part with the rule)
  E4 part    the whole run, and the network's part after a hand-over: laps, latches per
             lap, hand keys (Ray took over with the drive page's keys), seconds per lap
             (first 自動 to the last move), time 自動 was held (web.log) and the share of
             it the car stood (EKF speed < 2 cm/s). 11-28: network 5-19 %, rule 1-7 %
             of the held time: after a latch Ray let go and drove by hand, so hand keys
             and s per lap show the network's trouble. (The 60 / 44 / 31 % of LOGBOOK
             11-28 is another count: bc_node's closing 'decisions: ... stop %', the
             share of every tick of the run, also before 自動 and while driven by hand;
             the rule runs had 21-28 % by that count.)
  stops      every too_close latch and rule blocked / hold: seconds into the run, who
             drove (rule / network), where the car centre was in the field frame, the
             clock hour (12 = top), straight or corner, and what was too close
  field      the frame of the stops (2026-11-30): the run's /scan placed with the EKF
             (rebuild_map.py), turned square to the walls and centred on the island
             (map_measure.py), then turned by quarter turns so that the start lies in
             straight A at the bottom; straights A, B, C, D counter-clockwise (ccw runs
             go A -> B, cw runs A -> D). RUN_DIR/start.txt with one letter (A-D) says the
             run started in another straight than the usual one: its stops are then
             turned to the same field. --plot PNG draws every run's stops on one field.
  clearance  closest point to the car outline while moving (policy.outline_gap, the same
             outline bc_node stops on), from /scan (lidar only) and /scan_filled (lidar,
             memory, camera: the lidar misses black walls up close), m
  E1         end pose minus start pose (x forward, y left along the start heading, heading)
             wheel  /odom: the STM32's encoder odometry (speed and turn rate from the wheels)
             gyro   /odom speed + /imu/data turn rate (heading from the gyro only)
             ekf    /odometry/filtered (robot_localization: wheel speed + gyro turn rate)
             slam   slam_toolbox map -> odom on top of the EKF (stale if slam stopped)
             walls  heading change mod 90 deg from the walls in the first and last scans
                    (all walls are parallel or square): a truth for the heading in every
                    run, without a tape; 'vs walls' = each estimate's heading error mod 90.
                    2026-11-13 / 11-20 ccw runs (2.5 laps): ekf -4.5 deg, slam -26 / -36.
             scan   the lidar's truth (scan_align.py, 2026-11-28): the end scans and every
                    pass of the start (EKF within 0.25 m, >= 3 m since the last pass),
                    aligned (ICP) to the still start scans. Errors are against it; with
                    the car still it reads 0.2-0.3 cm. The pass table gives the EKF's
                    error after each lap.
             With RUN_DIR/tape.txt: the tape-measured truth (errors against it when
             there is no scan truth).

tape.txt (docs/real/tasks/2026-11-26_field_night.md), cm, four numbers:
    left rear wheel: forward along the start tape, out (away from the car)
    left front wheel: forward, out

    python3 field_report.py [--plot latch_map.png] RUN_DIR ...
"""
import glob
import math
import os
import re
import sys
import time

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from rosidl_runtime_py.utilities import get_message
from wro2026_imitation.policy import outline_gap

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from map_measure import measure, rotate, straightest  # noqa: E402  (same folder: tools/real)
import rebuild_map  # noqa: E402
from scan_align import StartReference, merged, scan_xy  # noqa: E402

WHEELBASE = 0.144          # m, firmware; the tape marks sit on the left wheel centres
HALF_TRACK = 0.085         # m, rear track 0.170 (R550_HARDWARE.md)
MOVING = 0.02              # m/s
CAR_CENTRE = 0.105         # m ahead of base_link (rear axle): body 0.24 forward, 0.031 back
MAP_RES = 0.01             # m, cells of the field-frame map (rebuild_map.py's default)
STRAIGHTS = 'ABCD'         # field frame: A bottom (the start), then counter-clockwise
CORNERS = {('A', 'B'): 'AB', ('C', 'B'): 'BC', ('C', 'D'): 'CD', ('A', 'D'): 'DA'}
TOPICS = ['/odom', '/imu/data', '/odometry/filtered', '/tf', '/scan', '/scan_filled']
LOG_LINE = re.compile(r'^\[\w+\] \[(\d+\.\d+)\] \[[^\]]*\]: (.*)$', re.M)


def yaw_of(q):
    """Yaw (rad) of a geometry_msgs Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    """Angle in -pi..pi."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def relative(start, end):
    """End pose (x, y, yaw) seen from the start pose: (forward, left, heading change)."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(end[2] - start[2])


def tape_truth(rear_fwd, rear_out, front_fwd, front_out):
    """Rear-axle-centre end pose from the two left-wheel tape readings (cm) -> m, m, rad."""
    rf, ro, ff, fo = (v / 100.0 for v in (rear_fwd, rear_out, front_fwd, front_out))
    dth = math.atan2(fo - ro, WHEELBASE + ff - rf)
    # the axle centre is HALF_TRACK to the right of the left rear wheel
    return rf + HALF_TRACK * math.sin(dth), ro + HALF_TRACK * (1.0 - math.cos(dth)), dth


def scan_points(msg, far=2.5):
    """Lidar points (x, y in the lidar frame) between 0.12 m and far."""
    r = np.asarray(msg.ranges, dtype=float)
    a = msg.angle_min + msg.angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.12) & (r < far)
    return np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])


def wall_turn(first, last):
    """
    Heading change mod 90 deg (rad, -45..45 deg) from the walls: every wall of the field
    is parallel or square to the others, so the angle that makes the scan's walls
    straightest moves by minus the car's turn. 5 scans at each end; about 0.5 deg.
    """
    if len(first) < 5 or len(last) < 5:
        return None
    a0 = straightest(np.vstack([scan_points(m) for m in first]), step_deg=0.1)
    a1 = straightest(np.vstack([scan_points(m) for m in last]), step_deg=0.1)
    return mod90(a0 - a1)


def mod90(a):
    """Angle wrapped to -45..45 deg (rad)."""
    q = math.pi / 2.0
    return (a + q / 2.0) % q - q / 2.0


def read_tape(run):
    """The four tape numbers of a run, or None."""
    try:
        with open(os.path.join(run, 'tape.txt'), encoding='utf-8') as f:
            vals = [float(v) for v in re.findall(r'-?\d+(?:\.\d+)?', f.read())]
    except OSError:
        return None
    return vals[:4] if len(vals) >= 4 else None


def read_bag(path):
    """Walk the bag once; return the pose tracks, clearances and timing."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id='mcap'), ConverterOptions('', ''))
    have = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topics = [t for t in TOPICS if t in have]
    reader.set_filter(StorageFilter(topics=topics))
    types = {t: get_message(have[t]) for t in topics}

    out = {'wheel': [], 'gyro': [], 'ekf': [], 'speed': [], 'slam': [], 'clear_scan': [],
           'clear_filled': [], 'map_last': None, 't0': None, 't1': None,
           'first_scans': [], 'last_scans': [], 'scans': []}
    gyro_pose = [0.0, 0.0, 0.0]
    v_wheel, v_ekf, wz_imu, t_imu = 0.0, 0.0, None, None
    ekf_pose, map_odom = None, None
    moving_s, dist, yaw_turned, last_ekf = 0.0, 0.0, 0.0, None
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        t = stamp * 1e-9
        out['t0'] = out['t0'] or t
        out['t1'] = t
        msg = deserialize_message(data, types[topic])
        if topic == '/odom':
            p = msg.pose.pose
            out['wheel'].append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
            v_wheel = msg.twist.twist.linear.x
        elif topic == '/imu/data':
            if t_imu is not None:
                dt = min(t - t_imu, 0.1)
                gyro_pose[2] += wz_imu * dt
                gyro_pose[0] += v_wheel * math.cos(gyro_pose[2]) * dt
                gyro_pose[1] += v_wheel * math.sin(gyro_pose[2]) * dt
            t_imu, wz_imu = t, msg.angular_velocity.z
            out['gyro'].append((t, gyro_pose[0], gyro_pose[1], gyro_pose[2]))
        elif topic == '/odometry/filtered':
            p = msg.pose.pose
            pose = (p.position.x, p.position.y, yaw_of(p.orientation))
            v_ekf = msg.twist.twist.linear.x
            if last_ekf is not None:
                dt = min(t - last_ekf[0], 0.2)
                if abs(v_ekf) > MOVING:
                    moving_s += dt
                dist += abs(v_ekf) * dt
                yaw_turned += wrap(pose[2] - last_ekf[1][2])
            last_ekf = (t, pose)
            ekf_pose = pose
            out['ekf'].append((t,) + pose)
            out['speed'].append((t, v_ekf))
            if map_odom is not None:
                c, s = math.cos(map_odom[2]), math.sin(map_odom[2])
                out['slam'].append((t, map_odom[0] + c * pose[0] - s * pose[1],
                                    map_odom[1] + s * pose[0] + c * pose[1],
                                    wrap(map_odom[2] + pose[2])))
        elif topic == '/tf':
            for tr in msg.transforms:
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    q = tr.transform.translation
                    map_odom = (q.x, q.y, yaw_of(tr.transform.rotation))
                    out['map_last'] = t
        if topic == '/scan':
            if len(out['first_scans']) < 10:          # the 5 after the first 5
                out['first_scans'].append(msg)
            out['last_scans'] = (out['last_scans'] + [msg])[-5:]
            out['scans'].append((t, np.asarray(msg.ranges, dtype=np.float32), msg.angle_min,
                                 msg.angle_increment))
        if topic in ('/scan', '/scan_filled') and abs(v_ekf) > MOVING:
            gap = outline_gap(np.asarray(msg.ranges, dtype=float), msg.angle_min,
                              msg.angle_increment)
            gap = gap[np.isfinite(gap)]
            if len(gap):
                key = 'clear_scan' if topic == '/scan' else 'clear_filled'
                out[key].append((t, float(gap.min())))
    out.update(moving_s=moving_s, dist=dist, laps=yaw_turned / (2.0 * math.pi))
    return out


def read_logs(run):
    """Driver, presses, corners, latches from bc.log and web.log."""
    def read(name):
        try:
            with open(os.path.join(run, name), encoding='utf-8', errors='replace') as f:
                return f.read()
        except OSError:
            return ''
    bc, web = read('bc.log'), read('web.log')
    mode = re.search(r'policy corner \((\w+), timing (\w+)', bc)
    if re.search(r'policy model\b', bc):
        start = re.search(r'the corner rule \((\w+), timing (\w+)\) drives the start', bc)
        driver = 'network, rule start %s %s' % start.groups() if start else 'network'
    elif mode:
        driver = 'rule %s %s' % mode.groups()
    elif 'policy corner' in bc:
        driver = 'rule (log before 11-23)'
    else:
        driver = '?'
    picked = re.search(r'corner policy: direction (ccw|cw) at ([\d.]+) m', bc)
    if picked:
        driver += ' -> %s at %s m' % picked.groups()
    phone = re.findall(r'phone: (\S+)', web)
    handover, stops = None, []
    for t, m in log_lines(bc):
        got = re.match(r'corner policy: handed to the network at ([\d.]+) m', m)
        if got and handover is None:
            handover = (t, float(got.group(1)))
        if m.startswith('state: too_close'):
            why = re.search(r'鎖住停車：([^｜)]*)', m)
            stops.append((t, 'latch', why.group(1) if why else ''))
        got = re.match(r'corner policy: (blocked|hold)\b', m)
        if got:
            stops.append((t, got.group(1), ''))
    presses = [(t, m.split()[1]) for t, m in log_lines(web) if m.startswith('phone: ')]
    return {
        'driver': driver,
        'network': driver.startswith('network'),
        'auto': phone.count('自動'),
        'hand': sum(1 for p in phone if p not in ('自動', '停')),
        'corners': len(re.findall(r'corner policy: turn\b', bc)),
        'done': 'corner policy: done' in bc,
        'latches': len(re.findall(r'state: too_close', bc)),
        'handover': handover,
        'stops': stops,
        'presses': presses,
        'map': os.path.exists(os.path.join(run, 'map.yaml')),
    }


def log_lines(text):
    """(time s, message) of every ROS log line ('[INFO] [1795861894.69] [bc_node]: ...')."""
    return [(float(t), m) for t, m in LOG_LINE.findall(text)]


def held_time(presses, speed, t_end, t_from=None):
    """
    (s 自動 was held, s of it the car stood): every 'phone: 自動' line holds until the next
    phone line (停 on release, or a hand key); stood = EKF speed < MOVING. Only from
    t_from on when given (the network part of a rule-start run).
    """
    if len(speed) < 2:
        return 0.0, 0.0
    s = np.asarray(speed, dtype=float)
    dt = np.minimum(np.diff(s[:, 0], append=s[-1, 0]), 0.2)
    slow = np.abs(s[:, 1]) < MOVING
    held = stood = 0.0
    for i, (t, key) in enumerate(presses):
        if key != '自動':
            continue
        a = t if t_from is None else max(t, t_from)
        b = presses[i + 1][0] if i + 1 < len(presses) else t_end
        if b <= a:
            continue
        held += b - a
        pick = (s[:, 0] >= a) & (s[:, 0] < b)
        stood += float(dt[pick & slow].sum())
    return held, stood


def laps_from(ekf, t_from):
    """Laps (turned heading / 360 deg, EKF) from t_from to the end of the run."""
    e = np.asarray(ekf, dtype=float)
    if len(e) < 2:
        return 0.0
    uy = np.unwrap(e[:, 3])
    return abs(uy[-1] - float(np.interp(t_from, e[:, 0], uy))) / (2.0 * math.pi)


def part(logs, bag, t_from, by):
    """
    E4 numbers of one driver's part of a run, from t_from to the end: laps, too_close
    latches, hand keys (Ray took over: keys other than 自動 / 停 / 重置), seconds per lap
    (first 自動 from t_from to the last move), 自動 held and the share of it standing.
    """
    t1 = bag['t1'] or t_from
    held, stood = held_time(logs['presses'], bag['speed'], t1, t_from)
    laps = laps_from(bag['ekf'], t_from)
    moves = [t for t, v in bag['speed'] if abs(v) > MOVING and t >= t_from]
    first = [t for t, k in logs['presses'] if k == '自動']
    begin = max(first[0], t_from) if first else None      # 自動 may be held at a hand-over
    secs = moves[-1] - begin if moves and begin and moves[-1] > begin else float('nan')
    latches = sum(1 for t, k, _ in logs['stops'] if k == 'latch' and t >= t_from)
    per = laps if laps > 0.05 else float('nan')
    return {'by': by, 'laps': laps, 'held': held, 'stood': stood, 'latches': latches,
            'hand': sum(1 for t, k in logs['presses']
                        if t >= t_from and k not in ('自動', '停', '重置')),
            'latch_lap': latches / per, 'secs_lap': secs / per}


def part_text(p):
    """One line of a part's E4 numbers."""
    return ('%.2f laps, %d latches (%.1f per lap), %d hand keys, %.0f s per lap, 自動 held '
            '%.0f s, standing %.0f %%' % (p['laps'], p['latches'], p['latch_lap'], p['hand'],
                                         p['secs_lap'], p['held'],
                                         pct(p['stood'], p['held'])))


def quarter(p, k):
    """Points (N x 2) turned by k quarter turns counter-clockwise."""
    p = np.atleast_2d(np.asarray(p, dtype=float))
    for _ in range(k % 4):
        p = np.column_stack([-p[:, 1], p[:, 0]])
    return p


def box(lo, hi, k):
    """The rectangle lo..hi (x, y) after k quarter turns: (x0, y0, x1, y1)."""
    c = quarter([[lo[0], lo[1]], [hi[0], hi[1]]], k)       # nan stays nan (wall not seen)
    return (float(np.min(c[:, 0])), float(np.min(c[:, 1])), float(np.max(c[:, 0])),
            float(np.max(c[:, 1])))


def read_start(run):
    """The start straight letter from RUN_DIR/start.txt (A-D), default A."""
    try:
        with open(os.path.join(run, 'start.txt'), encoding='utf-8') as f:
            got = re.search(r'[A-Da-d]', f.read())
    except OSError:
        return 'A', False
    return (got.group(0).upper(), True) if got else ('A', False)


def field_frame(bag, letter, range_offset):
    """
    The field frame of a run (see the module help), or None when the island is not found:
    dict with to(t) -> (x, y, heading) of the car centre in the field at time t,
    island (x0, y0, x1, y1) and inside (x0, y0, x1, y1) in m.
    """
    e = np.asarray(bag['ekf'], dtype=float)
    if len(e) < 10 or len(bag['scans']) < 20:
        return None
    placed = rebuild_map.placed_scans(bag['scans'], e, range_offset)
    if not placed:
        return None
    grid, x0, y0 = rebuild_map.build(placed, MAP_RES)
    iy, ix = np.nonzero(grid > rebuild_map.L_OCC)
    pts = np.column_stack([x0 + (ix + 0.5) * MAP_RES, y0 + (iy + 0.5) * MAP_RES])
    if len(pts) < 100:
        return None
    ang = straightest(pts)
    m = measure(rotate(pts, ang))
    if m['island'] is None:
        return None
    centre = np.asarray(m['centre'], dtype=float)
    uy = np.unwrap(e[:, 3])
    s0 = rotate(e[:1, 1:3], ang)[0] - centre
    # quarter turns that put the start below the island (straight A), then to its letter
    k = (int(round((-90.0 - math.degrees(math.atan2(s0[1], s0[0]))) / 90.0))
         + STRAIGHTS.index(letter)) % 4

    def to(t):
        x, y = float(np.interp(t, e[:, 0], e[:, 1])), float(np.interp(t, e[:, 0], e[:, 2]))
        yaw = float(np.interp(t, e[:, 0], uy))
        c = np.array([[x + CAR_CENTRE * math.cos(yaw), y + CAR_CENTRE * math.sin(yaw)]])
        p = quarter(rotate(c, ang) - centre, k)[0]
        return float(p[0]), float(p[1]), wrap(yaw - ang + k * math.pi / 2.0)

    (ilo, ihi) = m['island']
    return {'to': to, 'island': box(ilo, ihi, k),
            'inside': box((m['left'], m['bottom']), (m['right'], m['top']), k)}


def clock(x, y):
    """Clock hour of a field point seen from the island centre (12 = top, 6 = straight A)."""
    h = int(round(3.0 - math.degrees(math.atan2(y, x)) / 30.0)) % 12
    return h or 12


def where(x, y, island):
    """'straight A' .. 'corner DA' of a field point, from the island's edges."""
    x0, y0, x1, y1 = island
    sx = 'D' if x < x0 else ('B' if x > x1 else None)
    sy = 'A' if y < y0 else ('C' if y > y1 else None)
    if sx and sy:
        return 'corner ' + CORNERS[(sy, sx)]
    return 'straight ' + (sx or sy) if (sx or sy) else 'island?'


def end_poses(bag):
    """E1: (forward, left, heading) end minus start for every estimate that has data."""
    poses = {}
    for name in ('wheel', 'gyro', 'ekf', 'slam'):
        track = bag[name]
        if len(track) >= 2:
            poses[name] = relative(track[0][1:], track[-1][1:])
    return poses


def scan_truth(bag, near=0.25, between=3.0):
    """
    E1 truth from the lidar (scan_align): return (end, passes).

    end = (pose, rms, pairs, agree, tried) of the end scans when the car is still there,
    near the start, else None; passes = list of
    (driven m, truth pose, EKF pose) at every pass of the start: the EKF within `near` m
    of the start pose after `between` m of driving since the last pass; the nearest scan
    and its two neighbours, merged with the EKF's motion over those 0.2 s.
    """
    scans, ekf = bag['scans'], bag['ekf']
    if len(scans) < 20 or len(ekf) < 10:
        return None, []
    e = np.array(ekf)
    uy = np.unwrap(e[:, 3])
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(e[:, 1]), np.diff(e[:, 2])))])

    def pose(t):
        return (float(np.interp(t, e[:, 0], e[:, 1])), float(np.interp(t, e[:, 0], e[:, 2])),
                float(np.interp(t, e[:, 0], uy)))

    ref_scans = scans[5:10]                       # as wall_turn: the 5 after the first 5
    ref = StartReference([s[1:] for s in ref_scans])
    start = pose(ref_scans[2][0])
    end = None
    last = scans[-5:]
    p0, p1 = pose(last[0][0]), pose(last[-1][0])
    guess = relative(start, p1)
    # still at the end, near the start (far away the scans hardly overlap: 11-26 22:48
    # ended 1.3 m off, 64 pairs, 2 of 8 starts agreed)
    if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.005 and math.hypot(*guess[:2]) < 0.5:
        src = np.vstack([scan_xy(*s[1:]) for s in last])
        end = ref.align(src, guess, also_still=True)
        if end and 2 * end[3] <= end[4]:
            end = None
    st = np.array([s[0] for s in scans])
    rel = [relative(start, pose(t)) for t in st]
    d = np.array([math.hypot(r[0], r[1]) for r in rel])
    dist = np.interp(st, e[:, 0], cum)
    passes, last_d, i = [], 0.0, 0
    while i < len(st):
        if d[i] < near and dist[i] - last_d > between:
            j = i
            while j + 1 < len(st) and d[j + 1] < near:
                j += 1
            k = i + int(np.argmin(d[i:j + 1]))
            last_d, i = dist[k], j + 1
            if 1 <= k < len(scans) - 1:
                group = scans[k - 1:k + 2]
                src = merged([s[1:] for s in group], [pose(s[0]) for s in group])
                got = ref.align(src, rel[k])
                if got and 2 * got[3] <= got[4]:
                    got = None                      # the starts disagree: no truth
                passes.append((float(dist[k]), got, rel[k]))
        else:
            i += 1
    return end, passes


def lowest(track):
    """(m, seconds into the run) of the smallest clearance, or None."""
    if not track:
        return None
    t, v = min(track, key=lambda a: a[1])
    return v, t


def report(run):
    """Print one run's block; return a summary row."""
    name = os.path.basename(run.rstrip('/'))
    bag_dir = os.path.join(run, 'bag')
    if not os.path.isdir(bag_dir):
        print('%s: no bag' % name)
        return None
    logs = read_logs(run)
    bag = read_bag(bag_dir)
    t0 = bag['t0'] or 0.0
    print('== %s  (%s)' % (name, logs['driver']))
    print('   bag %.0f s; moving %.0f s, %.2f m; laps %.2f (heading); rule corners %d%s; '
          '自動 presses %d, hand keys %d; too_close latches %d; map saved %s'
          % ((bag['t1'] or t0) - t0, bag['moving_s'], bag['dist'], bag['laps'],
             logs['corners'], ', stopped at the start' if logs['done'] else '',
             logs['auto'], logs['hand'], logs['latches'], 'yes' if logs['map'] else 'NO'))
    if bag['map_last'] is not None and bag['t1'] - bag['map_last'] > 2.0:
        print('   slam stopped %.0f s into the bag (map -> odom stale after that)'
              % (bag['map_last'] - t0))
    for key, label in (('clear_scan', 'lidar'), ('clear_filled', 'filled')):
        low = lowest(bag[key])
        if low:
            print('   closest to the car outline while moving (%s): %.3f m at %.0f s'
                  % (label, low[0], low[1] - t0))
    t1 = bag['t1'] or t0
    hand = logs['handover']
    if hand:
        net_from = hand[0]
    elif logs['network'] and 'rule start' not in logs['driver']:
        net_from = t0                   # the network drove the whole run (before 11-30)
    else:
        net_from = None                 # the rule drove (a rule-start run that never handed)
    letter, given = read_start(run)
    date = re.search(r'(\d{8})_\d{6}', name)
    offset = 0.036 if date and int(date.group(1)) < rebuild_map.RANGE_FIX_DATE else 0.0
    frame = field_frame(bag, letter, offset)
    if frame:
        isl, ins = frame['island'], frame['inside']
        print('   field frame (EKF map; start in straight %s%s): island %.2f x %.2f m, '
              'inside %.2f x %.2f m' % (letter, ', start.txt' if given else ', the usual one',
                                         isl[2] - isl[0], isl[3] - isl[1],
                                         ins[2] - ins[0], ins[3] - ins[1]))
    else:
        print('   field frame: no island in the EKF map (stops without field positions)')
    whole = part(logs, bag, t0, 'network' if net_from == t0 else 'rule')
    print('   whole run: %s' % part_text(whole))
    net, hand_pos = None, None
    if logs['network'] and net_from is None:
        print('   rule start: no hand-over to the network (the rule drove the whole run)')
    if net_from is not None and hand:
        net = part(logs, bag, net_from, 'network')
        about = 'after the hand-over at %.2f m driven, %.0f s into the run' % (
            hand[1], hand[0] - t0)
        if frame:
            hand_pos = frame['to'](hand[0])
            about += ', field %+.2f %+.2f m, %d o\'clock, %s' % (
                hand_pos[0], hand_pos[1], clock(*hand_pos[:2]),
                where(hand_pos[0], hand_pos[1], frame['island']))
        print('   network part (%s): %s' % (about, part_text(net)))
    e4 = net or whole                   # the part E4 compares: the network's, else the run
    stops = []
    for t, kind, why in logs['stops']:
        pos = frame['to'](t) if frame else None
        stops.append({'t': t - t0, 'kind': kind, 'why': why, 'pos': pos,
                      'by': 'network' if net_from is not None and t >= net_from else 'rule',
                      'clock': clock(*pos[:2]) if pos else None,
                      'where': where(pos[0], pos[1], frame['island']) if pos else ''})
    if stops:
        print('   stops: #, s into the run, kind, driver, field x y m, heading deg, clock, '
              'where, what was too close')
        for i, s in enumerate(stops, 1):
            p = '(no field frame)'
            if s['pos']:
                p = '%+6.2f %+6.2f %+5.0f %2d  %-9s' % (s['pos'][0], s['pos'][1],
                                                     math.degrees(s['pos'][2]), s['clock'],
                                                     s['where'])
            print('      %2d %6.1f  %-7s %-7s %s  %s' % (i, s['t'], s['kind'], s['by'], p,
                                                     s['why']))
    poses = end_poses(bag)
    tape = read_tape(run)
    tape_pose = tape_truth(*tape) if tape else None
    walls = wall_turn(bag['first_scans'][5:], bag['last_scans'])
    end_scan, passes = scan_truth(bag)
    truth = end_scan[0] if end_scan else tape_pose
    if poses:
        print('   E1 end - start      forward m   left m   heading deg'
              + ('   vs walls deg' if walls is not None else '')
              + ('   error m   heading err deg (vs %s)' % ('scan' if end_scan else 'tape')
                 if truth else ''))
    if walls is not None:
        print('      walls (heading mod 90 deg)                %5.1f' % math.degrees(walls))
    if end_scan:
        print('      scan          %9.3f %8.3f %11.1f   (ICP rms %.4f m, %d pairs, %d/%d '
              'starts agree)' % (end_scan[0][0], end_scan[0][1], math.degrees(end_scan[0][2]),
                                 *end_scan[1:]))
    if tape_pose:
        print('      tape          %9.3f %8.3f %11.1f'
              % (tape_pose[0], tape_pose[1], math.degrees(tape_pose[2])))
    for k, (fx, fy, fh) in poses.items():
        line = '      %-6s        %9.3f %8.3f %11.1f' % (k, fx, fy, math.degrees(fh))
        if walls is not None:
            line += '   %+12.1f' % math.degrees(mod90(fh - walls))
        if truth:
            line += '   %7.3f %13.1f' % (math.hypot(fx - truth[0], fy - truth[1]),
                                         math.degrees(wrap(fh - truth[2])))
        print(line)
    if passes:
        print('   E1 passes of the start (scan truth; EKF error = EKF - truth)')
        print('      driven m   truth fwd  left m  heading deg | EKF err fwd  left  |e| m  '
              'heading deg | rms m  pairs agree')
        for dist, got, ekf in passes:
            if got is None:
                print('      %8.2f   no truth (ICP failed or the starts disagree)' % dist)
                continue
            (tx, ty, th), rms, n, agree, tried = got
            ex, ey = ekf[0] - tx, ekf[1] - ty
            print('      %8.2f   %+9.3f %+7.3f %+9.2f   | %+11.3f %+6.3f %5.3f %+9.2f   | %.4f '
                  '%5d %d/%d' % (dist, tx, ty, math.degrees(th), ex, ey, math.hypot(ex, ey),
                                 math.degrees(wrap(ekf[2] - th)), rms, n, agree, tried))
    low_s, low_f = lowest(bag['clear_scan']), lowest(bag['clear_filled'])
    return {'name': name, 'driver': logs['driver'], 'laps': bag['laps'],
            'latches': logs['latches'], 'low_scan': low_s[0] if low_s else float('nan'),
            'low_filled': low_f[0] if low_f else float('nan'),
            'map': 'yes' if logs['map'] else 'NO', 'e4': e4,
            'from': hand[1] if hand else None, 'stops': stops, 'hand_pos': hand_pos,
            'island': frame['island'] if frame else None,
            'inside': frame['inside'] if frame else None}


def pct(part, whole):
    """part / whole in % (nan when whole is 0)."""
    return 100.0 * part / whole if whole else float('nan')


def plot(rows, path):
    """Every run's stops on one field (straight A at the bottom), as a PNG at path."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.lines import Line2D
    from matplotlib.patches import Rectangle
    fonts = {f.name for f in font_manager.fontManager.ttflist}
    for font in ('Noto Sans CJK TC', 'Noto Serif CJK TC', 'Microsoft JhengHei',
                 'Noto Sans CJK JP'):
        if font in fonts:
            plt.rcParams['font.family'] = font
            break
    framed = [r for r in rows if r['island']]
    if not framed:
        print('plot: no run with a field frame, nothing drawn')
        return
    isl = np.nanmedian(np.array([r['island'] for r in framed]), axis=0)
    ins = np.nanmedian(np.array([r['inside'] for r in framed]), axis=0)
    fig, ax = plt.subplots(figsize=(8.5, 8.5))
    ax.add_patch(Rectangle(isl[:2], isl[2] - isl[0], isl[3] - isl[1], fc='0.85', ec='0.3',
                           lw=1.5))
    if np.all(np.isfinite(ins)):
        ax.add_patch(Rectangle(ins[:2], ins[2] - ins[0], ins[3] - ins[1], fill=False,
                               ec='0.3', lw=1.5))
    out = np.where(np.isfinite(ins), ins, isl + np.array([-0.4, -0.4, 0.4, 0.4]))
    for text, x, y in (('A（起點直道）', 0.0, (isl[1] + out[1]) / 2.0),
                       ('B', (isl[2] + out[2]) / 2.0, 0.0), ('C', 0.0, (isl[3] + out[3]) / 2.0),
                       ('D', (isl[0] + out[0]) / 2.0, 0.0)):
        ax.text(x, y, text, ha='center', va='center', fontsize=12, color='0.45')
    colours = plt.get_cmap('tab10')
    handles = []
    for n, r in enumerate(rows):
        c = colours(n % 10)
        d = r['driver']
        kind = '網路（規則起跑）' if 'rule start' in d else ('網路' if d.startswith('network')
                                                           else '規則')
        way = '逆' if r['laps'] > 0.25 else ('順' if r['laps'] < -0.25 else '')
        stamp = re.search(r'\d{4}(\d{2})(\d{2})_(\d{2})(\d{2})', r['name'])
        when = '%s-%s %s:%s' % stamp.groups() if stamp else r['name']
        n_latch = sum(1 for s in r['stops'] if s['kind'] == 'latch')
        handles.append(Line2D([], [], color=c, marker='s', ls='',
                              label='%s %s%s，鎖住 %d 次%s' % (
                                  when, kind, way, n_latch,
                                  '' if r['island'] else '（沒有場地座標，未畫）')))
        for i, s in enumerate(r['stops'], 1):
            if not s['pos']:
                continue
            x, y, h = s['pos']
            ax.plot(x, y, marker='o' if s['by'] == 'rule' else '^', ms=9, ls='',
                    mec=c, mfc=c if s['kind'] == 'latch' else 'none', mew=1.8)
            ax.arrow(x, y, 0.07 * math.cos(h), 0.07 * math.sin(h), color=c, width=0.003,
                     head_width=0.02, length_includes_head=True)
            ax.annotate(str(i), (x, y), xytext=(5, 5), textcoords='offset points',
                        fontsize=7, color=c)
        if r['hand_pos']:
            ax.plot(r['hand_pos'][0], r['hand_pos'][1], marker='*', ms=15, ls='', color=c,
                    mec='k', mew=0.6)
    handles += [Line2D([], [], color='0.3', marker='o', ls='', label='規則開時鎖住'),
                Line2D([], [], color='0.3', marker='^', ls='', label='網路開時鎖住'),
                Line2D([], [], color='0.3', marker='o', mfc='none', ls='',
                       label='規則「過不了彎」停'),
                Line2D([], [], color='0.3', marker='*', ms=12, ls='', label='交接給網路'),
                Line2D([], [], color='0.3', ls='', marker=r'$\rightarrow$', ms=12,
                       label='車頭方向；數字＝每趟第幾次')]
    ax.legend(handles=handles, loc='center', fontsize=8, frameon=False)
    ax.set_aspect('equal')
    ax.set_xlabel('x（m，場地座標，原點是島的中心）')
    ax.set_ylabel('y（m）')
    ax.set_title('鎖住位置（每趟的起點直道轉到下方的 A；逆時針 A→B→C→D）')
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)
    print('plot saved %s' % path)


def main(argv):
    """Entry point."""
    runs, plot_path = list(argv[1:]), None
    if '--plot' in runs:
        i = runs.index('--plot')
        plot_path = runs[i + 1] if i + 1 < len(runs) else None
        del runs[i:i + 2]
        if not plot_path:
            print('--plot needs a PNG path')
            return 1
    if not runs:
        today = time.strftime('%Y%m%d')
        runs = sorted(glob.glob(os.path.expanduser('~/r550_map/%s_*_auto' % today)))
        if not runs:
            print('no runs today in ~/r550_map; give run folders as arguments')
            return 1
    rows = [r for r in (report(run) for run in runs) if r]
    if len(rows) > 1:
        print('\nsummary (E4): run, driver, laps, latches, closest lidar / filled m, map')
        for r in rows:
            print('  %-22s %-34s %5.2f %3d %7.3f %7.3f  %s'
                  % (r['name'], r['driver'], r['laps'], r['latches'], r['low_scan'],
                     r['low_filled'], r['map']))
        print('\nsummary (E4, rule vs network; a rule-start run: its network part from the '
              'hand-over):\n  run                    by       from m  laps latches /lap hand '
              's/lap standing %')
        for r in rows:
            p = r['e4']
            print('  %-22s %-8s %6s %5.2f %5d %5.1f %4d %5.0f %5.0f'
                  % (r['name'], p['by'], '%.2f' % r['from'] if r['from'] is not None else '-',
                     p['laps'], p['latches'], p['latch_lap'], p['hand'], p['secs_lap'],
                     pct(p['stood'], p['held'])))
    if plot_path:
        plot(rows, os.path.expanduser(plot_path))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
