"""Turn recorded scans and commands into labelled samples. Pure numpy, no ROS."""
import numpy as np

from .features import FULL_LEFT, FULL_RIGHT, LEFT, RIGHT, STRAIGHT

MIN_FORWARD = 0.05      # m/s; slower frames (stopped, ramping, reverse) are not used
# 1/m; a command curving less counts as straight. Curvature, not yaw rate: since
# 2026-12-04 straight is sent with the drift trim (up to 0.3 1/m), which the yaw rate
# limit of before (0.05 rad/s) called a right turn above 0.17 m/s. The smallest turn
# sent is 1.33 1/m (0.75 m, corner rule); the phone keys send 2 (0.5 m).
STRAIGHT_K = 0.6
MAX_CMD_AGE = 0.2       # s; a scan without a command this fresh is not used
# m; a commanded radius below this is full lock. Small turns are 0.5 m (phone keys) or
# 0.75 m (corner rule since 2026-12-04), full lock 0.315 m left / 0.35 m right (firmware
# of 2026-12-01); 0.42 m lies between them.
FULL_SPLIT = 0.42
# s; bc_node publishes its decision for a scan on its next 20 Hz tick, before the next
# scan (0.1 s later): the last bc/decision up to this long after a scan is the scan's own
DECISION_DELAY = 0.08
NO_LABEL = -1
MIN_SPEED_K = 0.02      # m/s; slower, the curvature stays at its last value (Driver.on_odom)


def label_of(vx, wz):
    """Return the label of a command (features.LABELS), or NO_LABEL if not driving forward."""
    if vx < MIN_FORWARD:
        return NO_LABEL
    if abs(wz / vx) <= STRAIGHT_K:
        return STRAIGHT
    full = vx / abs(wz) < FULL_SPLIT
    if wz > 0:
        return FULL_LEFT if full else LEFT
    return FULL_RIGHT if full else RIGHT


def matched_commands(scan_t, cmd_t, max_age=MAX_CMD_AGE):
    """Return, per scan, the index of the last command at or before it (-1: none fresh)."""
    scan_t, cmd_t = np.asarray(scan_t), np.asarray(cmd_t)
    last = np.searchsorted(cmd_t, scan_t, side='right') - 1
    if not len(cmd_t):
        return np.full(len(scan_t), -1)
    stale = (last < 0) | (scan_t - cmd_t[np.maximum(last, 0)] > max_age)
    return np.where(stale, -1, last)


def label_scans(scan_t, cmd_t, cmd_vx, cmd_wz, max_age=MAX_CMD_AGE):
    """Return the label of each scan: the last command sent at or before it."""
    labels = np.full(len(scan_t), NO_LABEL, dtype=np.int8)
    for s, c in enumerate(matched_commands(scan_t, cmd_t, max_age)):
        if c >= 0:
            labels[s] = label_of(cmd_vx[c], cmd_wz[c])
    return labels


def decision_labels(scan_t, dec_t, dec, delay=DECISION_DELAY):
    """
    Return, per scan, bc_node's decision for it (bc/decision; NO_LABEL: none or STOP).

    The executed command at a scan is the decision on an earlier scan: it passes bc_node's,
    web_teleop's and base_node's 20 Hz timers, 0-150 ms. Labelled with it, the network
    learns the rule's timing one scan late (about 1 cm at 0.1 m/s; code review
    2026-12-04). The last decision up to delay s after the scan is the scan's own.
    """
    scan_t, dec_t = np.asarray(scan_t, dtype=float), np.asarray(dec_t, dtype=float)
    out = np.full(len(scan_t), NO_LABEL, dtype=np.int8)
    if not len(dec_t):
        return out
    last = np.searchsorted(dec_t, scan_t + delay, side='right') - 1
    for s, d in enumerate(last):
        if d >= 0 and dec_t[d] >= scan_t[s] and dec[d] >= 0:
            out[s] = dec[d]
    return out


def _turns(cmd_vx, cmd_wz):
    """Forward commands, their radii (m, inf = straight), and which are full lock."""
    vx, wz = np.asarray(cmd_vx, dtype=float), np.asarray(cmd_wz, dtype=float)
    forward = vx >= MIN_FORWARD
    turning = forward & (np.abs(wz) > STRAIGHT_K * np.abs(vx))
    radius = np.full(len(vx), np.inf)
    radius[turning] = vx[turning] / np.abs(wz[turning])
    return vx, wz, forward, turning, radius, turning & (radius < FULL_SPLIT)


def curvature_at(scan_t, odom_t, odom_vx, odom_wz, min_speed=MIN_SPEED_K):
    """
    Return the car's curvature (1/m, + = left) at each scan, as the Driver had it then.

    Yaw rate / speed of the last odometry at or before the scan (features.with_curvature);
    while slower than min_speed the last value stays (Driver.on_odom: stopped, the
    steering stays where it was); 0 before the first one.
    """
    k, ks = 0.0, np.zeros(len(odom_t))
    for i, (v, w) in enumerate(zip(odom_vx, odom_wz)):
        if abs(v) > min_speed:
            k = w / v
        ks[i] = k
    last = np.searchsorted(np.asarray(odom_t), np.asarray(scan_t), side='right') - 1
    return np.where(last >= 0, ks[np.maximum(last, 0)] if len(ks) else 0.0, 0.0)


def command_stats(cmd_vx, cmd_wz):
    """
    Return (speed, turn radius, full-lock radius) of a recording: medians (m/s, m, m).

    bc_node drives with the same values, so the network's left / right / full lock mean
    the same curves as in the recording. A radius is nan if that kind of turn never came.
    """
    vx, wz, forward, turning, radius, full = _turns(cmd_vx, cmd_wz)
    if not forward.any():
        return float('nan'), float('nan'), float('nan')
    normal = turning & ~full
    return (float(np.median(vx[forward])),
            float(np.median(radius[normal])) if normal.any() else float('nan'),
            float(np.median(radius[full])) if full.any() else float('nan'))


def full_lock_radii(cmd_vx, cmd_wz):
    """
    Return the full-lock radius (m) of each side: (right, left), medians; nan if never.

    Since the firmware of 2026-12-01 the sides differ (left 0.315 m, right 0.35 m
    commanded); command_stats' one median of both would hand bc_node a right full lock
    below what the firmware takes on that side.
    """
    vx, wz, forward, turning, radius, full = _turns(cmd_vx, cmd_wz)
    right, left = full & (wz < 0), full & (wz > 0)
    return (float(np.median(radius[right])) if right.any() else float('nan'),
            float(np.median(radius[left])) if left.any() else float('nan'))


def scene_moved(t, features, window=1.0, min_change=0.02, max_range=3.0):
    """
    Return, per scan, True if the lidar's view changed since the scan `window` s earlier.

    features: scan_features rows (0..1 per bin, x max_range = metres). The change is the
    75th percentile of |difference| over the bins (m); at least min_change counts as
    moved. The first `window` seconds have nothing to compare with and count as moved.
    On the stand the wheels turn and commands look like driving, but the room stays
    still (scan noise ~0.5 cm): those samples would teach the network nonsense. On the
    floor at 0.10 m/s the car moves 10 cm in a second and the walls ahead and at an
    angle move with it.
    """
    t = np.asarray(t, dtype=float)
    f = np.asarray(features, dtype=float) * max_range
    prev = np.searchsorted(t, t - window, side='right') - 1
    moved = np.ones(len(t), dtype=bool)
    ok = prev >= 0
    change = np.percentile(np.abs(f[ok] - f[prev[ok]]), 75, axis=1) if ok.any() else []
    moved[ok] = np.asarray(change) >= min_change
    return moved


def before_events(t, events, seconds):
    """Return a mask of the times t that lie less than `seconds` before any event time."""
    t = np.asarray(t, dtype=float)
    mask = np.zeros(len(t), dtype=bool)
    for e in events:
        mask |= (t <= e) & (t > e - seconds)
    return mask


def block_split(t, block=3.0, every=5, guard=0.5):
    """
    Return boolean masks (train, val) that split one recording by time.

    Neighbouring scans are almost identical, so a random split would put near
    copies of the training data into validation and report a score that is too
    good. Every `every`-th block of `block` seconds is validation instead, and
    training frames closer than `guard` seconds to a validation block are dropped.
    """
    t = np.asarray(t)
    pos = (t - t[0]) / block
    b = np.floor(pos).astype(int)
    frac = pos - b
    val = (b % every) == every - 1
    before = ((b + 1) % every == every - 1) & (frac > 1.0 - guard / block)
    after = ((b - 1) % every == every - 1) & (frac < guard / block)
    return ~val & ~before & ~after, val
