"""
Decide what to drive from one lidar scan. Pure numpy, no ROS (bc_node wraps it).

Two policies answer left / straight / right:
  model   the imitation network from bc_train
  center  hand-written baseline: keep the walls on both sides equally far, and
          when something is ahead, turn to the side with more room

A third one, corner (corner.py, Ray's corner technique), reads the scan itself and
also uses full lock (FULL_LEFT / FULL_RIGHT) and odometry.

Driver puts safety rules before every policy (first one that fires wins):
  too_close  a lidar point inside the car outline + stop_margin -> stop, latched
             (stays stopped until reset(): the phone's 重置 button, accepted only when
             the newest scan is fresh and clear; or bc_node is restarted). Points that
             scan_memory_node filled in (remembered, up to ~1.7 cm off) use memory_margin
             (default 0: only inside the outline itself): on 2026-11-12 a remembered
             point 2.5 cm from the side was drawn 2.0 cm away and latched the car on the
             stand.
             With predict (2026-11-26, Ray: "lock only when the computed car positions
             of the turn are sure to touch, not at some distance"), the margins apply to
             the closest the outline comes along the path the commands already sent will
             drive: horizon m (the car stops within ~2-3 cm), or the rest of the corner
             rule's turn (planned_turn), instead of to the outline where it is now. A wall
             0.5 cm beside a car driving along it does not stop it; a turn whose outer
             corner will reach the wall ahead stops it at once. On the field's 0.38 m
             corridor the island passed the turning car at a measured 1.6-1.9 cm and the
             2 cm stop latched three left turns that the 左滿舵 key then drove through.
  no_scan    no scan yet, or the newest is older than scan_timeout -> stop
  bad_scan   the scan does not start at 0 deg and cover 360 deg   -> stop
  no_odom    a policy that needs odometry has none newer than scan_timeout -> stop
  bad_heading  the odometry turns more than the wheels can (|wz| > SPIN_CURV |vx| +
             SPIN_WZ for SPIN_TIME: a wrong gyro zero, or the car turned by hand) -> stop
             until it ends. 12-05 field: a -0.086 rad/s gyro zero turned the standing
             car's heading 187 deg; the base now re-zeroes it within seconds (LOGBOOK 12-06).
base_node's CommandGate still applies afterwards (0.3 s timeout, speed limits).
"""
import math

import numpy as np

from .corner import DRIVEN, FULL_LEFT, FULL_RIGHT
from .features import (BIN_DEG, curvature_of, HALF_FOV_DEG, K_SCALE, LABELS, LABELS_3, LEFT,
                       MAX_RANGE, MIN_SPEED_K, N_BINS, N_INPUTS, N_INPUTS_K, RIGHT,
                       scan_features, STRAIGHT, with_curvature)
from .turn_predict import LASER_X, LONG_AGO, queued_of, remember, sent_keep, TurnPredictor

# Car outline seen from the lidar (m). R550_HARDWARE.md: rear axle to the front 0.24 m,
# to the back 0.031 m, width 0.18 m; urdf: lidar 0.13 m in front of the rear axle.
FRONT = 0.24 - 0.13
REAR = 0.031 + 0.13
HALF_WIDTH = 0.09

STOP = -1
OK = 'ok'
TOO_CLOSE = 'too_close'
NO_SCAN = 'no_scan'
BAD_SCAN = 'bad_scan'
NO_ODOM = 'no_odom'
BAD_HEADING = 'bad_heading'
# bad_heading: an Ackermann car turns at most |vx| / (tightest radius: full lock right
# 0.29 m = 3.4 1/m); more, for SPIN_TIME, is a heading not to be trusted. The same numbers
# as wro2026_lidar_n10p scan_memory (which drops its memory then).
SPIN_CURV = 4.0     # 1/m
SPIN_WZ = 0.02      # rad/s
SPIN_TIME = 0.5     # s


def outline_gap(ranges, angle_min, angle_increment):
    """
    Per beam: how far the point lies outside the car outline (m); inf = no return.

    A point is inside the outline grown by margin when its gap < margin (< 0 = inside
    the car itself). The outline grows by the same margin on every side (a rectangle).
    """
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    gap = np.full(len(r), np.inf)
    seen = np.isfinite(r)
    x, y = r[seen] * np.cos(a[seen]), r[seen] * np.sin(a[seen])
    gap[seen] = np.maximum.reduce([x - FRONT, -REAR - x, np.abs(y) - HALF_WIDTH])
    return gap


def inside_outline(ranges, angle_min, angle_increment, margin):
    """Return True if any lidar point lies inside the car outline grown by margin."""
    return bool((outline_gap(ranges, angle_min, angle_increment) < margin).any())


# lidar directions (deg, 0 = ahead, + = left) as words for the phone page
SIDES = ['前', '左前', '左', '左後', '後', '右後', '右', '右前']


def side_word(deg):
    """Name the direction deg (0 ahead, + left) with one of eight words."""
    return SIDES[int(math.floor(((deg + 22.5) % 360.0) / 45.0)) % 8]


def point_text(point):
    """'右後 離車身 2.5 cm（記憶的點）' for a point (deg, gap m, remembered)."""
    deg, gap, remembered = point
    where = '車身內' if gap < 0 else '離車身 %.1f cm' % (100.0 * gap)
    return '%s %s%s' % (side_word(deg), where, '（記憶的點）' if remembered else '')


def path_text(point):
    """'左前的牆（記憶的點）' for a point the predicted path touches (deg, gap m, remembered)."""
    deg, _, remembered = point
    return '%s的牆%s' % (side_word(deg), '（記憶的點）' if remembered else '')


class BodyCheck:
    """
    Self-check: lidar beams that see the car itself (2026-12-01, FIELD_REVIEW item 4).

    On the 11-28 field the car was carried in, a cable at the back right moved a little,
    and beam 221.25 deg (outside the mask) now and then returned 0.11 m, inside the car.
    The memory kept those points (30 s), the first run said "the corner does not fit" and
    every 重置 was refused ("右後 車身內（記憶的點）"), and it took a while to see why.

    Only measured returns (not remembered points) deeper than `depth` inside the car
    outline (policy.outline_gap) count, on a beam that is one of at most `max_width`
    neighbours inside the car on that scan with no point just outside the car (within
    `touching` m) on the `near_beams` beams either side (narrow and alone: a cable or
    a part, not a wall the car stands or scrapes against). A beam fails when such
    returns
      - come on at least `share` of the first `start_scans` scans (the car stands at the
        start: something there all the time), or
      - come at the same range (within `same` m) at two places `apart` m or more of
        driving apart: it moves with the car, so it is part of the car, not a wall
        or a hand.
    The 36 recorded runs of 11-20..11-28, whole (replayed 2026-12-01): failed on the
    cable of 11-28 18:18 (221.25 and 184.50 deg, at 106 and 148 s) and on 11-20 19:25
    (324 deg, 0.10 m, at 87 s; parts of the car were seen as obstacles that day); none
    at the start. Without the narrow / alone rule also two runs where the car scraped
    along a wall while driven by hand (11-26 20:55, 11-28 19:30: up to 16 beams in a
    row, 0-19 mm in, the wall at the same range all along). Such a point already
    latches too_close when the car would move; this says why.

    failed: {beam index: (deg 0-360 counter-clockwise from ahead as the lidar mask is
    written, range m)}; started: the start scans are done.
    """

    def __init__(self, start_scans=20, share=0.5, depth=0.005, apart=0.3, same=0.015,
                 max_width=3, near_beams=6, touching=0.03):
        """Set the limits (scans, share, m, beams); see the class docstring."""
        self.max_width = max_width
        self.near_beams = near_beams
        self.touching = touching
        self.start_scans = start_scans
        self.share = share
        self.depth = depth
        self.apart = apart
        self.same = same
        self.seen = 0
        self.count = None                # per beam: start scans with a return inside
        self.sightings = {}              # beam -> [(driven m, range m)] inside the car
        self.failed = {}
        self.started = False

    def on_scan(self, ranges, angle_min, angle_increment, remembered=None, odo=None):
        """
        Take one scan; return the beams that failed on it (a dict like failed, may be {}).

        remembered: mask of filled-in beams (not used); odo: metres driven (odometry).
        """
        r = np.asarray(ranges, dtype=float)
        gap = outline_gap(r, angle_min, angle_increment)
        inside = gap < -self.depth
        if remembered is not None and len(remembered) == len(r):
            inside &= ~np.asarray(remembered, dtype=bool)
        new = {}

        def mark(i):
            if i not in self.failed:
                new[i] = self.failed[i] = (
                    math.degrees(angle_min + angle_increment * i) % 360.0, float(r[i]))
        # narrow things only: a wall the car scrapes along fills many beams in a row ...
        idx = np.nonzero(inside)[0]
        groups = np.split(idx, np.nonzero(np.diff(idx) > 1)[0] + 1) if len(idx) else []
        narrow = [int(i) for g in groups if len(g) <= self.max_width for i in g]
        # ... and alone: such a wall has points just outside the car on the beams next to
        # it; a cable or a part does not
        near = (gap > -self.depth) & (gap < self.touching)
        n = len(r)
        part = np.zeros(n, dtype=bool)
        part[[i for i in narrow if not any(
            near[(i + d) % n] for d in range(-self.near_beams, self.near_beams + 1) if d)]] = True
        if not self.started:
            if self.count is None or len(self.count) != n:
                self.count, self.seen = np.zeros(n, int), 0
            self.count += part
            self.seen += 1
            if self.seen >= self.start_scans:
                self.started = True
                for i in np.nonzero(self.count >= self.share * self.seen)[0]:
                    mark(int(i))
        if odo is not None:
            for i in np.nonzero(part)[0]:
                i = int(i)
                seen = self.sightings.setdefault(i, [])
                if any(abs(odo - o) >= self.apart and abs(r[i] - x) <= self.same
                       for o, x in seen):
                    mark(i)
                if not seen or abs(odo - seen[-1][0]) > 0.02:
                    seen.append((odo, float(r[i])))
                    del seen[:-50]
        return new

    def text(self):
        """One line for the phone ('' when nothing failed)."""
        if not self.failed:
            return ''
        beams = sorted(self.failed)
        runs = np.split(np.array(beams), np.nonzero(np.diff(beams) > 1)[0] + 1)
        parts = []
        for run in runs:
            a, b = self.failed[run[0]][0], self.failed[run[-1]][0]
            near = min(self.failed[i][1] for i in run)
            span = '%.2f°' % a if run[0] == run[-1] else '%.2f～%.2f°' % (a, b)
            parts.append('%s %s（%.2f m）' % (side_word((a + b) / 2.0), span, near))
        return ('自我檢查沒過：%s 有光達點在車身內，線或零件可能擋到光達。按「停止」，'
                '重量遮罩（lidar_snap.py mask 30）再開始' % '、'.join(parts))


REASON_TEXT = {'no_scan': '沒有光達資料，停', 'bad_scan': '光達資料格式不對，停',
               'no_odom': '沒有里程計（EKF），停',
               'bad_heading': '航向異常：輪子沒轉、航向卻在轉（陀螺儀零點？車被轉動？），停。'
                              '車子靜置幾秒會自動歸零；一直不好就重開電源'}
CORNER_TEXT = {'follow': '保持中線', 'delay': '等著打滿', 'turn': '打滿轉彎',
               'settle': '轉完回正', 'done': '跑完了，停在起點',
               'blocked': '這個位置過不了彎，停：用按鍵倒車或把車放回走道中間',
               'rewait': '打滿太早會擦到島：先回正往前，空間夠再打滿',
               'hold': '這個彎剩下的部分過不去，停：用按鍵開過去或倒車',
               'network': '網路駕駛中（起跑和第一個彎由規則開）'}


DIRECTION_TEXT = {'ccw': '彎道往左（逆時針）', 'cw': '彎道往右（順時針）',
                  'auto': '方向還沒判斷（到第一個彎才知道）'}


# corner policy states in which the car stands still (corner.py BLOCKED / HOLD, laps done)
STANDING_STATES = ('blocked', 'hold', 'done')


def stop_kind(reason, policy_state=None):
    """
    Why the program keeps the car standing, as one short code ('' while it drives).

    For the phone page (bc/stop, 2026-11-27, FIELD_REVIEW A7): too_close / no_scan /
    bad_scan / no_odom / bad_heading (the driver), blocked / hold / done (the corner
    policy).
    """
    if reason != OK:
        return reason
    return policy_state if policy_state in STANDING_STATES else ''


def state_text(reason, driver, policy_state=None, corners=0, direction=None):
    """
    One Traditional Chinese line for the phone page: what the car does and why.

    direction: corner policy only, 'ccw' / 'cw' / 'auto' (not decided yet).
    """
    if reason == TOO_CLOSE:
        # the phone page shows its 重置 button while this text contains 鎖住
        if getattr(driver, 'inside_car', None):      # driving away cannot help (2026-12-01)
            return ('鎖住停車：車身內有點（%s），線或零件可能擋到光達。按「停止」，重量遮罩'
                    '（lidar_snap.py mask 30）' % point_text(driver.inside_car))
        if getattr(driver, 'predicted', False):
            where = path_text(driver.close_point) if driver.close_point else ''
            now = ('現在往前開還會碰到：%s，先用按鍵開離' % path_text(driver.close_now)
                   if driver.close_now else '現在沒有碰到，可以按「重置」（之後會再算一次）')
            return '照現在的轉法開下去會碰到，鎖住停車：%s｜%s' % (where, now)
        where = point_text(driver.close_point) if driver.close_point else ''
        now = ('現在還有：%s，先用按鍵開離' % point_text(driver.close_now) if driver.close_now
               else '現在周圍淨空，可以按「重置」')
        return '太靠近，鎖住停車：%s｜%s' % (where, now)
    if reason != OK:
        return REASON_TEXT.get(reason, reason)
    if policy_state == 'network':         # rule_start: the rule stopped counting corners
        text = CORNER_TEXT['network']
    else:
        text = ('%s，過了 %d 個彎' % (CORNER_TEXT.get(policy_state, policy_state), corners)
                if policy_state else '正常')
    if direction:
        text += '｜%s' % DIRECTION_TEXT.get(direction, direction)
    if driver.nearest:
        text += '｜最近：%s' % point_text(driver.nearest)
    return text


def bins_between(lo_deg, hi_deg):
    """Return the slice of feature bins from lo_deg to hi_deg (0 = front, + = left)."""
    return slice(int(round((lo_deg + HALF_FOV_DEG) / BIN_DEG)),
                 int(round((hi_deg + HALF_FOV_DEG) / BIN_DEG)))


FRONT_BINS = bins_between(-15.0, 15.0)
LEFT_BINS = bins_between(30.0, 90.0)
RIGHT_BINS = bins_between(-90.0, -30.0)


def center_rule(x, front_dist=0.5, side_margin=0.05):
    """Return the baseline's label for each row of features x (see the module docstring)."""
    d = np.atleast_2d(x) * MAX_RANGE
    front = d[:, FRONT_BINS].min(axis=1)
    left = d[:, LEFT_BINS].min(axis=1)
    right = d[:, RIGHT_BINS].min(axis=1)
    blocked = front < front_dist
    margin = np.where(blocked, 0.0, side_margin)    # blocked: any difference decides
    out = np.full(len(d), STRAIGHT)
    out[left > right + margin] = LEFT
    out[right > left + margin] = RIGHT
    return out


def center_policy(front_dist=0.5, side_margin=0.05):
    """Return decide(features) -> (label, None) for the baseline."""
    def decide(x):
        return int(center_rule(x, front_dist, side_margin)[0]), None
    return decide


def model_policy(model):
    """
    Return decide(features) -> (label, probabilities) for a trained network.

    decide.unseen tells the Driver which inputs the network takes: True for networks
    trained with the unseen half (N_INPUTS, 2026-11-29 on), False for older ones (N_BINS);
    decide.curvature: True for networks with the curvature input too (N_INPUTS_K,
    2026-12-04), which the Driver then appends (features.with_curvature).
    """
    def decide(x):
        p = model.predict_proba(x)[0]
        return int(p.argmax()), p
    w = getattr(model, 'w', None)
    n_in = None if w is None else w[0].shape[0]
    decide.unseen = n_in in (N_INPUTS, N_INPUTS_K)
    decide.curvature = n_in == N_INPUTS_K
    return decide


def check_model(model, meta):
    """
    Raise ValueError if the network was trained on other inputs than features.py makes.

    Labels: the 5 of features.LABELS (with full lock, 2026-11-25) or the first 3 (older
    models, never full lock); the numbers are the same, so both drive the same way. A
    network with the curvature input was trained with curvature / k_scale: it must be
    features.K_SCALE (until 2026-12-06 not checked; code review).
    """
    expected = {'half_fov_deg': HALF_FOV_DEG, 'bin_deg': BIN_DEG, 'max_range': MAX_RANGE}
    if model.w[0].shape[0] == N_INPUTS_K:
        expected['k_scale'] = K_SCALE
    wrong = [k for k, v in expected.items() if meta.get(k) != v]
    labels = meta.get('labels')
    if labels not in (list(LABELS), list(LABELS_3)):
        wrong.append('labels')
    elif (model.w[0].shape[0] not in (N_BINS, N_INPUTS, N_INPUTS_K)
          or model.w[-1].shape[1] != len(labels)):
        wrong.append('layer sizes')
    if wrong:
        raise ValueError('model does not match features.py (%s); train it again with bc_train'
                         % ', '.join(wrong))


class Driver:
    """Safety rules + policy -> (vx, wz). Times are seconds from one monotonic clock."""

    def __init__(self, decide, speed, turn_radius, stop_margin=0.04, scan_timeout=0.3,
                 full_turn_radius=None, memory_margin=0.0, predict=False, horizon=0.05,
                 driven=None, full_turn_radius_left=None, straight_trim=None,
                 trim_gain=5.0, trim_limit=0.3, trim_executed=False, steer_dead=0.27,
                 steer_rate=13.0):
        """
        Set the speed (m/s), the commanded turn radii (m) and the stop rules.

        straight_trim (2026-12-04): None = straight is sent as wz 0, which drives a slight
        left curve (the front wheels stand about 1 deg left: +0.11..+0.16 1/m on three
        field days, LOGBOOK 11-28). A number = straight is sent as that curvature (1/m;
        corner.straight_trim_start, -0.09, from the measured table), and the trim learns
        on the way, so it holds however the servo's centre moves (the 2-D field started
        from 0 found the table's value). Each metre driven on straight moves it by
        trim_gain x the measured curvature (yaw rate / speed), within +-trim_limit: per
        metre, not per message (the car's EKF runs at 30 Hz, the 2-D field's at 10 Hz).
        It learns only once the steering is back from what it drove before (steer_dead +
        |curvature then| / steer_rate + 0.1 s; until 2026-12-04 a fixed 0.5 s, short of
        the 0.53-0.60 s from right full lock), never from a curvature above 0.5 1/m, and
        with trim_executed only while the car really drives this straight (on_executed:
        the command base_node executed matches it); without that it also learnt from
        Ray's keys and from dry runs (code review 2026-12-04). driven[STRAIGHT] is 0.

        full_turn_radius: commanded radius of FULL_RIGHT, and of FULL_LEFT unless
        full_turn_radius_left is given (default: turn_radius). The firmware of 2026-12-01
        lets left turns go down to 0.315 m, right turns 0.35 m (floor: 0.362 / 0.292 m).

        memory_margin: stop margin for remembered points (on_scan's remembered mask).

        predict: apply the margins along the path ahead (see the module docstring), with
        the measured steering (turn_predict.TurnPredictor at this speed) and driven, the
        curvature (1/m) the car drives for each label (default corner.DRIVEN, measured);
        horizon: how far that path goes when no turn is in progress (m).
        """
        full_turn_radius = full_turn_radius or turn_radius
        full_turn_radius_left = full_turn_radius_left or full_turn_radius
        if (speed <= 0 or turn_radius <= 0 or full_turn_radius <= 0
                or full_turn_radius_left <= 0 or stop_margin < 0
                or memory_margin < 0 or scan_timeout <= 0):
            raise ValueError('speed, turn radii, scan_timeout must be > 0, margins >= 0')
        self.memory_margin = memory_margin
        self.close_point = None     # (deg, gap m, remembered) that latched too_close
        self.close_now = None       # same, the closest point inside the margins now (or None)
        self.nearest = None         # (deg, gap m, remembered) closest point of the last scan
        self.inside_car = None      # same, the deepest point inside the car outline itself
        self.decide = decide
        self.speed = speed
        self.wz = speed / turn_radius
        self.full_wz = speed / full_turn_radius
        self.full_wz_left = speed / full_turn_radius_left
        self.stop_margin = stop_margin
        self.scan_timeout = scan_timeout
        # odometry: the policy's own (corner rule), the curvature input, the straight trim
        # and the predicted stop all need it; without it the car stops (NO_ODOM). Until
        # 2026-12-04 only a policy with on_odom subscribed (code review).
        self.needs_odom = (hasattr(decide, 'on_odom') or getattr(decide, 'curvature', False)
                           or straight_trim is not None or predict)
        self.odom_time = None
        self.scan_time = None
        self.label, self.probs = STOP, None
        self.reason = NO_SCAN
        self.latched = False
        self.driven = dict(DRIVEN if driven is None else driven)
        # STOP sends wz 0: the servo centres and the car would drive the untrimmed straight
        # (the measured drift). Until 2026-12-05 STOP was left out of the commands sent, so
        # after a stop the path still followed the command before it (code review).
        self.k_zero = self.driven[STRAIGHT] if straight_trim is None else DRIVEN[STRAIGHT]
        self.driven[STOP] = self.k_zero
        self.trim = straight_trim      # commanded curvature of straight (1/m), or None
        if straight_trim is not None:
            self.driven[STRAIGHT] = 0.0
        self.trim_gain, self.trim_limit = trim_gain, trim_limit
        self.trim_executed = trim_executed
        self.steer_dead, self.steer_rate = steer_dead, steer_rate
        self.straight_since = None     # time straight began to be driven (trim learning)
        self.straight_hold = 0.0       # how long to wait from then (s)
        self.trim_odo = None           # driven distance at the last trim sample
        self.executed = None           # (time, vx, wz) base_node last executed
        self.stop_since = None         # time the car began to stand with wz 0 sent
        # the same driven full-lock curvatures as the corner rule's predictor
        self.predictor = (TurnPredictor(self.driven[FULL_LEFT], self.driven[FULL_RIGHT],
                                        speed=speed) if predict else None)
        self.horizon = horizon
        self.odo = 0.0              # driven distance (m, odometry)
        self.xy = None
        self.k_now = 0.0            # curvature the car drives (1/m, odometry twist)
        self.sent = []              # (driven distance, label) of the recent commands
        self.predicted = False      # close_point came from the path ahead
        self.spin_since = None      # time the odometry began to turn more than the wheels can
        self.heading_bad = False    # ... for SPIN_TIME: stop (BAD_HEADING)

    def on_odom(self, t, x, y, yaw, vx=None, wz=None):
        """
        Pass odometry to a policy that uses it (corner); others ignore it.

        vx, wz: the odometry's twist (m/s, rad/s), if known. A message with a value that
        is not finite is ignored (a NaN yaw rate made the trim NaN, sent as full left lock
        by the phone's clamp, and blinded the predicted stop; code review 2026-12-04): no
        fresh odometry, so the car stops after scan_timeout if they go on.
        """
        if not all(math.isfinite(v) for v in (x, y, yaw) + tuple(
                v for v in (vx, wz) if v is not None)):
            return
        self.odom_time = t
        self._check_heading(t, vx, wz)
        if self.xy is not None:
            self.odo += math.hypot(x - self.xy[0], y - self.xy[1])
        self.xy = (x, y)
        self.k_now = curvature_of(vx, wz, self.k_now)
        self._centre_while_stopped(t, vx)
        self._learn_trim(t, vx, wz)
        if hasattr(self.decide, 'on_odom'):
            self.decide.on_odom(x, y, yaw, vx, wz)

    def _check_heading(self, t, vx, wz):
        """Set heading_bad: the odometry turned more than the wheels can for SPIN_TIME."""
        if vx is None or wz is None or abs(wz) <= SPIN_CURV * abs(vx) + SPIN_WZ:
            self.spin_since = None
            self.heading_bad = False
            return
        if self.spin_since is None:
            self.spin_since = t
        self.heading_bad = t - self.spin_since >= SPIN_TIME

    def _centre_while_stopped(self, t, vx):
        """
        Centre the steering of a car standing with wz 0 sent (STOP, or base_node running 0).

        After the steering's dead time and the servo's way back (steer_dead + |k_now -
        k_zero| / steer_rate s) the curvature now is the centred one, and the commands sent
        before the STOP act no more. The odometry cannot tell: a standing car's yaw rate /
        speed stays at its last value (curvature_of), and the commands' ages are distances
        driven, which do not grow while standing. Until 2026-12-05 a path after 重置 still
        started on the curvature and the command from before the stop (code review).
        """
        zero_sent = bool(self.sent) and self.sent[-1][1] == STOP
        zero_run = (self.executed is not None and t - self.executed[0] <= 0.2
                    and self.executed[1] == 0.0 and self.executed[2] == 0.0)
        if vx is None or abs(vx) > MIN_SPEED_K or not (zero_sent or zero_run):
            self.stop_since = None
            return
        if self.stop_since is None:
            self.stop_since = t
        if t - self.stop_since >= (self.steer_dead
                                   + abs(self.k_now - self.k_zero) / self.steer_rate):
            self.k_now = self.k_zero
            if zero_sent:
                self.sent[:] = [(self.odo - LONG_AGO, STOP)]     # acting, nothing before it

    def on_executed(self, t, vx, wz):
        """Take the command base_node executed (/cmd_vel_out): trim_executed learns from it."""
        self.executed = (t, vx, wz)

    def _driving_straight(self, t):
        """Return True if the car drives this Driver's straight command right now."""
        if self.label != STRAIGHT or self.latched:
            return False
        if not self.trim_executed:
            return True
        if self.executed is None or t - self.executed[0] > 0.2:
            return False
        _, vx, wz = self.executed
        return vx > 0.05 and abs(wz / vx - self.trim) <= 0.03    # wz is sent in 0.001 rad/s

    def _learn_trim(self, t, vx, wz):
        """Move the straight trim by the curvature straight still drives (straight_trim)."""
        if self.trim is None:
            return
        if not self._driving_straight(t):
            self.straight_since = self.trim_odo = None
            return
        if self.straight_since is None:
            self.straight_since = t
            self.straight_hold = (self.steer_dead + abs(self.k_now) / self.steer_rate + 0.1)
            return
        if (t - self.straight_since < self.straight_hold or vx is None or wz is None
                or vx <= 0.05 or abs(wz / vx) > 0.5):
            self.trim_odo = self.odo
            return
        if self.trim_odo is not None:
            step = self.trim_gain * (wz / vx) * (self.odo - self.trim_odo)
            self.trim = min(max(self.trim - step, -self.trim_limit), self.trim_limit)
        self.trim_odo = self.odo

    def path_gap(self, r, angle_min, angle_increment):
        """
        Return each beam's smallest gap to the outline along the path ahead (m; inf: none).

        The path the commands already sent drive (TurnPredictor.drive_on): at least
        horizon m, and while the policy turns a corner (planned_turn() -> (sign, heading
        still to turn, rad)) the rest of that turn: the policy's own predicted turn
        (turn_path(), the corner rule's), so the stop and the turn decision agree on the
        path (2026-12-02); a policy without one: drive_on to the end of the turn. Last
        command STOP (not driving, also while latched): where it is now. A path that is
        not finite (bad odometry) falls back to where it is now.
        """
        a = angle_min + angle_increment * np.arange(len(r))
        ok = np.isfinite(r)
        rr = np.where(ok, r, 0.0)
        px = np.where(ok, rr * np.cos(a) + LASER_X, np.nan)
        py = np.where(ok, rr * np.sin(a), np.nan)
        if not self.sent or self.sent[-1][1] == STOP:
            return self.predictor.gaps(px, py, np.zeros((1, 3)))
        queued = queued_of(self.sent, self.odo, self.driven)     # STOP: wz 0, centred
        plan = getattr(self.decide, 'planned_turn', lambda: None)()
        sign, sweep = plan if plan else (0.0, None)
        poses = None
        if plan:
            turn_path = getattr(self.decide, 'turn_path', None)
            poses = turn_path() if turn_path is not None else None
        if poses is None or len(poses) < 2:
            poses = self.predictor.drive_on(self.k_now, queued=queued, length=self.horizon,
                                            sign=sign, sweep=sweep)
        if not np.all(np.isfinite(poses)):
            poses = np.zeros((1, 3))
        return self.predictor.gaps(px, py, poses)

    def _sent(self, label):
        """Remember the command for path_gap: those still on their way and the one before."""
        remember(self.sent, self.odo, label, sent_keep(self.speed, self.steer_dead))

    def _odom_stale(self, t):
        """Return True if odometry is needed and none came within scan_timeout (NO_ODOM)."""
        return self.needs_odom and (self.odom_time is None
                                    or t - self.odom_time > self.scan_timeout)

    def on_scan(self, t, ranges, angle_min, angle_increment, remembered=None, side=None):
        """
        Use one scan: check it, check the car outline, then ask the policy.

        remembered: optional bool per beam, True = filled in by scan_memory_node. side:
        optional bool per beam, True = filled with the camera's side points (only gaps;
        they read the wall ~4 cm short): the stop leaves them out, the policy gets them
        (with the mask, if it takes one: the corner rule keeps them out of its room checks
        but sees the wall whole). Until 2026-12-05 those points were not stored at all.
        """
        full = np.asarray(ranges, dtype=np.float32)
        side = (None if side is None or len(side) != len(full)
                else np.asarray(side, dtype=bool))
        r = full if side is None else np.where(side, np.float32(np.inf), full)
        self.scan_time = t
        self.label, self.probs = STOP, None
        if (len(r) == 0 or abs(angle_min) > 1e-3
                or abs(angle_increment * len(r) - 2.0 * math.pi) > 1e-3):
            self.reason = BAD_SCAN
            return
        gap = outline_gap(r, angle_min, angle_increment)
        mem = (np.zeros(len(r), dtype=bool) if remembered is None
               else np.asarray(remembered, dtype=bool))
        k = int(np.argmin(gap))
        self.nearest = (None if not np.isfinite(gap[k]) else
                        (math.degrees(angle_min + angle_increment * k), float(gap[k]),
                         bool(mem[k])))
        # a point inside the car itself: a cable or part in the lidar's plane, or the
        # memory of one (11-28: 重置 refused, "右後 車身內（記憶的點）")
        self.inside_car = self.nearest if self.nearest and self.nearest[1] < 0.0 else None
        if self.heading_bad and not self.latched:
            # the heading cannot be trusted: no decision, no path (bad_heading)
            self.label, self.probs = STOP, None
            self._sent(STOP)
            self.reason = BAD_HEADING
            return
        if self.predictor is not None and not self.latched:
            if self._odom_stale(t):
                self.reason = NO_ODOM
                return
            # the policy first: its own correction (corner: rewait) is part of the path
            self._decide(full, angle_min, angle_increment, side)
        if self.predictor is not None:
            gap = self.path_gap(r, angle_min, angle_increment)
        hit = np.nonzero(gap < np.where(mem, self.memory_margin, self.stop_margin))[0]
        self.close_now = None
        if len(hit):
            k = int(hit[np.argmin(gap[hit])])
            self.close_now = (math.degrees(angle_min + angle_increment * k), float(gap[k]),
                              bool(mem[k]))
        if not self.latched and self.close_now:
            self.close_point = self.close_now
            self.predicted = self.predictor is not None
            self.latched = True
        if self.latched:
            self.label, self.probs = STOP, None
            self._sent(STOP)            # stopped: the steering goes straight (wz 0)
            self.reason = TOO_CLOSE
            return
        if self.predictor is not None:
            self.reason = OK            # decided above
            return
        if self._odom_stale(t):
            self.reason = NO_ODOM
            return
        self._decide(full, angle_min, angle_increment, side)
        self.reason = OK

    def _decide(self, r, angle_min, angle_increment, side=None):
        """Ask the policy; remember the command for path_gap."""
        if getattr(self.decide, 'takes_side', False):
            self.label, self.probs = self.decide(r, angle_min, angle_increment, side)
        elif getattr(self.decide, 'takes_ranges', False):
            self.label, self.probs = self.decide(r, angle_min, angle_increment)
        else:
            x = scan_features(r, unseen=getattr(self.decide, 'unseen', False))
            if getattr(self.decide, 'curvature', False):
                x = with_curvature(x, self.k_now)       # the car's curvature now
            self.label, self.probs = self.decide(x)
        self._sent(self.label)

    def reset(self, t):
        """
        Unlatch too_close (the phone's 重置); return (done, why in Chinese).

        Done only when the newest scan is fresh (scan_timeout) and has no point inside the
        margins; then the car waits for the next scan before it may drive again, and still
        only while the phone's 自動 button is held.
        """
        if not self.latched:
            return False, '沒有鎖住'
        if (self.scan_time is None or t - self.scan_time > self.scan_timeout
                or self.reason != TOO_CLOSE):
            return False, '沒有新的光達資料'
        if self.close_now:
            if self.inside_car:
                return False, ('還太靠近：%s。車身內有點，線或零件可能擋到光達：按「停止」，'
                               '重量遮罩' % point_text(self.inside_car))
            return False, '還太靠近：%s' % point_text(self.close_now)
        self.latched = False
        self.close_point = None
        self._sent(STOP)                # stopped: the next scan's check starts from here
        self.scan_time = None           # drive again only after the next scan
        self.reason = NO_SCAN
        self.label, self.probs = STOP, None
        return True, '已解除鎖住'

    def command(self, t):
        """Return (vx, wz, decision, reason) to publish now; decision STOP means 0, 0."""
        if self.latched:
            reason = TOO_CLOSE
        elif self.heading_bad:
            reason = BAD_HEADING
        elif self.scan_time is None or t - self.scan_time > self.scan_timeout:
            reason = NO_SCAN
        elif self._odom_stale(t):
            reason = NO_ODOM
        else:
            reason = self.reason
        if reason != OK:
            return 0.0, 0.0, STOP, reason
        if self.label == STOP:              # the policy itself stops (corner: laps done)
            return 0.0, 0.0, STOP, OK
        straight = 0.0 if self.trim is None else self.speed * self.trim
        wz = {LEFT: self.wz, STRAIGHT: straight, RIGHT: -self.wz,
              FULL_LEFT: self.full_wz_left, FULL_RIGHT: -self.full_wz}[self.label]
        return self.speed, wz, self.label, OK
