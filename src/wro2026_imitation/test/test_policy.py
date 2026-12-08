"""Safety rules in front of the policies, and the keep-centred baseline (no ROS, no motors)."""
import math
import os
import re

import numpy as np
import pytest
from wro2026_imitation.features import (FULL_LEFT, K_SCALE, LABELS, LEFT, mirror, N_BINS,
                                        N_INPUTS, N_INPUTS_K, RIGHT, scan_features, STRAIGHT)
from wro2026_imitation.model import MLP
from wro2026_imitation.policy import (BAD_HEADING, BAD_SCAN, BodyCheck, center_rule,
                                      check_model, Driver,
                                      inside_outline, model_policy, NO_ODOM, NO_SCAN, OK,
                                      side_word, STANDING_STATES, state_text, STOP, stop_kind,
                                      TOO_CLOSE)
from wro2026_imitation.turn_predict import queued_of

BEAMS = 480
INC = 2.0 * math.pi / BEAMS


def scan():
    return np.full(BEAMS, np.inf, dtype=np.float32)


def put(deg, dist):
    r = scan()
    r[int(round((deg % 360.0) / 0.75)) % BEAMS] = dist
    return r


def corridor(left, right, front=np.inf):
    """Walls along the car `left` / `right` m from the lidar, and one across `front` m ahead."""
    a = np.arange(BEAMS) * INC
    s, c = np.sin(a), np.cos(a)
    with np.errstate(divide='ignore', invalid='ignore'):
        to_left = np.where(s > 1e-9, left / s, np.inf)
        to_right = np.where(s < -1e-9, -right / s, np.inf)
        ahead = np.where(c > 1e-9, front / c, np.inf)
    return np.minimum.reduce([to_left, to_right, ahead]).astype(np.float32)


def always(label):
    return lambda x: (label, None)


def never(x):
    raise AssertionError('the policy must not be asked')


@pytest.mark.parametrize('deg, dist, inside', [
    (0.0, 0.14, True), (0.0, 0.17, False),       # front: 0.11 m + 0.04 margin
    (90.0, 0.12, True), (90.0, 0.15, False),     # side: 0.09 m + 0.04 margin
    (-90.0, 0.12, True), (45.0, 0.17, True), (45.0, 0.25, False)])
def test_points_near_the_car_outline(deg, dist, inside):
    assert inside_outline(put(deg, dist), 0.0, INC, 0.04) == inside


def test_no_return_is_not_an_obstacle():
    assert not inside_outline(scan(), 0.0, INC, 0.04)


def test_lane_of_60_cm_is_not_too_close():
    assert not inside_outline(corridor(0.30, 0.30), 0.0, INC, 0.04)
    assert inside_outline(corridor(0.12, 0.48), 0.0, INC, 0.04)


@pytest.mark.parametrize('left, right, front, expected', [
    (0.30, 0.30, np.inf, STRAIGHT),
    (0.40, 0.20, np.inf, LEFT),         # right wall closer: move left
    (0.20, 0.40, np.inf, RIGHT),
    (0.32, 0.28, np.inf, STRAIGHT),     # within side_margin
    (np.inf, 0.30, 0.40, LEFT),         # wall ahead, open on the left (corner)
    (0.30, np.inf, 0.40, RIGHT)])
def test_center_rule(left, right, front, expected):
    assert center_rule(scan_features(corridor(left, right, front)))[0] == expected


def test_center_rule_is_mirror_symmetric():
    x = np.random.default_rng(7).random((500, N_BINS))
    m, swapped = mirror(x, center_rule(x))
    assert np.array_equal(center_rule(m), swapped)


def test_driver_stops_before_the_first_scan():
    assert Driver(always(LEFT), 0.1, 0.5).command(0.0) == (0.0, 0.0, STOP, NO_SCAN)


def test_driver_turns_with_the_recorded_radius():
    d = Driver(always(LEFT), 0.1, 0.5)
    d.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)
    vx, wz, label, reason = d.command(0.1)
    assert (label, reason) == (LEFT, OK)
    assert (vx, wz) == pytest.approx((0.1, 0.2))        # radius vx / wz = 0.5 m
    d.decide = always(RIGHT)
    d.on_scan(0.2, corridor(0.3, 0.3), 0.0, INC)
    assert d.command(0.25)[:3] == pytest.approx((0.1, -0.2, RIGHT))


def test_driver_stops_when_scans_stop():
    d = Driver(always(STRAIGHT), 0.1, 0.5, scan_timeout=0.3)
    d.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)
    assert d.command(0.29)[3] == OK
    assert d.command(0.31) == (0.0, 0.0, STOP, NO_SCAN)


def test_too_close_stops_for_good():
    d = Driver(always(STRAIGHT), 0.1, 0.5)
    d.on_scan(0.0, put(0.0, 0.13), 0.0, INC)
    assert d.command(0.05) == (0.0, 0.0, STOP, TOO_CLOSE)
    d.decide = never
    d.on_scan(0.1, corridor(0.3, 0.3), 0.0, INC)       # obstacle gone: still stopped
    assert d.command(0.15) == (0.0, 0.0, STOP, TOO_CLOSE)


def stand_scan():
    """
    Scan from the stand on 2026-11-12.

    A point 0.130 m away at 237.8 deg (rear right), 2.0 cm from the side, plus a wall
    1 m to the right.
    """
    r = corridor(np.inf, 1.0)
    r[int(round(237.75 / 0.75))] = 0.130
    return r


def test_remembered_point_near_the_side_does_not_latch():
    r = stand_scan()
    mem = np.zeros(BEAMS, dtype=bool)
    mem[int(round(237.75 / 0.75))] = True
    d = Driver(always(STRAIGHT), 0.1, 0.5, stop_margin=0.02)
    d.on_scan(0.0, r, 0.0, INC, remembered=mem)
    assert d.command(0.05)[3] == OK
    assert d.nearest[2] and 0.019 < d.nearest[1] < 0.021        # remembered, 2.0 cm away
    assert '右後' in state_text(OK, d) and '記憶' in state_text(OK, d)


def test_measured_point_near_the_side_latches_and_says_where():
    d = Driver(always(STRAIGHT), 0.1, 0.5, stop_margin=0.02)
    d.on_scan(0.0, stand_scan(), 0.0, INC)                       # same point, measured
    assert d.command(0.05) == (0.0, 0.0, STOP, TOO_CLOSE)
    text = state_text(TOO_CLOSE, d)
    assert '太靠近' in text and '右後' in text and '2.0 cm' in text and '記憶' not in text


def test_remembered_point_inside_the_car_latches():
    r = put(90.0, 0.085)                                         # inside the left side
    d = Driver(always(STRAIGHT), 0.1, 0.5, stop_margin=0.02)
    d.on_scan(0.0, r, 0.0, INC, remembered=np.isfinite(r))
    assert d.command(0.05)[3] == TOO_CLOSE
    assert '車身內' in state_text(TOO_CLOSE, d)


@pytest.mark.parametrize('deg, word', [(0, '前'), (20, '前'), (45, '左前'), (90, '左'),
                                       (135, '左後'), (180, '後'), (-170, '後'),
                                       (237.8, '右後'), (-90, '右'), (-40, '右前'),
                                       (350, '前')])
def test_side_words(deg, word):
    assert side_word(deg) == word


def test_state_text_for_the_other_reasons():
    d = Driver(always(STRAIGHT), 0.1, 0.5)
    assert '沒有光達' in state_text(NO_SCAN, d)
    assert state_text(OK, d) == '正常'
    assert state_text(OK, d, 'turn', 2).startswith('打滿轉彎，過了 2 個彎')
    assert '方向還沒判斷' in state_text(OK, d, 'follow', 0, 'auto')
    assert '彎道往右' in state_text(OK, d, 'follow', 1, 'cw')


def test_bad_scan_stops_until_a_good_one():
    d = Driver(always(STRAIGHT), 0.1, 0.5)
    d.on_scan(0.0, corridor(0.3, 0.3), -math.pi, INC)   # starts at the back
    assert d.command(0.05)[2:] == (STOP, BAD_SCAN)
    d.on_scan(0.1, corridor(0.3, 0.3)[:240], 0.0, INC)  # half a turn
    assert d.command(0.15)[3] == BAD_SCAN
    d.on_scan(0.2, corridor(0.3, 0.3), 0.0, INC)
    assert d.command(0.25)[3] == OK


def test_model_policy_returns_the_most_likely_label():
    model = MLP(N_INPUTS, seed=3)
    x = scan_features(corridor(0.3, 0.3))
    label, p = model_policy(model)(x)
    assert label == int(np.argmax(p)) and p.sum() == pytest.approx(1.0)


def test_check_model_refuses_other_inputs():
    good = {'half_fov_deg': 110.0, 'bin_deg': 5.0, 'max_range': 3.0,
            'labels': ['left', 'straight', 'right']}
    check_model(MLP(N_BINS), good)
    check_model(MLP(N_INPUTS), good)
    with pytest.raises(ValueError, match='max_range'):
        check_model(MLP(N_BINS), dict(good, max_range=5.0))
    with pytest.raises(ValueError, match='layer sizes'):
        check_model(MLP(N_BINS - 2), good)


def test_old_networks_get_the_old_inputs():
    """Models before 2026-11-29 take N_BINS inputs (no unseen half), newer ones N_INPUTS."""
    for n, unseen in ((N_BINS, False), (N_INPUTS, True)):
        decide = model_policy(MLP(n, n_out=5, seed=1))
        assert decide.unseen is unseen
        d = Driver(decide, 0.1, 0.5)
        d.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)
        assert d.command(0.05)[3] == OK          # no shape error either way


class Straight:
    """A policy that always says straight."""

    takes_ranges = True

    def __call__(self, r, a0, inc):
        return STRAIGHT, None


def drive_straight(d, t, x, n, dt, k, speed=0.1):
    """Feed n odometry messages, dt s apart, of a car on curvature k (1/m); return (t, x)."""
    for _ in range(n):
        t, x = t + dt, x + speed * dt
        d.on_odom(t, x, 0.0, 0.0, speed, speed * k)
    return t, x


def trimmed(**kw):
    """Return a Driver that has decided straight, with the straight trim from -0.09 1/m."""
    d = Driver(Straight(), 0.1, 0.75, straight_trim=-0.09, **kw)
    d.on_odom(0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
    d.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)
    return d


def test_the_straight_trim_learns_the_left_drift():
    """
    Straight is sent as the trim curvature, and the measured curvature moves it.

    The car drifts left (+0.13 1/m with wz 0, LOGBOOK 11-28): the trim goes right until
    the measured curvature is gone, and stays inside +-trim_limit.
    """
    d = trimmed()
    assert d.driven[STRAIGHT] == 0.0
    vx, wz, decision, _ = d.command(0.01)
    assert decision == STRAIGHT and wz == pytest.approx(0.1 * -0.09)
    t, x = drive_straight(d, 0.0, 0.0, 60, 1.0 / 30, 0.03)     # still 0.03 1/m left
    assert d.trim < -0.09
    drive_straight(d, t, x, 6000, 1.0 / 30, 0.4)
    assert d.trim == pytest.approx(-0.3)      # never past trim_limit
    plain = Driver(Straight(), 0.1, 0.5)
    plain.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)
    plain.on_odom(0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
    assert plain.command(0.01)[1] == 0.0 and plain.trim is None


def test_the_trim_learns_per_metre_not_per_message():
    """The car's EKF sends 30 Hz, the 2-D field 10 Hz: the same drive, the same trim."""
    fast, slow = trimmed(), trimmed()
    drive_straight(fast, 0.0, 0.0, 90, 1.0 / 30, 0.05)
    drive_straight(slow, 0.0, 0.0, 30, 1.0 / 10, 0.05)
    assert fast.trim < -0.09 and fast.trim == pytest.approx(slow.trim, abs=2e-3)


def test_the_trim_waits_until_the_steering_is_back():
    """After right full lock the servo needs dead + 3.43 / 13 s: those samples do not count."""
    d = trimmed()
    t, x = drive_straight(d, 0.0, 0.0, 1, 0.01, -3.43)          # straight sent, still right
    t, x = drive_straight(d, t, x, 18, 1.0 / 30, 0.03)          # 0.6 s
    assert d.trim == -0.09
    drive_straight(d, t, x, 30, 1.0 / 30, 0.03)
    assert d.trim < -0.09


def test_the_trim_learns_only_from_its_own_straight():
    """
    trim_executed: only while base_node executes this straight (bc_node: /cmd_vel_out).

    Until 2026-12-04 Ray's keys (the rule still deciding straight) and dry runs taught it:
    a full left key pulled it to -0.3 in 0.6 s (code review).
    """
    d = trimmed(trim_executed=True)
    t, x = drive_straight(d, 0.0, 0.0, 60, 1.0 / 30, 0.05)
    assert d.trim == -0.09                                      # nothing executed
    for _ in range(60):                                         # Ray's key: full left
        t, x = t + 1.0 / 30, x + 0.1 / 30
        d.on_executed(t, 0.1, 0.1 / 0.315)
        d.on_odom(t, x, 0.0, 0.0, 0.1, 0.1 * 3.17)
    assert d.trim == -0.09
    for _ in range(60):                                         # its own straight
        t, x = t + 1.0 / 30, x + 0.1 / 30
        d.on_executed(t, 0.1, 0.1 * d.trim)
        d.on_odom(t, x, 0.0, 0.0, 0.1, 0.005)
    assert d.trim < -0.09


@pytest.mark.parametrize('case', ['latched', 'left', 'reversing'])
def test_the_trim_does_not_learn_while_stopped_turning_or_reversing(case):
    """Latched, another label held, driving backwards: the drive that moves it does not."""
    d = trimmed()
    if case == 'latched':
        d.latched = True
    elif case == 'left':
        d.label = LEFT
    drive_straight(d, 0.0, 0.0, 60, 1.0 / 30, 0.05, speed=-0.1 if case == 'reversing' else 0.1)
    assert d.trim == -0.09
    control = trimmed()
    drive_straight(control, 0.0, 0.0, 60, 1.0 / 30, 0.05)
    assert control.trim < -0.09


def test_a_stopped_car_centres_its_steering_and_the_path_follows_it():
    """
    STOP sends wz 0: the servo centres; the commands before the stop act no more.

    Until 2026-12-05 STOP was left out of the commands sent and the curvature stayed the
    odometry's last one: a path after 重置 still turned with the full lock before the stop
    (code review 2026-12-04).
    """
    labels = iter([FULL_LEFT, STOP])

    def decide(x):
        return next(labels, STOP), None
    d = Driver(decide, 0.1, 0.5, stop_margin=0.0, predict=True)
    k_full = d.driven[FULL_LEFT]
    d.on_odom(0.0, 0.0, 0.0, 0.0, 0.1, 0.1 * k_full)          # at full left lock
    d.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)              # FULL_LEFT
    d.on_odom(0.1, 0.01, 0.0, 0.0, 0.0, 0.0)                  # stopped
    d.on_scan(0.1, corridor(0.3, 0.3), 0.0, INC)              # STOP
    hold = d.steer_dead + abs(k_full - d.k_zero) / d.steer_rate
    d.on_odom(0.11, 0.01, 0.0, 0.0, 0.0, 0.0)                 # standing with STOP sent
    d.on_odom(0.11 + 0.8 * hold, 0.01, 0.0, 0.0, 0.0, 0.0)
    assert d.k_now == pytest.approx(k_full)                   # not back yet
    d.on_odom(0.11 + 1.1 * hold, 0.01, 0.0, 0.0, 0.0, 0.0)
    assert d.k_now == d.k_zero == pytest.approx(0.13)         # centred: straight's drift
    poses = d.predictor.drive_on(d.k_now, queued=queued_of(d.sent, d.odo, d.driven),
                                 length=0.05)
    assert abs(poses[-1][2]) < math.radians(0.5)              # was 8 deg of left lock


def test_the_stop_leaves_the_cameras_side_points_out_but_the_policy_gets_them():
    """
    Side points (scan_memory_node intensity 3) from the camera read the wall ~4 cm short.

    They fill gaps so the corner rule sees the wall whole; the stop does not latch on them.
    """
    seen = []

    class Rule:
        takes_ranges = takes_side = True

        def __call__(self, r, a0, inc, side=None):
            seen.append((np.isfinite(r).sum(), None if side is None else int(side.sum())))
            return STRAIGHT, None
    r = put(0.0, 0.13)                                      # 2 cm in front of the bumper
    side = np.zeros(BEAMS, dtype=bool)
    side[0] = True
    d = Driver(Rule(), 0.1, 0.5)
    d.on_scan(0.0, r, 0.0, INC, [True] * BEAMS, side)
    assert d.command(0.05)[3] == OK and seen[-1] == (1, 1)  # the rule still got the point
    d.on_scan(0.1, r, 0.0, INC)                             # not a side point: latches
    assert d.command(0.15)[3] == TOO_CLOSE


def test_a_heading_turning_on_the_spot_stops_the_car_until_it_ends():
    """
    12-05 field: a -0.086 rad/s gyro zero turned the standing car's heading 187 deg.

    An Ackermann car cannot turn standing: after SPIN_TIME (0.5 s) the car stays put
    (bad_heading, with a phone text) and drives again once the base re-zeroed the gyro.
    """
    d = Driver(always(STRAIGHT), 0.1, 0.5, predict=True)
    r = corridor(0.2, 0.2)
    d.on_odom(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    d.on_scan(0.0, r, 0.0, INC)
    assert d.command(0.05)[3] == OK
    yaw = 0.0
    for i in range(1, 8):                                    # 0.1 s steps standing
        yaw -= 0.0086
        d.on_odom(0.1 * i, 0.0, 0.0, yaw, 0.0, -0.086)
        d.on_scan(0.1 * i, r, 0.0, INC)
    assert d.command(0.75) == (0.0, 0.0, STOP, BAD_HEADING)
    assert '航向異常' in state_text(BAD_HEADING, d) and stop_kind(BAD_HEADING) == BAD_HEADING
    d.on_odom(0.8, 0.0, 0.0, yaw, 0.0, 0.0)                 # re-zeroed
    d.on_scan(0.8, r, 0.0, INC)
    assert d.command(0.85)[3] == OK


def test_a_tight_turn_slowing_down_is_not_a_bad_heading():
    """Full lock right turns 3.4 x vx; slowing down, wheels and gyro differ a moment."""
    d = Driver(always(STRAIGHT), 0.1, 0.5)
    for i, (vx, wz) in enumerate([(0.1, 0.34), (0.03, 0.10), (0.008, 0.06), (0.0, 0.03),
                                  (0.0, 0.0)]):
        d.on_odom(0.05 * i, 0.0, 0.0, 0.0, vx, wz)
        assert not d.heading_bad
    d.on_odom(1.0, 0.0, 0.0, 0.0, 0.0, 0.3)                 # turned by hand ...
    d.on_odom(1.3, 0.0, 0.0, 0.0, 0.0, 0.3)
    assert not d.heading_bad                                 # ... not yet SPIN_TIME
    d.on_odom(1.6, 0.0, 0.0, 0.0, 0.0, 0.3)
    assert d.heading_bad


def test_odometry_that_is_not_finite_is_ignored():
    """A NaN yaw rate made the trim NaN (sent as full left lock) and hid every wall."""
    d = trimmed()
    t, x = drive_straight(d, 0.0, 0.0, 30, 1.0 / 30, 0.03)
    before, seen = d.trim, d.odom_time
    d.on_odom(t + 0.03, x, 0.0, 0.0, 0.1, float('nan'))
    assert d.trim == before and d.odom_time == seen and math.isfinite(d.k_now)


def test_odometry_is_needed_for_the_curvature_the_trim_and_the_predicted_stop():
    """Until 2026-12-04 only a policy with on_odom made bc_node subscribe (code review)."""
    def net(x):
        return STRAIGHT, None
    assert not Driver(net, 0.1, 0.5).needs_odom
    net.curvature = True
    assert Driver(net, 0.1, 0.5).needs_odom
    assert Driver(lambda x: (STRAIGHT, None), 0.1, 0.5, straight_trim=0.0).needs_odom
    assert Driver(lambda x: (STRAIGHT, None), 0.1, 0.5, predict=True).needs_odom


def test_a_curvature_network_gets_the_cars_curvature():
    """Networks with the curvature input (2026-12-04): the Driver appends Driver.k_now."""
    seen = []

    def decide(x):
        seen.append(np.array(x))
        return 1, None
    decide.unseen, decide.curvature = True, True
    d = Driver(decide, 0.1, 0.5)
    d.on_odom(0.0, 0.0, 0.0, 0.0, 0.1, 0.276)
    d.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)
    assert seen[-1].shape == (1, N_INPUTS_K)
    assert seen[-1][0, -1] == pytest.approx(2.76 / K_SCALE)
    m = model_policy(MLP(N_INPUTS_K, n_out=5, seed=1))
    assert m.curvature and m.unseen
    assert not model_policy(MLP(N_INPUTS, n_out=5, seed=1)).curvature
    meta = {'half_fov_deg': 110.0, 'bin_deg': 5.0, 'max_range': 3.0, 'labels': list(LABELS),
            'k_scale': K_SCALE}
    check_model(MLP(N_INPUTS_K, n_out=5), meta)
    for k_scale in (None, 2.0):          # trained with another curvature scale, or unknown
        with pytest.raises(ValueError, match='k_scale'):
            check_model(MLP(N_INPUTS_K, n_out=5), dict(meta, k_scale=k_scale))
    check_model(MLP(N_INPUTS, n_out=5), dict(meta, k_scale=None))   # no curvature input


def test_check_model_takes_full_lock_models_and_old_ones():
    """5 labels (2026-11-25, with full lock) or the first 3 (older models)."""
    five = {'half_fov_deg': 110.0, 'bin_deg': 5.0, 'max_range': 3.0,
            'labels': ['left', 'straight', 'right', 'full_left', 'full_right']}
    check_model(MLP(N_BINS, n_out=5), five)
    with pytest.raises(ValueError, match='layer sizes'):
        check_model(MLP(N_BINS, n_out=3), five)
    with pytest.raises(ValueError, match='labels'):
        check_model(MLP(N_BINS, n_out=2), dict(five, labels=['left', 'right']))


def test_network_full_lock_drives_the_full_lock_radius():
    class FullLeft:
        def predict_proba(self, x):
            return np.array([[0.0, 0.0, 0.0, 1.0, 0.0]])

    d = Driver(model_policy(FullLeft()), 0.1, 0.5, full_turn_radius=0.35)
    d.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)
    vx, wz, decision, reason = d.command(0.05)
    assert (decision, reason) == (FULL_LEFT, OK)
    assert (vx, wz) == pytest.approx((0.1, 0.1 / 0.35))


def test_left_full_lock_has_its_own_radius():
    """Firmware of 2026-12-01: left full lock down to 0.315 m, right still 0.35 m."""
    from wro2026_imitation.features import FULL_RIGHT
    for label, want in ((FULL_LEFT, 0.1 / 0.315), (FULL_RIGHT, -0.1 / 0.35)):
        d = Driver(lambda x, label=label: (label, None), 0.1, 0.5, full_turn_radius=0.35,
                   full_turn_radius_left=0.315)
        d.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)
        vx, wz, decision, reason = d.command(0.05)
        assert (decision, reason) == (label, OK)
        assert (vx, wz) == pytest.approx((0.1, want))


class _TurningLeft:
    """A policy in the middle of a left corner turn (planned_turn), with or without its path."""

    takes_ranges = True

    def __init__(self, path):
        self.path = path

    def __call__(self, ranges, angle_min, angle_increment):
        return FULL_LEFT, None

    def on_odom(self, x, y, yaw, vx=None, wz=None):
        pass

    def planned_turn(self):
        return 1.0, math.radians(80.0)


def test_predicted_stop_checks_the_policys_own_turn_path():
    """
    While turning, the stop checks the policy's predicted turn (turn_path), not its own.

    2026-12-02: the stop's own path counted an older full lock as acting, turned 2.7 cm
    early and latched a corner the rule had found 3.6 cm of room for. A point front-left
    that a full left lock sweeps through (base_link 0.30, 0.20 m) latches with the stop's
    own path; with the policy saying "straight on for 0.3 m" it does not.
    """
    r = put(math.degrees(math.atan2(0.20, 0.30 - 0.13)), math.hypot(0.30 - 0.13, 0.20))

    straight = _TurningLeft(None)
    s = np.linspace(0.0, 0.3, 16)
    straight.turn_path = lambda: np.column_stack([s, np.zeros_like(s), np.zeros_like(s)])
    own = _TurningLeft(None)                  # no turn_path: the stop's own left lock
    for policy, latched in ((straight, False), (own, True)):
        d = Driver(policy, 0.1, 0.5, stop_margin=0.0, predict=True)
        d.on_odom(0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
        d.on_scan(0.0, r, 0.0, INC)
        assert d.latched == latched


def test_reset_unlatches_only_when_the_newest_scan_is_clear():
    """The phone's 重置: refused while something is still too close or the scan is old."""
    d = Driver(always(STRAIGHT), 0.1, 0.5)
    assert d.reset(0.0) == (False, '沒有鎖住')
    d.on_scan(0.0, put(0.0, 0.13), 0.0, INC)                   # 2 cm in front: latched
    assert d.command(0.05)[3] == TOO_CLOSE
    done, why = d.reset(0.05)
    assert not done and '還太靠近' in why and '前' in why
    assert '鎖住' in state_text(TOO_CLOSE, d) and '現在還有' in state_text(TOO_CLOSE, d)
    d.on_scan(0.1, corridor(0.3, 0.3), 0.0, INC)               # driven away by hand
    assert d.command(0.15)[3] == TOO_CLOSE                      # still latched ...
    assert '可以按「重置」' in state_text(TOO_CLOSE, d)          # ... but the page may reset
    assert d.reset(0.5) == (False, '沒有新的光達資料')           # newest scan 0.4 s old
    assert d.reset(0.15) == (True, '已解除鎖住')
    assert d.command(0.16) == (0.0, 0.0, STOP, NO_SCAN)         # waits for the next scan
    d.on_scan(0.2, corridor(0.3, 0.3), 0.0, INC)
    assert d.command(0.25)[3] == OK
    d.on_scan(0.3, put(0.0, 0.13), 0.0, INC)                   # too close again: latched again
    assert d.command(0.35)[3] == TOO_CLOSE


def test_a_policy_stop_stops_the_car_with_reason_ok():
    """The corner rule's state done says STOP itself: the car stops, the phone says why."""
    d = Driver(always(STOP), 0.1, 0.5)
    d.on_scan(0.0, corridor(0.3, 0.3), 0.0, INC)
    assert d.command(0.05) == (0.0, 0.0, STOP, OK)
    assert state_text(OK, d, 'done', 12).startswith('跑完了，停在起點，過了 12 個彎')


class Turning:
    """A policy in the middle of a corner turn: full lock, heading still to turn."""

    def __init__(self, label, plan):
        self.label, self.plan = label, plan

    def __call__(self, x):
        return self.label, None

    def planned_turn(self):
        return self.plan


@pytest.mark.parametrize('gap, predict, latched', [
    (0.005, False, True),      # the outline + 2 cm rule (until 2026-11-26)
    (0.005, True, False),      # predicted: driving along a wall 0.5 cm away touches nothing
    (-0.002, True, True)])     # inside the outline: touching now
def test_predicted_stop_drives_along_a_wall_close_beside(gap, predict, latched):
    """Ray 2026-11-26: stop when the car will touch, not at some distance."""
    r = corridor(0.09 + gap, 0.3)
    d = Driver(always(STRAIGHT), 0.1, 0.5, stop_margin=0.0 if predict else 0.02,
               predict=predict)
    d.on_odom(0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
    d.on_scan(0.0, r, 0.0, INC)
    d.on_odom(0.1, 0.01, 0.0, 0.0, 0.1, 0.0)
    d.on_scan(0.1, r, 0.0, INC)                     # now with a command on its way
    assert (d.command(0.15)[3] == TOO_CLOSE) == latched


@pytest.mark.parametrize('front, latched', [(0.15, True), (0.20, False)])
def test_predicted_stop_looks_5_cm_ahead(front, latched):
    """Straight on: a wall 4 cm ahead of the bumper is within the 5 cm horizon, 9 cm is not."""
    r = corridor(0.3, 0.3, front)
    d = Driver(always(STRAIGHT), 0.1, 0.5, stop_margin=0.0, predict=True)
    d.on_odom(0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
    d.on_scan(0.0, r, 0.0, INC)
    d.on_odom(0.1, 0.01, 0.0, 0.0, 0.1, 0.0)
    d.on_scan(0.1, r, 0.0, INC)
    assert (d.command(0.15)[3] == TOO_CLOSE) == latched
    if latched:
        text = state_text(TOO_CLOSE, d)
        assert text.startswith('照現在的轉法開下去會碰到，鎖住停車：')


@pytest.mark.parametrize('front, latched', [(0.34, True), (0.43, False)])
def test_predicted_stop_follows_the_rest_of_the_turn(front, latched):
    """
    Full left lock (2.76 1/m), 80 deg still to turn: the outer front corner swings 0.511 m ahead.

    A wall 0.47 m ahead of the rear axle (0.23 m from the bumper) stops the car now; 0.56
    m does not. The outline rule saw neither. (Until 2026-12-05 this test drove the old
    left lock, 2.48 1/m, while the stop used 2.76: walls 0.50 / 0.60 m, 1.1 cm to spare.)
    """
    r = corridor(np.inf, np.inf, front)
    d = Driver(Turning(FULL_LEFT, (1.0, math.radians(80.0))), 0.1, 0.5, stop_margin=0.0,
               predict=True)
    k = d.driven[FULL_LEFT]                         # at full lock already
    d.on_odom(0.0, 0.0, 0.0, 0.0, 0.1, 0.1 * k)
    d.on_scan(0.0, r, 0.0, INC)
    d.on_odom(0.1, 0.0, 0.0, 0.0, 0.1, 0.1 * k)
    d.on_scan(0.1, r, 0.0, INC)
    assert (d.command(0.15)[3] == TOO_CLOSE) == latched
    assert d.nearest[1] > 0.2


def test_predicted_stop_while_the_policy_holds_the_car():
    """The policy says STOP (corner: blocked / done): only where the car is counts."""
    r = corridor(0.3, 0.3, 0.15)
    d = Driver(always(STOP), 0.1, 0.5, stop_margin=0.0, predict=True)
    d.on_odom(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    d.on_scan(0.0, r, 0.0, INC)
    d.on_odom(0.1, 0.0, 0.0, 0.0, 0.0, 0.0)
    d.on_scan(0.1, r, 0.0, INC)
    assert d.command(0.15) == (0.0, 0.0, STOP, OK)


@pytest.mark.parametrize('reason, state, kind', [
    (OK, 'follow', ''), (OK, 'turn', ''), (OK, 'rewait', ''), (OK, None, ''),
    (OK, 'blocked', 'blocked'), (OK, 'hold', 'hold'), (OK, 'done', 'done'),
    (TOO_CLOSE, 'turn', TOO_CLOSE), (NO_SCAN, None, NO_SCAN), (NO_ODOM, 'follow', NO_ODOM),
    (BAD_HEADING, 'follow', BAD_HEADING)])
def test_stop_kind(reason, state, kind):
    assert stop_kind(reason, state) == kind


def test_phone_page_names_every_stop_kind():
    """The drive page (wro2026_base_r550) has a banner title for every code bc/stop sends."""
    page = os.path.join(os.path.dirname(__file__), '..', '..', 'wro2026_base_r550',
                        'wro2026_base_r550', 'web_teleop_page.html')
    if not os.path.exists(page):
        pytest.skip('wro2026_base_r550 source not next to this package')
    stops = re.search(r'const STOPS = \{(.*?)\};', open(page, encoding='utf-8').read(), re.S)
    names = set(re.findall(r'(\w+): ', stops.group(1)))
    assert names == {TOO_CLOSE, NO_SCAN, BAD_SCAN, NO_ODOM, BAD_HEADING} | set(STANDING_STATES)


CABLE = int(round(221.25 / 0.75))       # the 11-28 beam: a cable at the back right, 0.11 m


def with_cable(base):
    r = base.copy()
    r[CABLE] = 0.11
    return r


def test_body_check_at_the_start():
    """2026-12-01: a cable in the lidar's plane on the first 20 scans (2 s, car standing)."""
    bc = BodyCheck()
    r = with_cable(corridor(0.3, 0.3))
    for _ in range(19):
        assert bc.on_scan(r, 0.0, INC) == {}
    assert list(bc.on_scan(r, 0.0, INC)) == [CABLE] and bc.started
    text = bc.text()
    assert '自我檢查沒過' in text and '右後 221.25°（0.11 m）' in text and 'mask 30' in text


def test_body_check_passes_a_clear_start_and_skips_remembered_points():
    bc = BodyCheck()
    mem = np.zeros(BEAMS, dtype=bool)
    mem[CABLE] = True                                     # filled in from memory: not counted
    for _ in range(20):
        bc.on_scan(with_cable(corridor(0.2, 0.2)), 0.0, INC, remembered=mem)
    assert bc.started and not bc.failed and bc.text() == ''


def test_body_check_a_return_now_and_then_that_moves_with_the_car():
    """11-28 18:18: the beam came only now and then (the memory kept it), with the car."""
    bc = BodyCheck()
    clear = corridor(0.3, 0.3)
    flagged = None
    for i in range(60):
        r = with_cable(clear) if i % 7 == 0 else clear
        if bc.on_scan(r, 0.0, INC, odo=0.01 * i) and flagged is None:
            flagged = i
    assert CABLE in bc.failed and flagged == 35            # 0.35 m after the first one


def test_body_check_ignores_a_wall_the_car_scrapes_along():
    """A wall touching the car's side shows points just outside the car next to it."""
    bc = BodyCheck()
    for i in range(60):
        r = scan()
        r[120] = 0.083                                    # 90 deg: 7 mm into the left side
        r[123] = 0.100                                    # 92.25 deg: 1 cm outside, the wall
        bc.on_scan(r, 0.0, INC, odo=0.02 * i)
    assert not bc.failed


def test_a_point_inside_the_car_says_re_measure_the_mask():
    """11-28: 重置 refused, "右後 車身內（記憶的點）"; driving away cannot help."""
    d = Driver(always(STRAIGHT), 0.1, 0.5)
    mem = np.zeros(BEAMS, dtype=bool)
    mem[CABLE] = True
    d.on_scan(0.0, with_cable(corridor(0.3, 0.3)), 0.0, INC, remembered=mem)
    assert d.command(0.05)[3] == TOO_CLOSE
    text = state_text(TOO_CLOSE, d)
    assert '鎖住' in text and '車身內有點' in text and '重量遮罩' in text
    done, why = d.reset(0.05)
    assert not done and '車身內有點' in why and '重量遮罩' in why
