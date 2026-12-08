"""Inputs, labels, the time split, the network and the training command (no ROS, no motors)."""
import numpy as np
import pytest
from wro2026_imitation import extract
from wro2026_imitation.dataset import (before_events, block_split, command_stats,
                                       curvature_at, decision_labels, full_lock_radii,
                                       label_of, label_scans, NO_LABEL, scene_moved)
from wro2026_imitation.features import (bin_beams, FULL_LEFT, FULL_RIGHT, K_SCALE, LABELS,
                                        LEFT, MAX_RANGE, mirror, N_BINS, N_INPUTS,
                                        N_INPUTS_K, RIGHT, scan_features, STRAIGHT,
                                        with_curvature)
from wro2026_imitation.model import balanced_accuracy, confusion, MLP, train
from wro2026_imitation.policy import check_model, Driver, model_policy
from wro2026_imitation.train import class_weights, main, memory_dropped, mirrored

BEAMS = 480


def scan(far=np.inf):
    return np.full(BEAMS, far, dtype=np.float32)


def beam_at(deg):
    return int(round((deg % 360.0) / 0.75)) % BEAMS


def test_bins_cover_the_front_only():
    bins = bin_beams(BEAMS)
    assert len(bins) == N_BINS == 44
    assert all(len(b) >= 6 for b in bins)
    used = {k for b in bins for k in b}
    for k in used:
        assert not 168.0 <= k * 0.75 <= 243.0     # the masked sectors of our own car


def test_bins_are_exact_mirror_images():
    bins = bin_beams(BEAMS)
    for i in range(N_BINS):
        assert sorted((BEAMS - k) % BEAMS for k in bins[i]) == sorted(bins[N_BINS - 1 - i])


def test_no_return_counts_as_far_and_unseen():
    assert scan_features(scan()).tolist() == [[1.0] * N_INPUTS]
    assert scan_features(scan(), unseen=False).tolist() == [[1.0] * N_BINS]
    assert scan_features(scan(2.0))[0, N_BINS:].tolist() == [0.0] * N_BINS


def test_unseen_share_tells_a_blind_side_from_open_space():
    """11-28: the black island beside the start gave no return and looked like a corner."""
    open_left, blind_left = scan(2.9), scan(2.9)
    left = [k for k in range(BEAMS) if 10.0 <= k * 0.75 < 110.0]
    open_left[left] = 3.5         # far: farther than MAX_RANGE, still a return
    blind_left[left] = np.inf     # nothing at all
    a, b = scan_features(open_left)[0], scan_features(blind_left)[0]
    assert a[:N_BINS].tolist() == b[:N_BINS].tolist()      # the old inputs: the same
    assert a[N_BINS:].max() == 0.0 and b[N_BINS:].max() == 1.0
    assert b[N_BINS:][N_BINS // 2 + 3:].min() == 1.0         # the left half of the bins


def test_bin_takes_the_closest_obstacle():
    r = scan()
    r[beam_at(30.0)] = 1.5
    r[beam_at(31.0)] = 0.6
    x = scan_features(r)[0]
    assert x[:N_BINS].min() == pytest.approx(0.6 / MAX_RANGE)


def test_left_of_the_car_is_the_upper_half():
    r = scan()
    r[beam_at(45.0)] = 0.5      # +45 deg = car's left in ROS
    assert N_BINS // 2 <= np.argmin(scan_features(r)[0][:N_BINS]) < N_BINS


def test_mirror_reverses_inputs_and_swaps_left_right():
    x = np.arange(N_BINS, dtype=float)[None]
    m, y = mirror(x, np.array([LEFT]))
    assert m[0, 0] == N_BINS - 1 and y[0] == RIGHT
    assert mirror(x, np.array([STRAIGHT]))[1][0] == STRAIGHT
    assert mirror(x, np.array([FULL_LEFT]))[1][0] == FULL_RIGHT


def test_mirror_reverses_both_halves_separately():
    x = np.concatenate([np.arange(N_BINS), 100 + np.arange(N_BINS)]).astype(float)[None]
    m, _ = mirror(x, np.array([LEFT]))
    assert m[0, 0] == N_BINS - 1 and m[0, N_BINS - 1] == 0
    assert m[0, N_BINS] == 100 + N_BINS - 1 and m[0, -1] == 100
    r = scan(2.0)
    side = [k for k in range(BEAMS) if 20.0 <= k * 0.75 < 60.0]
    r[side] = np.inf                                     # unseen on the left
    mirrored_scan = scan(2.0)
    mirrored_scan[[(BEAMS - k) % BEAMS for k in side]] = np.inf
    np.testing.assert_allclose(mirror(scan_features(r), [LEFT])[0], scan_features(mirrored_scan))


def test_curvature_input_is_scaled_and_kept_within_one():
    x = scan_features(np.stack([scan(1.0), scan(2.0), scan(0.5)]))
    xk = with_curvature(x, [2.76, -3.43, 9.0])
    assert xk.shape == (3, N_INPUTS_K) and np.array_equal(xk[:, :N_INPUTS], x)
    assert xk[:, -1] == pytest.approx([2.76 / K_SCALE, -3.43 / K_SCALE, 1.0])
    assert with_curvature(x[:1], 1.0)[0, -1] == pytest.approx(1.0 / K_SCALE)


def test_mirror_turns_the_curvature_round():
    r = scan(2.0)
    r[[beam_at(d) for d in range(20, 60)]] = 0.4
    x = with_curvature(scan_features(r), 2.0)
    m, y = mirror(x, [FULL_LEFT])
    plain, _ = mirror(scan_features(r), [FULL_LEFT])
    assert np.array_equal(m[:, :N_INPUTS], plain) and m[0, -1] == pytest.approx(-x[0, -1])
    assert y.tolist() == [FULL_RIGHT]


def test_curvature_at_each_scan_is_the_drivers():
    """Yaw rate / speed of the last odometry; slower than 0.02 m/s the last value stays."""
    odom_t = [0.0, 0.1, 0.2, 0.3]
    vx, wz = [0.1, 0.1, 0.01, 0.1], [0.0, 0.276, 0.5, -0.343]
    k = curvature_at([-0.05, 0.05, 0.15, 0.25, 0.35], odom_t, vx, wz)
    assert k.tolist() == pytest.approx([0.0, 0.0, 2.76, 2.76, -3.43])


def test_memory_dropout_removes_filled_beams_only():
    rng = np.random.default_rng(1)
    ranges = np.full((400, BEAMS), 0.3, dtype=np.float32)
    filled = np.zeros((400, BEAMS), dtype=bool)
    filled[:, [beam_at(90), beam_at(-90)]] = True          # one beam each side
    out, rows = memory_dropped(ranges, filled, rng, 0.5)
    assert 150 < len(rows) < 250 and len(out) == len(rows)
    gone = ~np.isfinite(out)
    assert not gone[:, [beam_at(0), beam_at(45)]].any()      # never a measured beam
    left, right = gone[:, beam_at(90)], gone[:, beam_at(-90)]
    assert (left | right).all()                     # every copy lost something
    assert (left & right).any() and (left & ~right).any() and (right & ~left).any()
    assert np.isfinite(ranges).all()                # the originals stay


def test_memory_dropout_sides_keeps_the_memory_ahead():
    rng = np.random.default_rng(2)
    ranges = np.full((100, BEAMS), 0.3, dtype=np.float32)
    filled = np.ones((100, BEAMS), dtype=bool)
    out, rows = memory_dropped(ranges, filled, rng, 1.0, 'sides')
    gone = ~np.isfinite(out)
    assert len(rows) == 100
    assert not gone[:, [beam_at(d) for d in (0, 30, 150, -30)]].any()    # ahead / behind stay
    assert gone[:, beam_at(90)].any() and gone[:, beam_at(-90)].any()     # beside the car go


def test_mirroring_leaves_out_full_lock_by_default():
    """The car turns 0.403 m left but 0.292 m right at full lock: no mirrored timing."""
    x = np.zeros((5, N_BINS))
    y = np.array([LEFT, STRAIGHT, RIGHT, FULL_LEFT, FULL_RIGHT])
    assert sorted(mirrored(x, y, 'turns')[1].tolist()) == [LEFT, STRAIGHT, RIGHT]
    assert len(mirrored(x, y, 'all')[1]) == 5 and len(mirrored(x, y, 'none')[1]) == 0


@pytest.mark.parametrize('vx, wz, expected', [
    (0.1, 0.2, LEFT), (0.1, -0.2, RIGHT), (0.1, 0.0, STRAIGHT),
    (0.1, 0.1 / 0.35, FULL_LEFT), (0.1, -0.1 / 0.35, FULL_RIGHT),    # keys, joystick, corner
    (0.06, 0.12, LEFT), (0.06, 0.06 / 0.35, FULL_LEFT),              # radius, not wz, decides
    (0.0, 0.0, NO_LABEL), (0.03, 0.2, NO_LABEL), (-0.1, 0.0, NO_LABEL),
    (0.3, 0.3 * -0.3, STRAIGHT),          # the straight trim at its limit, 0.3 m/s
    (0.1, 0.1 / 0.75, LEFT), (0.1, 0.1 / 0.315, FULL_LEFT)])    # the rule since 2026-12-04
def test_labels(vx, wz, expected):
    assert label_of(vx, wz) == expected


def test_scan_gets_the_last_command_before_it():
    labels = label_scans([1.0, 1.1, 2.0, 5.0], [1.05, 1.95], [0.1, 0.1], [0.2, -0.2])
    assert labels.tolist() == [NO_LABEL, LEFT, RIGHT, NO_LABEL]    # first: none yet; last: stale


def test_command_stats_are_the_driven_speed_and_radii():
    # stopped, ramping, then 0.1 m/s with 0.5 m turns and full lock (0.35 m)
    vx = [0.0, 0.05, 0.1, 0.1, 0.1, 0.1, 0.1]
    wz = [0.0, 0.1, 0.2, 0.2, 0.0, -0.2, -0.1 / 0.35]
    assert command_stats(vx, wz) == pytest.approx((0.1, 0.5, 0.35))
    stats = command_stats([0.1, 0.1], [0.0, 0.0])                  # never turned
    assert stats[0] == pytest.approx(0.1) and np.isnan(stats[1]) and np.isnan(stats[2])


def test_full_lock_radii_keep_the_sides_apart():
    """Left 0.315 m and right 0.35 m since 2026-12-01: one median would give 0.33 m."""
    vx = [0.1] * 7
    wz = [0.1 / 0.315] * 3 + [-0.1 / 0.35] * 3 + [0.0]
    assert full_lock_radii(vx, wz) == pytest.approx((0.35, 0.315))
    right, left = full_lock_radii([0.1, 0.1], [0.2, 0.0])     # no full lock either side
    assert np.isnan(right) and np.isnan(left)


def test_view_standing_still_while_driving_is_found():
    """Wheels in the air: commands say driving, the room stays put (stand tests)."""
    t = np.arange(0.0, 5.0, 0.1)
    rng = np.random.default_rng(0)
    room = np.full((len(t), N_BINS), 0.5) + rng.normal(0.0, 0.002, (len(t), N_BINS))
    assert scene_moved(t, room)[t >= 1.0].sum() == 0
    driving = 0.5 - 0.1 * t[:, None] / MAX_RANGE * np.linspace(0.3, 1.0, N_BINS)[None]
    assert scene_moved(t, driving).all()          # walls 3-10 cm closer each second


def test_samples_before_a_stop_are_marked():
    t = np.arange(0.0, 10.0, 0.5)
    assert t[before_events(t, [5.0], 1.5)].tolist() == [4.0, 4.5, 5.0]


def test_time_split_has_no_overlap_and_keeps_a_gap():
    t = np.arange(0.0, 120.0, 0.1)
    tr, va = block_split(t)
    assert not (tr & va).any()
    assert 0.15 < va.mean() < 0.25
    assert np.abs(t[tr][:, None] - t[va][None]).min() > 0.45


def test_gradients_match_numerical_ones():
    rng = np.random.default_rng(1)
    x, y = rng.random((12, 5)), rng.integers(0, 3, 12)
    model = MLP(5, hidden=(4, 3), seed=2)
    s = rng.random(12) + 0.5
    _, gw, gb = model.loss_and_grads(x, y, s)
    for arrays, grads in ((model.w, gw), (model.b, gb)):
        for a, g in zip(arrays, grads):
            for index in np.ndindex(a.shape):
                old = a[index]
                a[index] = old + 1e-6
                up = model.loss_and_grads(x, y, s)[0]
                a[index] = old - 1e-6
                down = model.loss_and_grads(x, y, s)[0]
                a[index] = old
                assert g[index] == pytest.approx((up - down) / 2e-6, abs=1e-5)


def test_network_learns_a_simple_rule():
    rng = np.random.default_rng(3)
    x = rng.random((600, N_BINS))
    y = (x[:, :22].mean(axis=1) > x[:, 22:].mean(axis=1)).astype(int)
    model = MLP(N_BINS, n_out=2, seed=4)
    train(model, x[:500], y[:500], x[500:], y[500:], epochs=150)
    assert (model.predict(x[500:]) == y[500:]).mean() > 0.9


def test_save_and_load_give_the_same_outputs(tmp_path):
    x = np.random.default_rng(5).random((4, N_BINS))
    model = MLP(N_BINS)
    path = str(tmp_path / 'm.npz')
    model.save(path, labels=['a'])
    loaded, meta = MLP.load(path)
    assert meta == {'labels': ['a']}
    assert np.array_equal(model.predict_proba(x), loaded.predict_proba(x))


def test_balanced_accuracy_ignores_missing_classes():
    table = confusion([0, 0, 1], [0, 1, 1])
    assert balanced_accuracy(table) == pytest.approx((0.5 + 1.0) / 2)


def test_class_weights_balance_the_classes():
    y = np.array([0] * 90 + [1] * 10)
    w = class_weights(y, n=2)
    assert w[y == 0].sum() == pytest.approx(w[y == 1].sum())


def bag(scan_t, ranges, cmd_t, vx, wz, stops=(), topic='/scan_filled'):
    return {'scan_topic': topic, 'scan_t': np.array(scan_t), 'ranges': ranges,
            'cmd_t': np.array(cmd_t), 'vx': np.array(vx), 'wz': np.array(wz),
            'stops': list(stops), 'filled': [np.arange(BEAMS) % 7 == 0 for _ in ranges]}


def test_recording_without_driving_writes_no_dataset(tmp_path, monkeypatch):
    monkeypatch.setattr(extract, 'read_bag', lambda uri, topic: bag(
        [1.0, 1.1], [scan(), scan()], [1.0], [0.0], [0.0]))
    assert extract.extract(str(tmp_path)) == 0
    assert not (tmp_path / 'dataset.npz').exists()


def test_recording_stores_labels_who_drove_speed_and_radii(tmp_path, monkeypatch):
    t = np.arange(0.0, 4.0, 0.1)
    # a corridor whose walls come 1 cm closer every scan: the car really drives
    ranges = [np.float32(2.0 - 0.01 * k) * np.ones(BEAMS, np.float32) for k in range(len(t))]
    wz = np.where(t < 1.0, 0.0, np.where(t < 2.0, 0.2, np.where(t < 3.0, -0.1 / 0.35, 0.2)))
    monkeypatch.setattr(extract, 'read_bag', lambda uri, topic: bag(
        t, ranges, t - 0.01, np.full(len(t), 0.1), wz, stops=[3.95]))
    (tmp_path / 'web.log').write_text(
        '[INFO] [0.500000000] [r550_web_teleop]: phone: 直走 (vx +0.10, wz +0.00)\n'
        '[INFO] [1.950000000] [r550_web_teleop]: phone: 自動 (vx +0.10, wz -0.29)\n',
        encoding='utf-8')
    n = extract.extract(str(tmp_path))
    with np.load(tmp_path / 'dataset.npz') as d:
        labels, src = d['label'].tolist(), d['source'].tolist()
        assert n == len(labels) and str(d['scan_topic']) == '/scan_filled'
        assert d['filled'].shape == (n, BEAMS) and d['filled'][0, 7] and not d['filled'][0, 1]
        assert labels[:10] == [STRAIGHT] * 10 and FULL_RIGHT in labels and LEFT in labels
        assert d['t'].max() <= 3.95 - 1.5                     # dropped before the stop
        assert src[:10] == [extract.HAND] * 10 and src[-1] == extract.RULE
        stats = (float(d['speed']), float(d['turn_radius']), float(d['full_turn_radius']))
        assert stats == pytest.approx((0.1, 0.5, 0.35))


def test_recording_stores_the_curvature_from_the_odometry(tmp_path, monkeypatch):
    t = np.arange(0.0, 4.0, 0.1)
    ranges = [np.float32(2.0 - 0.01 * k) * np.ones(BEAMS, np.float32) for k in range(len(t))]
    b = bag(t, ranges, t - 0.01, np.full(len(t), 0.1), np.zeros(len(t)))
    b.update(odom_t=t - 0.02, odom_vx=np.full(len(t), 0.1), odom_wz=np.where(t < 2.0, 0.0, 0.2))
    monkeypatch.setattr(extract, 'read_bag', lambda uri, topic: b)
    n = extract.extract(str(tmp_path))
    with np.load(tmp_path / 'dataset.npz') as d:
        k = d['curvature']
        assert len(k) == n and k[0] == 0.0 and k[-1] == pytest.approx(2.0)
        assert 'no_odometry' not in d.files


def test_a_recording_without_odometry_is_marked(tmp_path, monkeypatch):
    """No curvature can be made: marked, so orin_train.sh does not extract it every time."""
    t = np.arange(0.0, 4.0, 0.1)
    ranges = [np.float32(2.0 - 0.01 * k) * np.ones(BEAMS, np.float32) for k in range(len(t))]
    monkeypatch.setattr(extract, 'read_bag', lambda uri, topic: bag(
        t, ranges, t - 0.01, np.full(len(t), 0.1), np.zeros(len(t))))
    extract.extract(str(tmp_path))
    with np.load(tmp_path / 'dataset.npz') as d:
        assert 'curvature' not in d.files and bool(d['no_odometry'])


def test_a_scan_is_labelled_with_bc_nodes_decision_on_it():
    """
    The executed command at a scan is an earlier scan's decision (three 20 Hz timers).

    bc/decision after the scan (up to 0.08 s) is its own; STOP or none: no label.
    """
    scan_t = [1.0, 1.1, 1.2, 1.3]
    dec_t = [0.97, 1.03, 1.13, 1.23, 1.45]
    dec = [STRAIGHT, LEFT, -1, FULL_LEFT, RIGHT]
    assert decision_labels(scan_t, dec_t, dec).tolist() == [LEFT, NO_LABEL, FULL_LEFT,
                                                            NO_LABEL]


def network_run(tmp_path, monkeypatch, handed_at):
    """Extract a network run (model.npz) under 自動, the rule handing over at handed_at."""
    t = np.arange(0.0, 4.0, 0.1)
    ranges = [np.float32(2.0 - 0.01 * k) * np.ones(BEAMS, np.float32) for k in range(len(t))]
    b = bag(t, ranges, t - 0.01, np.full(len(t), 0.1), np.where(t < 2.0, 0.1 / 0.75, 0.0))
    b.update(dec_t=t + 0.03, dec=np.where(t < 2.0, RIGHT, STRAIGHT))
    monkeypatch.setattr(extract, 'read_bag', lambda uri, topic: b)
    (tmp_path / 'model.npz').write_bytes(b'')
    (tmp_path / 'web.log').write_text(
        '[INFO] [0.050000000] [r550_web_teleop]: phone: 自動 (vx +0.10, wz +0.00)\n',
        encoding='utf-8')
    lines = '[WARN] [0.0] [bc_node]: PUBLISHING; the corner rule (auto, timing predict)\n'
    if handed_at is not None:
        lines += ('[INFO] [%.9f] [bc_node]: corner policy: handed to the network at 1.18 m '
                  '(corners 1)\n' % handed_at)
    (tmp_path / 'bc.log').write_text(lines, encoding='utf-8')
    extract.extract(str(tmp_path))
    return np.load(tmp_path / 'dataset.npz')


def test_the_networks_own_driving_is_not_the_rules(tmp_path, monkeypatch):
    """
    A network run: the rule drives until it hands over, the network after (never learnt).

    Until 2026-12-04 all of it counted as the rule's under 自動 (code review). The labels
    of bc_node's driving are its decisions (here RIGHT before 2 s though the executed
    command turned left: the decision comes first).
    """
    with network_run(tmp_path, monkeypatch, 2.0) as d:
        src, t, label = d['source'], d['t'], d['label']
        after = t >= 0.1                            # 自動 pressed at 0.05 s (web.log)
        assert set(src[after & (t < 2.0)]) == {extract.RULE}
        assert set(src[t >= 2.0]) == {extract.NETWORK}
        assert set(label[after & (t < 1.9)]) == {RIGHT}


def test_a_run_with_left_full_locks_only_keeps_no_right_full_lock(tmp_path, monkeypatch):
    """Until 2026-12-04 the left 0.315 m stood in for the right one (firmware: >= 0.35 m)."""
    t = np.arange(0.0, 3.0, 0.1)
    ranges = [np.float32(2.0 - 0.01 * k) * np.ones(BEAMS, np.float32) for k in range(len(t))]
    monkeypatch.setattr(extract, 'read_bag', lambda uri, topic: bag(
        t, ranges, t - 0.01, np.full(len(t), 0.1), np.where(t < 1.0, 0.0, 0.1 / 0.315)))
    extract.extract(str(tmp_path))
    with np.load(tmp_path / 'dataset.npz') as d:
        assert np.isnan(float(d['full_turn_radius']))
        assert float(d['full_turn_radius_left']) == pytest.approx(0.315)


def test_stand_recording_gives_no_samples(tmp_path, monkeypatch):
    t = np.arange(0.0, 5.0, 0.1)
    ranges = [np.full(BEAMS, 1.5, np.float32) for _ in t]       # the room does not move
    monkeypatch.setattr(extract, 'read_bag', lambda uri, topic: bag(
        t, ranges, t, np.full(len(t), 0.1), np.zeros(len(t))))
    assert extract.extract(str(tmp_path)) <= 10                 # only the first second


def test_train_command_end_to_end(tmp_path, capsys):
    """A wall close on one side means steer away: the command must learn that."""
    rng = np.random.default_rng(6)
    ranges, labels = [], []
    for _ in range(1500):
        c = rng.integers(0, 5)
        r = np.full(BEAMS, 2.5, dtype=np.float32) + rng.normal(0.0, 0.02, BEAMS).astype(np.float32)
        if c == LEFT:       # wall close on the right
            r[[beam_at(-d) for d in range(30, 90)]] = 0.3
        elif c == RIGHT:    # wall close on the left
            r[[beam_at(d) for d in range(30, 90)]] = 0.3
        elif c == FULL_LEFT:    # wall ahead, open on the left
            r[[beam_at(d) for d in range(-90, 20)]] = 0.25
        elif c == FULL_RIGHT:   # wall ahead, open on the right
            r[[beam_at(d) for d in range(-20, 90)]] = 0.25
        ranges.append(r)
        labels.append(c)
    data = str(tmp_path / 'dataset.npz')
    np.savez(data, ranges=np.stack(ranges), label=np.array(labels, np.int8),
             t=np.arange(1500) * 0.1, source=np.zeros(1500, np.int8), speed=0.1,
             turn_radius=0.5, full_turn_radius=0.35, full_turn_radius_left=0.315,
             scan_topic='/scan_filled', filled=np.zeros((1500, BEAMS), dtype=bool))
    out = str(tmp_path / 'model.npz')
    assert main([data, '-o', out, '--epochs', '80']) == 0
    model, meta = MLP.load(out)
    check_model(model, meta)                    # bc_node will accept it
    assert meta['labels'] == list(LABELS) and meta['source'] == 'all'
    driving = (meta['speed'], meta['turn_radius'], meta['full_turn_radius'],
               meta['full_turn_radius_left'])
    assert driving == pytest.approx((0.1, 0.5, 0.35, 0.315))    # bc_node drives these
    assert meta['val_accuracy'] > 0.9 and meta['scan_topics'] == ['/scan_filled']
    assert model.w[0].shape[0] == N_INPUTS and meta['unseen'] is True
    r = np.full((1, BEAMS), 2.5, dtype=np.float32)
    r[0, [beam_at(d) for d in range(30, 90)]] = 0.3
    assert model.predict(scan_features(r))[0] == RIGHT
    r = np.full((1, BEAMS), 2.5, dtype=np.float32)
    r[0, [beam_at(d) for d in range(-90, 20)]] = 0.25
    assert model.predict(scan_features(r))[0] == FULL_LEFT
    out_text = capsys.readouterr().out
    assert 'validation' in out_text and 'validation, no memory' in out_text
    assert main([data, '-o', out, '--source', 'rule']) == 1    # nobody but Ray drove


def test_train_learns_from_the_curvature_what_the_scan_cannot_tell(tmp_path, capsys):
    """
    One and the same scan: full lock while the car is still turning, straight after.

    Only the curvature tells them apart (2026-12-04: the corner rule ends its lock from
    the steering's state). 'auto' takes it because the dataset has it; bc_node's check
    accepts the model and the Driver feeds it the car's curvature from the odometry.
    """
    rng = np.random.default_rng(2)
    n = 1200
    k = rng.choice([0.0, 2.76], n) + rng.normal(0.0, 0.1, n)
    label = np.where(k > 1.4, FULL_LEFT, STRAIGHT).astype(np.int8)
    r = np.full(BEAMS, 1.0, np.float32)
    ranges = np.stack([r + rng.normal(0.0, 0.01, BEAMS).astype(np.float32) for _ in range(n)])
    data = str(tmp_path / 'dataset.npz')
    np.savez(data, ranges=ranges, label=label, t=np.arange(n) * 0.1,
             source=np.zeros(n, np.int8), speed=0.1, turn_radius=0.5, full_turn_radius=0.35,
             scan_topic='/scan_filled', filled=np.zeros((n, BEAMS), dtype=bool),
             curvature=k.astype(np.float32))
    out = str(tmp_path / 'model.npz')
    assert main([data, '-o', out, '--epochs', '60']) == 0
    model, meta = MLP.load(out)
    check_model(model, meta)
    assert model.w[0].shape[0] == N_INPUTS_K and meta['curvature'] is True
    x = scan_features(r)
    assert model.predict(with_curvature(x, 2.76))[0] == FULL_LEFT
    assert model.predict(with_curvature(x, 0.0))[0] == STRAIGHT
    driver = Driver(model_policy(model), 0.1, 0.5)            # as bc_node drives it
    for t, wz in ((0.0, 0.276), (0.1, 0.0)):
        driver.on_odom(t, 0.0, 0.0, 0.0, 0.1, wz)
        driver.on_scan(t, r, 0.0, 2.0 * np.pi / BEAMS)
        assert driver.label == (FULL_LEFT if wz else STRAIGHT)
    assert 'curvature input: yes' in capsys.readouterr().out
    assert main([data, '-o', out, '--epochs', '5', '--curvature', 'off']) == 0
    assert MLP.load(out)[0].w[0].shape[0] == N_INPUTS
    # a run without odometry (no curvature): auto leaves it out, the network keeps the
    # input (until 2026-12-06 one such run turned it off for all); 'on' refuses
    old = tmp_path / 'old'
    old.mkdir()
    np.savez(old / 'dataset.npz', ranges=ranges[:200], label=label[:200],
             t=np.arange(200) * 0.1, source=np.zeros(200, np.int8), speed=0.1,
             turn_radius=0.5, full_turn_radius=0.35, scan_topic='/scan_filled',
             filled=np.zeros((200, BEAMS), dtype=bool), no_odometry=True)
    capsys.readouterr()
    assert main([data, str(old / 'dataset.npz'), '-o', out, '--epochs', '5']) == 0
    model, meta = MLP.load(out)
    assert model.w[0].shape[0] == N_INPUTS_K and meta['datasets'] == [tmp_path.name]
    text = capsys.readouterr().out
    assert 'left out' in text and 'curvature input: yes' in text
    assert main([data, str(old / 'dataset.npz'), '-o', out, '--curvature', 'on']) == 1
    assert main([str(old / 'dataset.npz'), '-o', out, '--epochs', '5']) == 0
    assert MLP.load(out)[0].w[0].shape[0] == N_INPUTS          # none has it: no input


def test_training_leaves_out_the_networks_own_driving(tmp_path):
    """Train source 'all' on Ray and the rule; the network's samples never train (extract)."""
    from wro2026_imitation.train import load
    n = 60
    path = str(tmp_path / 'dataset.npz')
    np.savez(path, ranges=np.full((n, BEAMS), 1.0, np.float32),
             label=np.full(n, STRAIGHT, np.int8), t=np.arange(n) * 0.1,
             source=np.array([0] * 20 + [1] * 20 + [2] * 20, np.int8), speed=0.1,
             turn_radius=0.5, full_turn_radius=0.35, scan_topic='/scan_filled',
             filled=np.zeros((n, BEAMS), dtype=bool),
             stats_rule=np.array([0.1, 0.75, 0.35, 0.315]))
    x, y, tr, va, driving, topics, _ = load([path], 'all')
    assert len(y) == 40
    x, y, tr, va, driving, topics, _ = load([path], 'rule')
    assert len(y) == 20 and driving[0].tolist() == [0.1, 0.75, 0.35, 0.315]
