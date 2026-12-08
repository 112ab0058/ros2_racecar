"""
Windows / WSL: can the 5-label imitation network drive the 2-D field? (no ROS, no car)

Teacher = the corner rule (corner.py, timing predict) on the measured car (0.362 m left /
0.292 m right at full lock since the firmware of 2026-12-01; 0.403 m left before), the
measured blind spot (partial), camera max 0.5 m, scan memory. Not quite the field setup
of orin_auto.sh since 2026-12-04: 0.5 m small turns (field 0.75 m), straight sent as wz 0
(field: the learnt straight trim), the outline + 2 cm stop (field: the predicted path,
margin 0); tools/real/sim_fields.py has the field setup. While the teacher drives a straight,
now and then a random left / right nudge of 0.3-0.6 s is executed instead and the
teacher's answer is recorded (so the data also shows how to get back to the centre).
Student = MLP 88-32-16-5 on scan_features of the filled scan (closest return and unseen
share per 5 deg bin, 2026-11-29; 44 inputs before), Driver like bc_node.
Test = new start poses, both directions, 3 laps, no nudges.

    python tools/real/sim_bc.py [out.json] [--variants old44,new88,all0.5,sides0.25]
        [--seeds 0,1,2] [--cache demos.pkl] [--no-teacher] [--mirror-study]
    (the demonstrations are cached; the variant x seed jobs run in parallel)

2026-11-25 result (both directions demonstrated, 72 teacher runs with nudges, 43,750 samples):
teacher 24/24; network mirror none ccw 8/12 cw 12/12, turns 3/12 11/12, all 0/12 11/12;
ccw data only: mirror turns ccw 5/12 cw 0/12, all 0/12 0/12. Misses are mostly at the first
corner from the second half of the straight (too-close stops): the rule remembers the
island wall behind the car, the network sees one scan. Validation accuracy (89-92 %) did
not tell which network can drive.

2026-11-29/30 (start options after the 11-28 field, 2 seeds x 12 starts per direction,
ccw / cw laps completed): pure network old44 19/24 22/24, all0.5 8/24 23/24, all0.25
17/24 22/24; D (rule until the first corner) + old44 24/24 24/24, + all0.5 15/24 24/24,
+ all0.25 24/24 23/24; H (rule corners, network lane) 24/24 24/24 with every network, but
the network decided only 1 % of the steps on this field (0.8 m straights, the corner
approach takes 0.6 m). Memory dropout over all filled beams made the first ccw corner
late (~8 cm). This sim does not show the real start failure (old44 did not lock at the
start here).

2026-11-30 corridor width (--corridor, island 0.80 m; at each width the demonstrations are
the rule at that width and old44 is retrained on them; 2 seeds x 12 starts): 0.40 m
teacher 12/12 12/12, network 19/24 22/24 (6 of the 7 misses in the first 0.2 lap), D and H
24/24 24/24; 0.50 m teacher 12/12 12/12, network 23/24 24/24 (the miss in the first 0.2
lap), D and H 24/24 24/24; 0.60 m all 24/24 (teacher 12/12). Nudged demonstration runs
that finished: 41/72, 63/72, 72/72. The network's weak spot is the tight corridor.
"""
import argparse
import json
import math
import multiprocessing
import os
import pickle
import sys
import time

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src')
sys.path[:0] = [os.path.join(ROOT, 'wro2026_imitation'), os.path.join(ROOT, 'wro2026_lidar_n10p')]

from wro2026_imitation.corner import CornerPolicy, FOLLOW  # noqa: E402
from wro2026_imitation.features import (FULL_LEFT, FULL_RIGHT, LABELS, N_BINS,  # noqa: E402
                                        N_INPUTS, scan_features)
from wro2026_imitation.field_sim import camera as camera_view, Car, Field, lidar  # noqa: E402
from wro2026_imitation.model import balanced_accuracy, confusion, MLP, train  # noqa: E402
from wro2026_imitation.policy import Driver, model_policy, STOP  # noqa: E402
from wro2026_imitation.rule_start import RuleStart  # noqa: E402  (option D, as bc_node)
from wro2026_imitation.train import class_weights, memory_dropped, mirrored  # noqa: E402
from wro2026_imitation.turn_predict import FULL_LOCK_LEFT, FULL_LOCK_RIGHT  # noqa: E402
from wro2026_lidar_n10p.scan_memory import ScanMemory  # noqa: E402

INC = 2.0 * math.pi / 480
ISLAND = 0.80
CORRIDOR = 0.40   # m; --corridor sets it in every process (2026-11-30: 0.5 / 0.6 tested)


def lap_time():
    """
    Seconds allowed per lap: 1.5 x the corridor's centre line at 0.1 m/s, at least 50 s.

    (Until 2026-11-30 a fixed 50 s, made for the 1.6 m field: with 0.6 m corridors the
    rule itself ran out of time on 8 of 12 clockwise runs.)
    """
    return max(50.0, 1.5 * 4.0 * (ISLAND + CORRIDOR) / 0.1)


def set_corridor(corridor):
    """Use this corridor width for the field and the start poses (in this process)."""
    global CORRIDOR
    CORRIDOR = float(corridor)


def start_pose(direction, start, lat, head):
    y = -(ISLAND / 2.0 + CORRIDOR / 2.0) + lat       # the middle of the corridor
    if direction == 'ccw':
        return -ISLAND / 2.0 + start, y, math.radians(head)
    return ISLAND / 2.0 - start, y, math.pi - math.radians(head)


def run(direction, policy, laps, start, lat, head, seed, record=False, nudge=0.0):
    """Drive; return (ok, why, laps done, min clearance, X, Y)."""
    field = Field(ISLAND + 2.0 * CORRIDOR, ISLAND)
    car = Car(*start_pose(direction, start, lat, head))
    driver = Driver(policy, 0.1, 0.5, stop_margin=0.02, full_turn_radius=FULL_LOCK_RIGHT,
                    full_turn_radius_left=FULL_LOCK_LEFT)
    mem = ScanMemory()
    rng = np.random.default_rng(seed)
    dt, t, vx, wz, turned, last, clear = 0.02, 0.0, 0.0, 0.0, 0.0, car.yaw, 9.0
    xs, ys = [], []
    nudge_left, nudge_wz = 0, 0.0
    while t < laps * lap_time():
        if int(round(t / dt)) % 5 == 0:
            driver.on_odom(t, car.x, car.y, car.yaw, vx, vx * car.curv)
            mem.on_odom(car.x, car.y, car.yaw)
            mem.add_camera(t, camera_view(field, car, rng=rng, max_range=0.5), 0.0, INC)
            r = lidar(field, car, rng=rng, partial=True)
            r, remembered = mem.on_scan(t, r, 0.0, INC)
            driver.on_scan(t, r, 0.0, INC, remembered, mem.filled_by_side_camera)
            vx, wz, decision, reason = driver.command(t)
            if decision == STOP:
                return False, reason, abs(turned) / (2 * math.pi), clear, xs, ys
            if record:
                xs.append((np.asarray(r, np.float32), np.asarray(remembered, bool)))
                ys.append(decision)
                if nudge_left == 0 and getattr(policy, 'state', None) == FOLLOW \
                        and rng.random() < nudge:
                    nudge_left = int(rng.integers(3, 7))
                    nudge_wz = float(rng.choice([-0.2, 0.2]))
                if nudge_left > 0:
                    nudge_left -= 1
                    vx, wz = 0.1, nudge_wz
        car.step(vx, wz, dt)
        turned += car.yaw - last
        last = car.yaw
        clear = min(clear, field.clearance(car.x, car.y, car.yaw))
        if clear < 0:
            return False, 'crash', abs(turned) / (2 * math.pi), clear, xs, ys
        if abs(turned) >= laps * 2 * math.pi:
            return True, 'done', abs(turned) / (2 * math.pi), clear, xs, ys
        t += dt
    return False, 'too slow', abs(turned) / (2 * math.pi), clear, xs, ys


TRAIN_POSES = [(d, s, la, h) for d in ('ccw', 'cw') for s in (0.05, 0.2, 0.35, 0.5)
               for la in (-0.04, 0.0, 0.04) for h in (-6.0, 0.0, 6.0)]
TEST_POSES = [(d, s, la, h) for d in ('ccw', 'cw') for s in (0.1, 0.3, 0.45)
              for la in (-0.03, 0.03) for h in (-4.0, 4.0)]


def collect_one(job):
    """One teacher demonstration (TRAIN_POSES index k), for collect's process pool."""
    k, nudge, corridor = job
    set_corridor(corridor)
    d, s, la, h = TRAIN_POSES[k]
    ok, why, laps, clear, xs, ys = run(d, CornerPolicy(d, timing='predict'), 2, s, la, h,
                                       seed=k, record=True, nudge=nudge)
    if not ok:          # as bc_extract: drop the last 1.5 s before the failure
        xs, ys = xs[:-15], ys[:-15]
    rr = np.array([a for a, _ in xs], np.float32).reshape(-1, 480)
    mm = np.array([b for _, b in xs], bool).reshape(-1, 480)
    return (k, d, ok, why, rr, np.array(ys, int), mm)


def collect(nudge, directions=('ccw', 'cw'), pool=None):
    """Teacher demonstrations: (k, direction, ok, why, ranges, labels, filled) per run."""
    jobs = [(k, nudge, CORRIDOR) for k, p in enumerate(TRAIN_POSES) if p[0] in directions]
    return list(pool.map(collect_one, jobs)) if pool else [collect_one(j) for j in jobs]


# name: (unseen inputs, memory dropout share, where); train.py, features.py (2026-11-29)
VARIANTS = {'old44': (False, 0.0, 'all'), 'new88': (True, 0.0, 'all'),
            'all0.5': (True, 0.5, 'all'), 'all0.25': (True, 0.25, 'all'),
            'sides0.5': (True, 0.5, 'sides'), 'sides0.25': (True, 0.25, 'sides')}


def fit(runs, mirror, seed=0, unseen=True, dropout=0.0, where='all'):
    """Train a student; unseen: 88 inputs (else the 44 of before 2026-11-29); dropout: share."""
    tr = [r for i, r in enumerate(runs) if i % 5 != 4]
    va = [r for i, r in enumerate(runs) if i % 5 == 4]
    r_tr = np.concatenate([r[4] for r in tr])
    m_tr = np.concatenate([r[6] for r in tr])
    y_tr = np.concatenate([r[5] for r in tr])
    x_tr = scan_features(r_tr, unseen=unseen)
    if dropout > 0.0:
        copies, rows = memory_dropped(r_tr, m_tr, np.random.default_rng(seed), dropout, where)
        x_tr = np.concatenate([x_tr, scan_features(copies, unseen=unseen)])
        y_tr = np.concatenate([y_tr, y_tr[rows]])
    x_va = scan_features(np.concatenate([r[4] for r in va]), unseen=unseen)
    y_va = np.concatenate([r[5] for r in va])
    x_m, y_m = mirrored(x_tr, y_tr, mirror)
    x_tr, y_tr = np.concatenate([x_tr, x_m]), np.concatenate([y_tr, y_m])
    model = MLP(N_INPUTS if unseen else N_BINS, hidden=(32, 16), n_out=len(LABELS), seed=seed)
    train(model, x_tr, y_tr, x_va, y_va, epochs=300, seed=seed,
          sample_weight=class_weights(y_tr), val_weight=class_weights(y_va))
    table = confusion(y_va, model.predict(x_va), n=len(LABELS))
    return model, float(table.trace() / table.sum()), float(balanced_accuracy(table)), table


class RuleTurnsNetworkLane:
    """
    Option H (2026-11-29): the rule takes the corners, the network keeps the lane.

    The network keeps the lane on the straights (rule state follow, no corner within
    entry_dist ahead) with left / straight / right; the corner (wide
    entry, when to go to full lock, the turn, rewait, hold, blocked, the stop at the end)
    stays with the rule and its physics prediction. (A first try that let the network's
    full lock through in state follow turned at 0.32 m on its own and crashed.)
    """

    takes_ranges = True

    def __init__(self, direction, net):
        """Rule for this direction; net: a model_policy decide."""
        self.rule = CornerPolicy(direction, timing='predict')
        self.net = net
        self.state = FOLLOW

    def on_odom(self, x, y, yaw, vx=None, wz=None):
        """Pass the pose to the rule."""
        self.rule.on_odom(x, y, yaw, vx, wz)

    def __call__(self, ranges, angle_min, angle_increment):
        """Decide from one filled scan (Driver's takes_ranges policy)."""
        label, probs = self.rule(ranges, angle_min, angle_increment)
        self.state = self.rule.state
        if (self.rule.state != FOLLOW or self.rule.approach
                or label in (FULL_LEFT, FULL_RIGHT, STOP)):
            return label, probs           # a corner ahead (wide entry, timing), turn, stop
        net_label, net_probs = self.net(scan_features(ranges, unseen=self.net.unseen))
        if net_label in (FULL_LEFT, FULL_RIGHT):
            return label, probs           # full lock is the rule's decision
        label, probs = net_label, net_probs
        r = self.rule                   # the rule's prediction must know what was sent
        r.last_label = label
        r.sent = [e for e in r.sent if e[0] < r.odo] + [(r.odo, label)]
        return label, probs


_RUNS = {}


def variant_job(job):
    """Train one variant with one seed on the cached demonstrations and test it."""
    cache, key, seed, out, hybrids, corridor = job
    set_corridor(corridor)
    if cache not in _RUNS:
        with open(cache, 'rb') as f:
            _RUNS[cache] = pickle.load(f)
    unseen, dropout, where = VARIANTS[key]
    model, acc, bal, table = fit(_RUNS[cache], 'none', seed, unseen, dropout, where)
    model.save(out.replace('.json', '_%s_s%d.npz' % (key, seed)), labels=list(LABELS))
    out_runs = {'net': evaluate(lambda d, m=model: model_policy(m))}
    if hybrids:
        out_runs['D'] = evaluate(lambda d, m=model: RuleStart(
            CornerPolicy(d, timing='predict'), model_policy(m)))
        out_runs['H'] = evaluate(lambda d, m=model: RuleTurnsNetworkLane(d, model_policy(m)))
    return {'key': key, 'seed': seed, 'val_acc': acc, 'val_bal': bal, 'runs': out_runs}


def teacher_one(job):
    """Run the rule itself on one test pose (for the process pool)."""
    k, corridor = job
    set_corridor(corridor)
    d, s, la, h = TEST_POSES[k]
    ok, why, done, clear, _, _ = run(d, CornerPolicy(d, timing='predict'), 3, s, la, h,
                                     seed=100 + k)
    return {'dir': d, 'start': s, 'lat': la, 'head': h, 'ok': ok, 'why': why,
            'laps': round(done, 2), 'clear': round(clear, 3)}


def evaluate(make_policy, poses=TEST_POSES, laps=3):
    out = []
    for k, (d, s, la, h) in enumerate(poses):
        ok, why, done, clear, _, _ = run(d, make_policy(d), laps, s, la, h, seed=100 + k)
        out.append({'dir': d, 'start': s, 'lat': la, 'head': h, 'ok': ok, 'why': why,
                    'laps': round(done, 2), 'clear': round(clear, 3)})
    return out


def summary(name, res):
    by = {d: [r for r in res if r['dir'] == d] for d in ('ccw', 'cw')}
    text = '%-40s' % name + '  '.join(
        '%s %2d/%2d (laps %.1f avg, %d out in the first 0.2 lap)'
        % (d, sum(r['ok'] for r in rs), len(rs), np.mean([r['laps'] for r in rs]),
           sum(1 for r in rs if not r['ok'] and r['laps'] < 0.2))
        for d, rs in by.items())
    print(text, flush=True)
    return text


def main():
    """Entry point (see the module docstring)."""
    ap = argparse.ArgumentParser()
    ap.add_argument('out', nargs='?', default='sim_bc.json')
    ap.add_argument('--cache', default=None,
                    help='demonstrations file (pickle): read if it exists, else written')
    ap.add_argument('--variants', default='old44,new88,all0.5',
                    help='comma list of ' + ', '.join(VARIANTS))
    ap.add_argument('--seeds', default='0', help='comma list of training seeds')
    ap.add_argument('--no-teacher', action='store_true', help='skip testing the rule itself')
    ap.add_argument('--hybrids', action='store_true',
                    help='also test each network as option D (rule_start.RuleStart: the '
                         'rule until the first corner) and H (rule turns, network keeps '
                         'the lane)')
    ap.add_argument('--corridor', type=float, default=0.40,
                    help='corridor width (m); the island stays 0.80 m')
    ap.add_argument('--workers', type=int, default=0,
                    help='processes (default: CPU count - 1; each needs ~0.4 GB)')
    ap.add_argument('--mirror-study', action='store_true',
                    help='also the 2026-11-25 mirroring study (one seed, slow)')
    args = ap.parse_args()
    out, t0, report = args.out, time.time(), {'corridor': args.corridor}
    set_corridor(args.corridor)
    cache = args.cache or out.replace('.json', '_demos.pkl')
    with multiprocessing.Pool(args.workers or max(1, (os.cpu_count() or 2) - 1)) as pool:
        if not args.no_teacher:
            teacher = pool.map(teacher_one, [(k, CORRIDOR) for k in range(len(TEST_POSES))])
            report['teacher'] = {'text': summary('teacher (corner rule, predict)', teacher),
                                 'runs': teacher}
        if os.path.exists(cache):
            with open(cache, 'rb') as f:
                runs = pickle.load(f)
            print('demonstrations from %s' % cache)
        else:
            runs = collect(0.03, pool=pool)
            with open(cache, 'wb') as f:
                pickle.dump(runs, f)
        n = sum(len(r[5]) for r in runs)
        counts = np.bincount(np.concatenate([r[5] for r in runs]), minlength=len(LABELS))
        print('demonstrations: %d runs, %d ok, %d samples: %s (%.0f s)' % (
            len(runs), sum(r[2] for r in runs), n,
            ', '.join('%s %d' % (a, c) for a, c in zip(LABELS, counts)), time.time() - t0),
            flush=True)
        report['data'] = {'runs': len(runs), 'ok': int(sum(r[2] for r in runs)),
                          'samples': n, 'counts': counts.tolist()}
        keys = [k for k in args.variants.split(',') if k]
        seeds = [int(v) for v in args.seeds.split(',') if v]
        jobs = [(cache, k, sd, out, args.hybrids, CORRIDOR) for k in keys for sd in seeds]
        results = pool.map(variant_job, jobs)
    for key in keys:
        rs = [r for r in results if r['key'] == key]
        for kind in rs[0]['runs']:
            res = [x for r in rs for x in r['runs'][kind]]
            name = '%s %s x%d seeds (val %.0f%%)' % (
                {'net': 'network', 'D': 'D rule start +', 'H': 'H hybrid +'}[kind], key,
                len(rs), 100 * np.mean([r['val_acc'] for r in rs]))
            report['%s_%s' % (kind, key)] = {'text': summary(name, res), 'seeds': rs}
    if args.mirror_study:        # the 2026-11-25 study (results in the docstring)
        for mirror in ('turns', 'all'):
            model, acc, bal, table = fit(runs, mirror, unseen=False)
            res = evaluate(lambda d, m=model: model_policy(m))
            report['mirror_' + mirror] = {'text': summary('mirror ' + mirror, res),
                                          'runs': res}
        ccw = [r for r in runs if r[1] == 'ccw']
        for mirror in ('turns', 'all'):
            model, acc, bal, _ = fit(ccw, mirror, unseen=False)
            res = evaluate(lambda d, m=model: model_policy(m))
            report['ccw_only_' + mirror] = {
                'text': summary('ccw data only, mirror %s' % mirror, res), 'runs': res}
    report['seconds'] = round(time.time() - t0)
    with open(out, 'w') as f:
        json.dump(report, f, indent=1)
    print('done in %.0f s -> %s' % (time.time() - t0, out))


if __name__ == '__main__':
    main()
