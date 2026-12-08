"""
Train the imitation network from dataset.npz files. Reads files only, no motors.

    ros2 run wro2026_imitation bc_train ~/r550_map/*/dataset.npz -o ~/r550_map/model.npz

Mirroring (--mirror): a left-right mirrored copy of the training data doubles it. The car
does not steer the same both ways (2026-11-25: full lock drives 0.403 m to the left and
0.292 m to the right, a 0.5 m turn 0.496 / 0.373 m; the firmware steers the right front
wheel and the linkage turns the left one about 1.2x as far both ways), so mirrored samples
teach one side the other side's timing. 2-D sim
(tools/real/sim_bc.py, 2026-11-25, corner rule as teacher, 24 new start poses, 3 laps):
none ccw 8/12 cw 12/12, turns (left / straight / right only) 3/12 and 11/12, all 0/12 and
11/12. Default 'none': record both directions instead.

Memory dropout (--memory-dropout, 2026-11-29): for that share of the training scans a
copy is added with the points the scan memory or the camera filled in (dataset 'filled')
removed again, all of them or one side's, with the same label (what the rule did knowing
the walls). Right after the start the memory is empty and the black island beside the
car is not seen at all; on 2026-11-28 the network took that for a corner and went to
full lock before moving. Together with the unseen inputs (features.py) it learns that
not seeing a wall is not the same as open space. Default 0 since 2026-11-30: the 2-D
sim (tools/real/sim_bc.py) drove worse with it (first ccw corner ~8 cm late), so the
start is left to the rule instead (bc_node rule_start, option D).

Curvature (--curvature, 2026-12-04): the car's curvature at each scan (dataset
'curvature', bc_extract) as one more input (features.with_curvature); 'auto' (default)
uses it when any dataset has it and leaves out those without (runs without odometry,
listed as a WARNING); until 2026-12-06 one such run turned it off for all (code review).
Without it the 2-D sim network could not follow the corner rule of 2026-12-04 clockwise
(0 of 24) and left full locks mid-turn (features.py).
"""
import argparse
import os
import sys
import time

import numpy as np

from .dataset import block_split
from .extract import HAND, NETWORK, RULE
from .features import (BIN_DEG, FULL_LEFT, FULL_RIGHT, HALF_FOV_DEG, K_SCALE, LABELS,
                       MAX_RANGE, mirror, N_INPUTS, N_INPUTS_K, scan_features, with_curvature)
from .model import balanced_accuracy, confusion, MLP, train

N_CLASSES = len(LABELS)


SIDES_DEG = ((60.0, 120.0), (240.0, 300.0))    # beside the car, as /scan (0 = front, CCW)


def memory_dropped(ranges, filled, rng, share, where='all'):
    """
    Return (copies of a share of the scans with filled beams removed again, which rows).

    Each copy loses its filled beams (memory or camera) on both sides or only on one side
    (left = 0-180 deg, right = 180-360 deg, as /scan), picked at random; those beams become
    inf (no return), as right after the start. where='sides': only the filled beams beside
    the car (SIDES_DEG), the part the lidar cannot see at the start; the memory ahead, which
    tells where the island ends, stays (2026-11-29: removing everything made the 2-D sim
    student turn about 8 cm late at the first counter-clockwise corner).
    """
    rows = np.nonzero(rng.random(len(ranges)) < share)[0]
    out = np.array(ranges[rows], dtype=np.float32, copy=True)
    n = out.shape[1]
    deg = np.arange(n) * 360.0 / n
    left = deg < 180.0
    sides = np.zeros(n, dtype=bool)
    for lo, hi in SIDES_DEG:
        sides |= (deg >= lo) & (deg <= hi)
    for i, row in enumerate(rows):
        gone = np.asarray(filled[row], dtype=bool).copy()
        if where == 'sides':
            gone &= sides
        side = rng.integers(0, 3)               # 0 both sides, 1 left only, 2 right only
        if side == 1:
            gone &= left
        elif side == 2:
            gone &= ~left
        out[i, gone] = np.inf
    return out, rows


def picked(d, source):
    """
    Return which samples of a dataset the source trains on.

    'all' = Ray and the rule, never the network's own driving (extract NETWORK: learning
    from it would feed its mistakes back; until 2026-12-04 it counted as the rule's).
    """
    src = d['source'] if 'source' in d.files else np.full(len(d['label']), HAND)
    if source == 'all':
        return src != NETWORK
    return src == (HAND if source == 'hand' else RULE)


def curvature_split(paths, source='all'):
    """Return (with, without): the datasets with samples of the source, by curvature."""
    have, lack = [], []
    for path in paths:
        with np.load(path) as d:
            if picked(d, source).any():
                (have if 'curvature' in d.files else lack).append(path)
    return have, lack


def load(paths, source='all', dropout=0.0, seed=0, where='all', curvature=False):
    """
    Return (inputs, labels, train mask, validation mask, driving, scan topics, val_dropped).

    curvature: append the curvature input (features.with_curvature; every dataset needs it).

    driving has one row (speed, turn radius, full lock right, full lock left) per
    recording, that source's when the dataset keeps it (stats_hand / stats_rule); nan
    where not stored. source: 'all', 'hand' (Ray drove) or 'rule' (the corner rule drove).
    dropout: memory dropout share (module docstring); the copies are training rows;
    where: 'all' filled beams or only 'sides' (memory_dropped).
    val_dropped: (inputs, labels) of the validation scans with all filled beams removed,
    to report how the network does with an empty memory (None without 'filled').
    """
    rng = np.random.default_rng(seed)
    xs, ys, tr, va, driving, topics = [], [], [], [], [], set()
    vx, vy = [], []
    for path in paths:
        with np.load(path) as d:
            pick = picked(d, source)
            if not pick.any():
                continue
            is_train, is_val = block_split(d['t'])
            ranges, label = d['ranges'][pick], d['label'][pick].astype(int)
            curv = d['curvature'][pick] if curvature else None
            xs.append(_inputs(ranges, curv))
            ys.append(label)
            tr.append(is_train[pick])
            va.append(is_val[pick])
            if 'filled' in d.files:
                filled = d['filled'][pick]
                if dropout > 0.0:
                    train_rows = np.nonzero(is_train[pick])[0]
                    copies, rows = memory_dropped(ranges[train_rows], filled[train_rows], rng,
                                                  dropout, where)
                    if len(rows):
                        xs.append(_inputs(copies, _rows(curv, train_rows[rows])))
                        ys.append(label[train_rows][rows])
                        tr.append(np.ones(len(rows), dtype=bool))
                        va.append(np.zeros(len(rows), dtype=bool))
                val_rows = np.nonzero(is_val[pick])[0]
                empty = np.array(ranges[val_rows], dtype=np.float32, copy=True)
                empty[filled[val_rows]] = np.inf
                vx.append(_inputs(empty, _rows(curv, val_rows)))
                vy.append(label[val_rows])
            own = 'stats_' + source
            driving.append([float(v) for v in d[own]] if own in d.files else
                           [float(d[name]) if name in d.files else np.nan
                            for name in ('speed', 'turn_radius', 'full_turn_radius',
                                         'full_turn_radius_left')])
            topics.add(str(d['scan_topic']) if 'scan_topic' in d.files else '/scan')
    if not xs:
        return None
    val_dropped = (np.concatenate(vx), np.concatenate(vy)) if vx else None
    return (np.concatenate(xs), np.concatenate(ys), np.concatenate(tr), np.concatenate(va),
            np.array(driving), sorted(topics), val_dropped)


def _inputs(ranges, curv=None):
    """Return the network inputs of scans: scan_features, then the curvature if given."""
    x = scan_features(ranges)
    return x if curv is None else with_curvature(x, curv)


def _rows(values, rows):
    """Return values[rows], or None for no values."""
    return None if values is None else values[rows]


def recorded(values, name):
    """Return the median of a driving value over the recordings, or None if none stored it."""
    v = values[np.isfinite(values)]
    if not len(v):
        print('%s: not in the datasets; bc_node will need it as a parameter' % name)
        return None
    if v.max() > 1.1 * v.min():
        print('WARNING: %s differs between recordings: %s'
              % (name, ', '.join('%.3f' % a for a in v)))
    return float(np.median(v))


def class_weights(y, n=N_CLASSES):
    """Return one weight per sample so that every class counts the same in total."""
    counts = np.maximum(np.bincount(y, minlength=n), 1)
    return (len(y) / (np.count_nonzero(np.bincount(y, minlength=n)) * counts))[y]


def mirrored(x, y, how):
    """Return the mirrored copies to add ('none', 'turns' = no full lock, 'all')."""
    if how == 'none':
        return x[:0], y[:0]
    pick = np.ones(len(y), dtype=bool) if how == 'all' else ~np.isin(y, (FULL_LEFT, FULL_RIGHT))
    return mirror(x[pick], y[pick])


def report(name, model, x, y):
    """Print accuracy and balanced accuracy, and return the confusion table."""
    table = confusion(y, model.predict(x), n=N_CLASSES)
    print('%-22s accuracy %5.1f %%   balanced %5.1f %%   (%d samples)'
          % (name, 100.0 * table.trace() / max(table.sum(), 1),
             100.0 * balanced_accuracy(table), table.sum()))
    return table


def main(argv=None):
    """Entry point."""
    ap = argparse.ArgumentParser(description='Train the imitation network.')
    ap.add_argument('datasets', nargs='+', help='dataset.npz files from bc_extract')
    ap.add_argument('-o', '--output', required=True, help='model file to write (.npz)')
    ap.add_argument('--hidden', default='32,16', help='hidden layer sizes')
    ap.add_argument('--epochs', type=int, default=300)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--source', choices=('all', 'hand', 'rule'), default='all',
                    help='whose driving to learn: Ray (hand), the corner rule, or both')
    ap.add_argument('--memory-dropout', type=float, default=0.0,
                    help='share of training scans copied with the filled (memory / camera) '
                         'beams removed, as right after the start (default 0: in the 2-D '
                         'sim it made the first ccw corner late, 2026-11-30)')
    ap.add_argument('--memory-dropout-where', choices=('all', 'sides'), default='all',
                    help='remove all filled beams, or only those beside the car')
    ap.add_argument('--mirror', choices=('none', 'turns', 'all'), default='none',
                    help='mirrored copies: none (default; the car steers unlike both ways), '
                         'turns = left / straight / right only, all')
    ap.add_argument('--curvature', choices=('auto', 'on', 'off'), default='auto',
                    help="the car's curvature as one more input (2026-12-04); auto = when "
                         'any dataset has it, leaving out those without')
    args = ap.parse_args(argv)

    datasets = list(args.datasets)
    have, missing = curvature_split(datasets, args.source)
    curvature = args.curvature == 'on' or (args.curvature == 'auto' and bool(have))
    if missing and curvature:
        print('%s: %d of %d datasets have no curvature (bc_extract them again; runs without '
              '/odometry/filtered cannot have it)%s: %s%s'
              % ('ERROR' if args.curvature == 'on' else 'WARNING', len(missing),
                 len(have) + len(missing), '' if args.curvature == 'on' else '; left out',
                 ', '.join(missing[:5]), ' ...' if len(missing) > 5 else ''))
        if args.curvature == 'on':
            return 1
        datasets = [p for p in datasets if p not in missing]
    elif missing and args.curvature == 'auto':
        print('WARNING: no dataset has the curvature: the network gets no curvature input')
    print('curvature input: %s' % ('yes' if curvature else 'no'))
    loaded = load(datasets, args.source, args.memory_dropout, args.seed,
                  args.memory_dropout_where, curvature)
    if loaded is None:
        print('no samples of source %s in these datasets' % args.source)
        return 1
    x, y, is_train, is_val, driving, topics, val_dropped = loaded
    counts = np.bincount(y, minlength=N_CLASSES)
    print('samples: %d (%s) from %d recording(s): %s' % (
        len(y), args.source, len(driving), ', '.join(
            '%s %d' % (name, c) for name, c in zip(LABELS, counts))))
    if len(topics) > 1:
        print('WARNING: the recordings used different scan topics: %s' % ', '.join(topics))
    speed = recorded(driving[:, 0], 'speed')
    radius = recorded(driving[:, 1], 'turn radius')
    full = recorded(driving[:, 2], 'full-lock radius (right)')
    full_left = recorded(driving[:, 3], 'full-lock radius (left)')
    if not is_train.any() or not is_val.any():
        print('not enough data to split into training and validation')
        return 1
    x_val, y_val = x[is_val], y[is_val]
    x_tr, y_tr = x[is_train], y[is_train]
    x_m, y_m = mirrored(x_tr, y_tr, args.mirror)
    x_tr, y_tr = np.concatenate([x_tr, x_m]), np.concatenate([y_tr, y_m])
    print('split by time: train %d (+ %d mirrored, %s), validation %d'
          % (is_train.sum(), len(y_m), args.mirror, is_val.sum()))

    hidden = tuple(int(v) for v in args.hidden.split(','))
    n_in = N_INPUTS_K if curvature else N_INPUTS
    model = MLP(n_in, hidden=hidden, n_out=N_CLASSES, seed=args.seed)
    epoch, loss = train(model, x_tr, y_tr, x_val, y_val, epochs=args.epochs, seed=args.seed,
                        sample_weight=class_weights(y_tr), val_weight=class_weights(y_val))
    print('network %d-%s-%d, %d parameters; best epoch %d, validation loss %.3f'
          % (n_in, '-'.join(str(h) for h in hidden), N_CLASSES, model.n_parameters(),
             epoch, loss))

    seen = np.bincount(y_val, minlength=N_CLASSES)
    print('always guess the most common class: %.1f %%; balanced %.1f %%'
          % (100.0 * seen.max() / len(y_val), 100.0 / max(np.count_nonzero(seen), 1)))
    report('train', model, x_tr, y_tr)
    table = report('validation', model, x_val, y_val)
    if val_dropped is not None and len(val_dropped[1]):
        report('validation, no memory', model, *val_dropped)
    print('validation table (rows: what the driver did, columns: what the network chose)')
    print('%11s' % '' + ''.join('%11s' % name for name in LABELS))
    for name, row in zip(LABELS, table):
        print('%11s' % name + ''.join('%11d' % v for v in row))

    model.save(args.output, half_fov_deg=HALF_FOV_DEG, bin_deg=BIN_DEG, max_range=MAX_RANGE,
               labels=LABELS, hidden=hidden, speed=speed, turn_radius=radius,
               full_turn_radius=full, full_turn_radius_left=full_left,
               scan_topics=topics, source=args.source,
               mirror=args.mirror, samples=int(len(y)), unseen=True,
               curvature=bool(curvature), k_scale=K_SCALE,
               memory_dropout=float(args.memory_dropout),
               memory_dropout_where=args.memory_dropout_where,
               val_accuracy=float(table.trace() / max(table.sum(), 1)),
               val_balanced=float(balanced_accuracy(table)),
               trained=time.strftime('%Y-%m-%d %H:%M'),
               datasets=[os.path.basename(os.path.dirname(os.path.abspath(p)))
                         for p in datasets])
    print('saved %s' % args.output)
    return 0


if __name__ == '__main__':
    sys.exit(main())
