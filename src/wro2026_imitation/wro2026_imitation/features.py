"""
Lidar scan -> input vector of the imitation network. Pure numpy, no ROS.

Training and driving call the same code, so the network sees identical inputs.

Only the front field of view is used (+-110 deg). The sectors masked for our own
car (168-243 deg, wro2026_lidar_n10p) lie behind it, so they cannot leak into the
input, and the vector stays exactly left-right symmetric, which mirroring needs.

Two halves since 2026-11-29: the closest return per bin, then the share of beams in the
bin without any return ("unseen"). Before, a beam without a return counted as far away,
so a side the lidar cannot see looked exactly like open space: on 2026-11-28 the network
went to full lock before it moved (both directions) because the island right beside the
start had no points yet (black wall closer than ~0.47 m, scan memory still empty) and
that looked like the island ending at a corner (LOGBOOK 11-28). Models trained before
take the first half only (scan_features(..., unseen=False)).
"""
from functools import lru_cache

import numpy as np

HALF_FOV_DEG = 110.0
BIN_DEG = 5.0
N_BINS = int(round(2 * HALF_FOV_DEG / BIN_DEG))
N_INPUTS = 2 * N_BINS   # closest return per bin + share of beams without a return
MAX_RANGE = 3.0     # m; farther returns and beams without a return count as this

LEFT, STRAIGHT, RIGHT = 0, 1, 2
# full lock (2026-11-25): the corner technique needs it, so the network learns it too.
# Same numbers as corner.py and bc/decision (3 full left, 4 full right).
FULL_LEFT, FULL_RIGHT = 3, 4
LABELS = ('left', 'straight', 'right', 'full_left', 'full_right')
LABELS_3 = LABELS[:3]       # models trained before 2026-11-25 (no full lock)
# mirror image of each label
SWAP = np.array([RIGHT, STRAIGHT, LEFT, FULL_RIGHT, FULL_LEFT])


@lru_cache(maxsize=4)
def bin_beams(n_beams):
    """
    Return the beam indices of each bin; bin 0 is at -110 deg (car's right).

    ROS angles grow counter-clockwise, so positive angles are on the car's left
    and use the upper half of the vector. A beam exactly at 0 deg goes to both
    middle bins, which keeps the two halves mirror images of each other.
    """
    bins = [[] for _ in range(N_BINS)]
    half = N_BINS // 2
    for k in range(n_beams):
        deg = k * 360.0 / n_beams
        theta = deg if deg <= 180.0 else deg - 360.0
        slot = int(abs(theta) // BIN_DEG)
        if slot >= half:
            continue
        if theta >= 0.0:
            bins[half + slot].append(k)
        if theta <= 0.0:
            bins[half - 1 - slot].append(k)
    return tuple(tuple(b) for b in bins)


def scan_features(ranges, unseen=True):
    """
    Return one row of values in 0..1 for each scan (input: 1-D or 2-D).

    First N_BINS values: the closest obstacle in that bin divided by MAX_RANGE; a beam
    without a return (inf) counts as far away. With unseen (default), N_BINS more: the
    share of the bin's beams without a return, so "nothing seen" differs from "open".
    unseen=False gives the N_BINS inputs of models trained before 2026-11-29.
    """
    raw = np.atleast_2d(np.asarray(ranges, dtype=np.float32))
    seen = np.isfinite(raw)
    r = np.where(seen, raw, MAX_RANGE)
    r = np.clip(r, 0.0, MAX_RANGE) / MAX_RANGE
    bins = bin_beams(r.shape[1])
    x = np.stack([r[:, list(beams)].min(axis=1) for beams in bins], axis=1)
    if not unseen:
        return x
    u = np.stack([1.0 - seen[:, list(beams)].mean(axis=1) for beams in bins], axis=1)
    return np.concatenate([x, u.astype(x.dtype)], axis=1)


def mirror(x, y):
    """
    Return left-right mirrored copies: reversed inputs, left and right labels swapped.

    With both halves (N_INPUTS columns) each half is reversed on its own.
    """
    x = np.atleast_2d(x)
    if x.shape[1] == N_INPUTS:
        m = np.concatenate([x[:, :N_BINS][:, ::-1], x[:, N_BINS:][:, ::-1]], axis=1)
    else:
        m = x[:, ::-1]
    return m, SWAP[np.asarray(y)]
