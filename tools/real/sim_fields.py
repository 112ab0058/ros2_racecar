"""
Windows / Orin: does the corner rule drive fields of other shapes and sizes? (no ROS, no car)

FIELD_REVIEW 5.2 (2026-11-30; Ray 11-28: a method that stops working when the field
changes is a problem). The rule (corner.py, timing predict) set up as orin_auto.sh runs
it: scan memory, camera up to 0.5 m, the measured blind spot of the black walls (partial),
the predicted-path stop with margin 0, stop at the start after `laps` laps. Fields
(field_sim.py):

  school      1.6 m square, island 0.80 m (corridor 0.40 m): the field of 11-11..11-28
  wro_wide    WRO 2026 open challenge: 3 m square, every corridor 1.0 m
  wro_narrow  every corridor 0.6 m
  wro_mix_a   corridors 1.0 / 0.6 / 1.0 / 0.6 (bottom, right, top, left): island 1.4 x 1.8 m
  wro_mix_b   0.6 / 1.0 / 1.0 / 1.0 (the start straight narrow, the island off centre)
  wro_mix_c   1.0 / 1.0 / 0.6 / 0.6
  rect        2.4 x 1.6 m, corridor 0.45 m (long and short straights)
  L           3 x 3 m L, notch 1.2 x 1.2 m, corridor 0.5 m (one corner turns the other way)

Start poses (12 per direction): on the bottom straight 10 / 40 / 70 % of the island's
side past its corner, 3 cm either side of the middle, 4 deg either way. A run is ok when
the rule stops by itself after the laps (state done); else why: crash, too slow, or the
stop reason (too_close, blocked, hold).

    python tools/real/sim_fields.py [out.json] [--fields school,wro_wide] [--laps 3]
        [--workers N] [--direction auto] [--car new|1125] [--speed 0.1]
        [--turn-radius 0.75] [--no-trim]

--car: new (default) = left full lock commanded 0.315 m, 0.362 m driven (firmware of
2026-12-01, floor 12-02); 1125 = the car before it (0.35 m commanded, 0.403 m driven).
--speed (m/s): the rule's and the car's speed (the steering lag in metres grows with it).
school39: the school field with the 39 cm corridors Ray measured (tape, 11-26 / 11-28).
w39 .. w60: the school field's 1.62 m inside with a smaller island, corridors 0.39-0.60 m
(Ray 12-02: the island may shrink; which corridor allows which speed).
--turn-radius (m): small turns, as bc_node's turn_radius (0.75 since 2026-12-04, 0.5
before); --no-trim: straight sent as wz 0 (drifts left) instead of the Driver's learnt
straight trim. The rule and the predicted stop use driven_for at these radii.

2026-11-30 (ccw / cw laps of 12, the true direction; --direction auto gave the same; the
settings then, today's options: --car 1125 --turn-radius 0.5 --no-trim):
  field       before (corner.py of 263d90f)     after (measured corridor, round-the-corner)
  school      10/12 12/12                       10/12 12/12 (20 runs identical, 4 farther off)
  wro_wide    10/12  9/12                       12/12 12/12
  wro_narrow  12/12 12/12                       12/12 12/12
  wro_mix_a    0/12  0/12                       12/12 12/12
  wro_mix_b    9/12 12/12                       12/12 12/12
  wro_mix_c    0/12  1/12                       12/12 12/12
  rect        11/12 11/12                       12/12 12/12
  L            0/12  0/12 (2.4 m L)              4/12  0/12 (the notch corner turns the other
                                                 way: not done, FIELD_REVIEW 5.2)
The school misses are the starts 0.56 m into the straight (the left full lock is wider
than the corridor, C3).
"""
import argparse
import json
import math
import multiprocessing
import os
import sys
import time

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src')
sys.path[:0] = [os.path.join(ROOT, 'wro2026_imitation'), os.path.join(ROOT, 'wro2026_lidar_n10p')]

from wro2026_imitation.corner import (CornerPolicy, DONE, driven_for,  # noqa: E402
                                      straight_trim_start)
from wro2026_imitation.field_sim import (camera as camera_view, Car, Field, l_field,  # noqa: E402
                                         lidar, rect_field, wro_field)
from wro2026_imitation.policy import Driver, STOP  # noqa: E402
from wro2026_imitation.turn_predict import (FULL_LOCK_LEFT, FULL_LOCK_RIGHT,  # noqa: E402
                                            STEER_CMD, STEER_CMD_1125, STEER_CURV,
                                            STEER_CURV_1125)
from wro2026_lidar_n10p.scan_memory import ScanMemory  # noqa: E402

INC = 2.0 * math.pi / 480
FIELDS = {
    'school': lambda: Field(1.6, 0.80),
    'school39': lambda: Field(1.58, 0.80),
    # the school field's inside (1.62 m) with a smaller island: corridor w = (1.62 - island) / 2
    'w39': lambda: Field(1.62, 0.84),
    'w45': lambda: Field(1.62, 0.72),
    'w50': lambda: Field(1.62, 0.62),
    'w55': lambda: Field(1.62, 0.52),
    'w60': lambda: Field(1.62, 0.42),
    'wro_wide': lambda: wro_field((1.0, 1.0, 1.0, 1.0)),
    'wro_narrow': lambda: wro_field((0.6, 0.6, 0.6, 0.6)),
    'wro_mix_a': lambda: wro_field((1.0, 0.6, 1.0, 0.6)),
    'wro_mix_b': lambda: wro_field((0.6, 1.0, 1.0, 1.0)),
    'wro_mix_c': lambda: wro_field((1.0, 1.0, 0.6, 0.6)),
    'rect': lambda: rect_field(2.4, 1.6, 0.45),
    'L': lambda: l_field(3.0, 3.0, 1.2, 1.2, 0.5),
}
POSES = [(d, f, la, h) for d in ('ccw', 'cw') for f in (0.1, 0.4, 0.7)
         for la in (-0.03, 0.03) for h in (-4.0, 4.0)]
# car: (Car keyword arguments, commanded left full-lock radius m, the measured steering
# table the rule knows: commanded -> driven curvature)
CARS = {'new': ({}, FULL_LOCK_LEFT, (STEER_CMD, STEER_CURV)),
        '1125': ({'driven': STEER_CURV_1125, 'driven_cmd': STEER_CMD_1125}, FULL_LOCK_RIGHT,
                 (STEER_CMD_1125, STEER_CURV_1125))}


def drive(field, direction, start, lat, head, seed, laps, rule_direction=None,
          car_name='new', speed=0.1, turn_radius=0.75, trim=True):
    """Drive the rule; return a dict (ok, why, laps, clearance, corners, where it ended)."""
    car_kw, left, table = CARS[car_name]
    driven = driven_for(turn_radius, FULL_LOCK_RIGHT, left, trimmed=trim, table=table)
    car = Car(*field.start_pose(direction, start, lat, head), **car_kw)
    x0, y0, yaw0 = car.x, car.y, car.yaw
    policy = CornerPolicy(rule_direction or direction, timing='predict', stop_after_laps=laps,
                          driven=driven, speed=speed)
    driver = Driver(policy, speed, turn_radius, stop_margin=0.0,
                    full_turn_radius=FULL_LOCK_RIGHT,
                    full_turn_radius_left=left, predict=True, driven=driven,
                    straight_trim=straight_trim_start(table) if trim else None)
    mem = ScanMemory()
    rng = np.random.default_rng(seed)
    lap_time = max(50.0 * 0.1 / speed, 1.5 * field.centre_line() / speed)
    dt, t, vx, wz, turned, last, clear = 0.02, 0.0, 0.0, 0.0, 0.0, car.yaw, 9.0
    why = 'too slow'
    while t < (laps + 0.5) * lap_time:
        if int(round(t / dt)) % 5 == 0:
            driver.on_odom(t, car.x, car.y, car.yaw, vx, vx * car.curv)
            mem.on_odom(car.x, car.y, car.yaw)
            mem.add_camera(t, camera_view(field, car, rng=rng, max_range=0.5), 0.0, INC)
            r = lidar(field, car, rng=rng, partial=True)
            r, remembered = mem.on_scan(t, r, 0.0, INC)
            driver.on_scan(t, r, 0.0, INC, remembered, mem.filled_by_side_camera)
            vx, wz, decision, reason = driver.command(t)
            if decision == STOP:
                why = 'done' if policy.state == DONE else reason
                break
        car.step(vx, wz, dt)
        turned += car.yaw - last
        last = car.yaw
        clear = min(clear, field.clearance(car.x, car.y, car.yaw))
        if clear < 0:
            why = 'crash'
            break
        t += dt
    ahead = (car.x - x0) * math.cos(yaw0) + (car.y - y0) * math.sin(yaw0)
    return {'ok': why == 'done' and abs(turned) > (laps - 0.25) * 2 * math.pi,
            'why': why, 'laps': round(abs(turned) / (2 * math.pi), 2),
            'clear': round(float(clear), 3), 'corners': policy.corners,
            'direction': policy.direction, 'end_ahead': round(ahead, 3),
            'end_xy': (round(car.x, 2), round(car.y, 2)), 'seconds': round(t, 1)}


def job(args):
    """One field x pose (for the process pool)."""
    name, k, laps, rule_direction, car, speed, radius, trim = args
    field = FIELDS[name]()
    d, f, la, h = POSES[k]
    side = field.island_pts[:, 0].max() - field.island_pts[:, 0].min()
    out = drive(field, d, f * side, la, h, 100 + k, laps, rule_direction, car, speed,
                radius, trim)
    out.update(field=name, dir=d, start=round(f * side, 2), lat=la, head=h)
    return out


def summary(name, runs):
    """One line per field: laps completed per direction, and why the others failed."""
    parts = []
    for d in ('ccw', 'cw'):
        rs = [r for r in runs if r['dir'] == d]
        bad = {}
        for r in rs:
            if not r['ok']:
                bad[r['why']] = bad.get(r['why'], 0) + 1
        parts.append('%s %2d/%2d%s' % (d, sum(r['ok'] for r in rs), len(rs),
                                      (' (' + ', '.join('%s %d' % kv for kv in bad.items())
                                       + ')') if bad else ''))
    clear = [r['clear'] for r in runs if r['ok']]
    text = '%-11s %s; closest %s m' % (name, '   '.join(parts),
                                         '%.3f' % min(clear) if clear else '-')
    print(text, flush=True)
    return text


def main():
    """Entry point (see the module docstring)."""
    ap = argparse.ArgumentParser()
    ap.add_argument('out', nargs='?', default='sim_fields.json')
    ap.add_argument('--fields', default=','.join(FIELDS))
    ap.add_argument('--laps', type=int, default=3)
    ap.add_argument('--direction', default=None,
                    help="the rule's direction: default the true one; 'auto' finds it")
    ap.add_argument('--workers', type=int, default=0,
                    help='processes (default: CPU count - 1)')
    ap.add_argument('--car', default='new', choices=sorted(CARS))
    ap.add_argument('--speed', type=float, default=0.1)
    ap.add_argument('--turn-radius', type=float, default=0.75,
                    help='small turns (m), as bc_node (0.5 before 2026-12-04)')
    ap.add_argument('--no-trim', action='store_true',
                    help='straight sent as wz 0 (before 2026-12-04)')
    a = ap.parse_args()
    if not a.speed > 0.0:
        ap.error('--speed must be > 0')
    if not a.turn_radius >= FULL_LOCK_RIGHT:
        ap.error('--turn-radius must be >= %.2f m (the firmware turns right no tighter)'
                 % FULL_LOCK_RIGHT)
    names = [n for n in a.fields.split(',') if n]
    jobs = [(n, k, a.laps, a.direction, a.car, a.speed, a.turn_radius, not a.no_trim)
            for n in names for k in range(len(POSES))]
    t0 = time.time()
    with multiprocessing.Pool(a.workers or max(1, (os.cpu_count() or 2) - 1)) as pool:
        runs = pool.map(job, jobs)
    report = {'laps': a.laps, 'direction': a.direction or 'true one', 'car': a.car,
              'speed': a.speed, 'turn_radius': a.turn_radius, 'trim': not a.no_trim,
              'fields': {}}
    for n in names:
        rs = [r for r in runs if r['field'] == n]
        report['fields'][n] = {'text': summary(n, rs), 'runs': rs}
    report['seconds'] = round(time.time() - t0)
    with open(a.out, 'w') as f:
        json.dump(report, f, indent=1)
    print('done in %.0f s -> %s' % (time.time() - t0, a.out))


if __name__ == '__main__':
    main()
