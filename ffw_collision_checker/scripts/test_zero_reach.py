#!/usr/bin/env python3
"""Zero-offset reach test: N random near starts, then the shadow-planned zero.

Each trial
  1. right EE to a random pose near the left EE: random direction, distance
     uniform in [--dmin, --dmax] (the minimum keeps the pair clear of a
     collision) in the left EE frame, yaw 90 +- --yaw-jitter about left local z
     (ee_goal_override.py, EE path)
  2. zero: right EE onto the left EE, exactly 90 deg about its local z
     (ee_shadow_move.py: shadow joint plan -> rail -> EE finish)
and prints a summary table. --left-at first moves the left EE (orientation
kept), e.g. near the midline where the right arm can reach it (its shoulder
roll arm_r_joint2 stops at 0).

    python3 test_zero_reach.py                              # 5 trials, left where it is
    python3 test_zero_reach.py --left-at 0.52 0.08 0.72     # left near the midline first
"""
import argparse
import math
import os
import re
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def run(args, label):
    print(f'\n--- {label}: {" ".join(args)}', flush=True)
    p = subprocess.run([sys.executable, '-u'] + args, cwd=HERE, capture_output=True, text=True)
    out = p.stdout + p.stderr
    for line in out.splitlines():
        if re.search(r'^(now|done|goto|move|shadow|  right EE|  largest|executing|refusing|final|stopped)', line):
            print('   ' + line)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--trials', type=int, default=5)
    ap.add_argument('--dmin', type=float, default=0.05, help='min start distance from the left EE [m]')
    ap.add_argument('--dmax', type=float, default=0.10, help='max start distance [m]')
    ap.add_argument('--yaw-jitter', type=float, default=10.0, help='start yaw = 90 +- this [deg]')
    ap.add_argument('--left-at', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                    help='first move the left EE to this world position [m]')
    ap.add_argument('--seed', type=int, default=None)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)

    if a.left_at:
        run(['ee_goal_override.py', '--goto', 'left', *map(str, a.left_at), '--apply'], 'left EE to its spot')

    rows = []
    for k in range(1, a.trials + 1):
        v = rng.normal(size=3)
        v /= np.linalg.norm(v)
        rel = v * rng.uniform(a.dmin, a.dmax)
        yaw = 90.0 + rng.uniform(-a.yaw_jitter, a.yaw_jitter)
        out = run(['ee_goal_override.py', '--apply', '--rel', *[f'{x:.4f}' for x in rel],
                   '--yaw-deg', f'{yaw:.2f}', '--hold', '1'], f'trial {k}: random start')
        m = re.search(r'^done: .*\|d\| ([\d.]+) m', out, re.M)
        d_start = float(m.group(1)) * 1000 if m else float('nan')
        out = run(['ee_shadow_move.py', '--rel', '0', '0', '0', '--yaw-deg', '90', '--apply'],
                  f'trial {k}: zero')
        fm = re.search(r'final error: ([\d.]+) mm, ([\d.]+) deg', out)
        sm = re.search(r'\(seed (\w+),', out)
        ref = re.search(r'^refusing: (.*)$', out, re.M)
        rows.append((k, d_start, float(fm.group(1)) if fm else float('nan'),
                     float(fm.group(2)) if fm else float('nan'),
                     sm.group(1) if sm else '-', 'refused: ' + ref.group(1) if ref else ''))

    print('\n trial | start dist | final error      | seed | note')
    for k, ds, e_mm, e_deg, seed, note in rows:
        print(f' {k:5d} | {ds:7.1f} mm | {e_mm:6.1f} mm {e_deg:5.2f} deg | {seed:>4} | {note}')


if __name__ == '__main__':
    main()
