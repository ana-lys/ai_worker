#!/usr/bin/env python3
"""Replay the PRODUCTION stop rules off the recorded pushes, so the catch / false-stop
numbers belong to the rules as implemented (peg_hole_teach.py), not to a re-invention.

Rules replayed (identical constants from peg_hole_teach.py):
  j7 stall   : ema = 0.9*ema + 0.1*dI over the left joints; over = |ema| / [120]*6 + [200];
               leaky accumulator acc += dt while over.max() > 1, -= 0.5*dt otherwise;
               fires when acc > 0.7 (gated by cmd_depth >= --stop-after) or |dI7| > --hard-j7.
  edge (right): EdgeForce.axial math (load-cell K, EFF_TO_A, SIGMA-weighted J^T LS at
               right_peg_site) -> component along the peg axis; reference = median of the
               last 30 above-rim samples; hard (--hard-edge N) at ANY depth; soft
               (--edge-force N for hold s) only inside `band` below ON_TOP.
  blocked    : BlockDetector (real descent vs the command `delay` s back).

The recorded `cmd_r_z` / `height_m` give the commanded and real peg heights, so the
cmd-vs-real lag the rules rely on is reproduced from the data rather than guessed.
"""
import argparse, glob, json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from friction_end_replay import ArmForce, RJ, LJ

CTRL_DT = 0.01                      # phs.CTRL_DT
STALL = np.array([120.0] * 6 + [200.0])
BAND = 0.006                        # EdgeForce.band
HOLD = 0.1                          # EdgeForce.hold


def load(path):
    z = np.load(path, allow_pickle=True)
    cols = [str(c) for c in z["columns"]]
    meta = json.loads(str(z["meta"]))
    return z, {c: i for i, c in enumerate(cols)}, meta


def depth(z, C, key):
    """Insertion depth [m] from a world-z column (TOP - z): push is along the hole axis."""
    return float(z["top"]) - z["data"][:, C[key]]


def replay(path, rf, thr, hard, stop_after, hard_j7=450.0, acc_thr=0.7):
    z, C, meta = load(path)
    D = z["data"]
    top = float(meta["top_m"])
    s_real = D[:, C["height_m"]]
    ph = D[:, C["phase"]].astype(int)
    # push rows: phases named push / push_hold (names come in meta['phases'] order)
    names = [str(p) for p in z["phases"]]
    push_ids = [i for i, n in enumerate(names) if n in ("push", "push_hold")]
    rows = np.where(np.isin(ph, push_ids))[0]
    if len(rows) < 10:                                   # edge cases: stopped almost at once
        rows = np.arange(len(s_real))
    qr = D[:, [C["pos_" + n] for n in RJ]]
    ql = D[:, [C["pos_" + n] for n in LJ]]
    eff_r = D[:, [C["eff_" + n] for n in RJ]]
    eff_l = D[:, [C["eff_" + n] for n in LJ]]
    lift = D[:, C["pos_lift_joint"]]
    # commanded depth comes from FK of the commanded joints to the peg site: cmd_r_z is an
    # absolute pose in a different frame, so differencing it against height_m is meaningless.
    s_cmd = rf.site_z(D[:, [C["cmd_" + n] for n in RJ]], D[:, C["cmd_lift_joint"]])
    d_real, d_cmd = top - s_real, s_cmd[rows[0]] - s_cmd

    # --- left-arm j7 stall rule -------------------------------------------------
    # baseline: production captures it as the mean effort over the 0.5 s `held`
    # inside the pre_push phase (left arm still, peg at ON_TOP), so use those rows —
    # NOT an above-rim window, which re-introduces the per-episode drift the live
    # baseline cancels (it inflated clean acc_max from 0.35 to 1.57 on 20261004_023307).
    if "pre_push" in names:
        base_rows = np.where(ph == names.index("pre_push"))[0]
    else:
        base_rows = np.array([], int)
    if len(base_rows) == 0:
        base_rows = rows[s_real[rows] > top + 0.0005]
    if len(base_rows) == 0:
        base_rows = np.arange(0, min(60, len(s_real)))
    e0 = eff_l[base_rows].mean(axis=0)
    ema = np.zeros(7)
    acc, acc_max = 0.0, 0.0
    stall_hit, stall_at = None, np.nan
    for r in rows:
        dI = eff_l[r] - e0
        ema = 0.9 * ema + 0.1 * dI
        over = np.abs(ema) / STALL
        acc = max(0.0, acc + (CTRL_DT if over.max() > 1.0 else -0.5 * CTRL_DT))
        acc_max = max(acc_max, acc)
        if (acc > acc_thr and d_cmd[r] >= stop_after) or abs(dI[6]) > hard_j7:
            stall_hit, stall_at = int(np.argmax(over)) + 1, d_real[r]
            break

    # --- right-arm axial force (EdgeForce math) ---------------------------------
    F = rf.force(qr[rows], lift[rows], eff_r[rows])
    fax = F[:, 0]                                        # peg-axis component
    # reference from the same pre_push baseline rows production uses (those rows are NOT
    # in `rows`, so the force there is evaluated separately)
    Fb = rf.force(qr[base_rows], lift[base_rows], eff_r[base_rows])
    ref = float(np.median(Fb[:, 0])) if len(base_rows) else float(np.median(fax[:5]))
    exc = -(fax - ref)                                   # positive = push-back
    inband = s_real[rows] < top - BAND
    armed = d_cmd[rows] >= stop_after
    soft_hit = hard_hit = False
    soft_at = hard_at = np.nan
    since = None
    for i, r in enumerate(rows):
        if exc[i] > hard:
            hard_hit, hard_at = True, d_real[r]
            break
        if not inband[i]:
            since = None
            continue
        if exc[i] > thr:
            since = since if since is not None else r
            if (r - since + 1) * CTRL_DT >= HOLD:       # n samples, so +1 (was off by one)
                if armed[i]:
                    soft_hit, soft_at = True, d_real[r]
                    break
        else:
            since = None
    return dict(dmax=float(np.max(np.abs(ema))) if False else None,
                acc_max=acc_max, stall_hit=stall_hit, stall_at=stall_at,
                exc_max=float(exc.max()), exc_at=float(d_real[rows][int(np.argmax(exc))]),
                soft_hit=soft_hit, soft_at=soft_at, hard_hit=hard_hit, hard_at=hard_at,
                deepest=float(d_real[rows].max()), cmd_deepest=float(d_cmd[rows].max()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("--edge-force", type=float, default=4.0)
    ap.add_argument("--hard-edge", type=float, default=25.0)
    ap.add_argument("--stop-after", type=float, default=0.015)
    ap.add_argument("--hard-j7", type=float, default=450.0)
    ap.add_argument("--acc", type=float, default=0.7)
    a = ap.parse_args()
    rf = ArmForce("right_peg_site", RJ)
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "recordings/peg_hole_teach", a.session)
    rows = []
    for p in sorted(glob.glob(os.path.join(d, "episode_*.npz"))):
        _, _, meta = load(p)
        res = replay(p, rf, a.edge_force, a.hard_edge, a.stop_after, a.hard_j7, a.acc)
        res["status"] = meta["status"]
        res["n"] = meta["episode"]
        rows.append(res)
    rows.sort(key=lambda r: r["n"])
    print(f"{len(rows)} pushes  (edge-force {a.edge_force} N, hard-edge {a.hard_edge} N, "
          f"stop-after {a.stop_after * 1000:.0f} mm)\n")
    print(f"{'ep':>3} {'status':<11} {'deep':>6} {'accMax':>7} {'stall':>6} {'excMax':>7} "
          f"{'@mm':>5} {'soft':>5} {'hard':>5}")
    for r in rows:
        print(f"{r['n']:>3} {r['status']:<11} {r['deepest'] * 1000:>6.1f} {r['acc_max']:>7.2f} "
              f"{(str(r['stall_hit']) if r['stall_hit'] else '-'):>6} {r['exc_max']:>7.1f} "
              f"{r['exc_at'] * 1000:>5.0f} {('Y' if r['soft_hit'] else '-'):>5} "
              f"{('Y' if r['hard_hit'] else '-'):>5}")
    ok = [r for r in rows if r["status"] == "ok"]
    bad = [r for r in rows if r["status"] != "ok"]
    def n(R, k):
        return sum(1 for r in R if r[k])
    print(f"\n{'channel':<10} {'clean fire':>12} {'non-ok catch':>14}")
    for k, lab in (("stall_hit", "j7 stall"), ("soft_hit", "edge soft"),
                   ("hard_hit", "edge hard")):
        print(f"{lab:<10} {n(ok, k):>8}/{len(ok):<3} {n(bad, k):>10}/{len(bad):<3}")
    print(f"{'ANY (OR)':<10} {sum(1 for r in ok if r['stall_hit'] or r['soft_hit'] or r['hard_hit']):>8}/{len(ok):<3} "
          f"{sum(1 for r in bad if r['stall_hit'] or r['soft_hit'] or r['hard_hit']):>10}/{len(bad):<3}")
    print(f"acc_max  clean: med {np.median([r['acc_max'] for r in ok]):.2f}  "
          f"p90 {np.percentile([r['acc_max'] for r in ok], 90):.2f}  "
          f"max {max(r['acc_max'] for r in ok):.2f}")
    print(f"exc_max  clean: med {np.median([r['exc_max'] for r in ok]):.1f}  "
          f"p90 {np.percentile([r['exc_max'] for r in ok], 90):.1f}  "
          f"max {max(r['exc_max'] for r in ok):.1f} N")


if __name__ == "__main__":
    main()
