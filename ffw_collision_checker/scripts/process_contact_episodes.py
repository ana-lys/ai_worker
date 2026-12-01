#!/usr/bin/env python3
"""Post-process contact_force_episodes.py recordings for the gravity / J^T F fit.

Per episode (raw recordings are not modified; output -> recordings_processed/<episode>.csv):

  1. Trim to the contact: from PRE_FRAMES load-cell frames before the pad is first
     touched to the first frame after the force has dropped off on the way back.
     Onset / drop are detected on the pushed cell (0.5 N, spike-filtered).

  2. Force as a 3-D vector in base_link -- the force ON THE ROBOT (the pad pushing the
     ball back), with a pad-tilt model: each pad is a cantilever strain gauge whose face
     tilts by theta = 1.5 * delta / L as it deflects (end-loaded cantilever), where delta
     is the ball's measured travel past first contact and L the beam length from its
     fixed end to the pad centre. The face (and the frictionless-ball contact force)
     rotates about  beam_dir x push_axis  (beam_dir = direction from the beam's fixed end
     towards the pad, marker frame). With no L given, the force stays pure-axis.

  Magnitude = the pushed cell's reading (bending-beam cells read the load normal to the
  beam, which tilts with the face). Sensor-1 bit-error spikes (lone jumps, multiples of
  ~51.37 N) are removed with a 3-sample median on fresh load-cell samples.

Output columns: t, js_stamp, phase, level, static, F (N, load-cell magnitude), defl_mm, then
three versions of the pad-bend model, each with the same set:
  F{x,y,z}<s>    force vector (direction u = F_vec / F; tilt = angle to F_vec_axis)
  cp<s>_{x,y,z}  contact point on the ball = ball centre - R*u
  <s> = ""      main estimate: --bend-scale (default 0.5) x the modelled tilt
        "_full" 100% of the modelled tilt (upper bound)
        "_axis" no bend: pure push axis
then the arm's q/qd/eff. Everything in base_link; forces are the force ON the robot.

  .venv/bin/python process_contact_episodes.py                 # all episodes, pure-axis force
  .venv/bin/python process_contact_episodes.py --cell 1:L=0.12:beam=0,0,-1   # Y/Z cell 12 cm beam hanging down
"""
import argparse
import csv
import glob
import json
import math
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = Path(__file__).resolve().parent
RAW = HERE / "recordings"
OUT = HERE / "recordings_processed"
PRE_FRAMES = 5            # load-cell frames kept before the first touch
BALL_R = 0.020            # ball radius (m); recorded cp = ball centre + BALL_R * push axis
TOUCH_N = 0.5             # contact / release threshold on the pushed cell
CODE = {"mZ": "-Z", "pZ": "+Z", "pX": "+X", "mX": "-X", "pY": "+Y", "mY": "-Y"}


def median3(x):
    y = x.copy()
    y[1:-1] = np.median(np.stack([x[:-2], x[1:-1], x[2:]]), axis=0)
    return y


def process(ep_dir, cells, out_dir, bend_scale=0.5):
    m = json.load(open(ep_dir / "episode.json"))
    if m.get("result") != "ok":
        return None, "not ok"
    name = ep_dir.name
    arm = name.split("_")[0]
    rows = list(csv.DictReader(open(ep_dir / "samples.csv")))
    if not rows:
        return None, "empty"
    c = m["contact"]
    sensor = int(c["sensor"])
    T_mb = np.array(m["T_marker_base_pose"] if m.get("T_marker_base_pose") else m["T_marker_base"])
    R_bm = T_mb[:3, :3].T                                   # marker -> base rotation
    a_m = np.array(c["axis_marker"], float)
    a_b = R_bm @ (a_m / np.linalg.norm(a_m))                # push direction (hand motion), base_link

    # fresh load-cell samples (f_seq changes), spike-filtered pushed-cell force
    # force relative to THIS press's zero (episode.json F0), on every row -- the recorded
    # df columns are only zeroed after the in-episode tare (sensor 1 sits ~-6 N raw)
    F0 = float(m["F0"][sensor])
    fcol = f"f{sensor}"
    seq = np.array([int(r["f_seq"]) for r in rows])
    fresh = np.r_[True, seq[1:] != seq[:-1]]
    idx_f = np.flatnonzero(fresh)
    Ff = median3(np.abs(np.array([float(rows[i][fcol]) for i in idx_f]) - F0))
    above = Ff > TOUCH_N
    if not above.any():
        return None, "no contact in force"
    # onset: first of 2 consecutive fresh samples above threshold
    on = next((k for k in range(len(above) - 1) if above[k] and above[k + 1]), None)
    if on is None:
        return None, "no sustained contact"
    pk = int(np.argmax(Ff))
    # drop: first fresh sample after the peak back below threshold (keep it)
    off = next((k for k in range(pk, len(Ff)) if not above[k]), len(Ff) - 1)
    i0 = idx_f[max(0, on - PRE_FRAMES)]
    i1 = idx_f[min(len(idx_f) - 1, off)] + (idx_f[1] - idx_f[0] if len(idx_f) > 1 else 0)   # to the next fresh frame
    i1 = min(i1, len(rows) - 1)

    # per-row filtered force: hold the filtered value of the latest fresh sample
    F_row = np.zeros(len(rows))
    k = -1
    for i in range(len(rows)):
        if fresh[i]:
            k += 1
        F_row[i] = Ff[max(k, 0)]

    cp = np.array([[float(r["cp_x"]), float(r["cp_y"]), float(r["cp_z"])] for r in rows])
    cp0 = cp[idx_f[on]]
    cell = cells.get(sensor)
    if cell is not None:
        beam_b = R_bm @ cell["beam"]
        ax = np.cross(beam_b, a_b)
        ax = ax / np.linalg.norm(ax) if np.linalg.norm(ax) > 1e-9 else None
    arm_j = [k for k in rows[0] if k[:2] in ("q_", "qd", "ef") and f"arm_{arm[0]}_" in k]
    # three versions of the pad-bend model, each with force, unit direction, tilt and
    # contact point (contact = ball centre - R*u, where the tilted face meets the ball)
    hdr = ["t", "js_stamp", "phase", "level", "static", "F", "defl_mm"]
    for suf in ("", "_full", "_axis"):                    # main (bend_scale), 100% bend, no bend
        hdr += [f"Fx{suf}", f"Fy{suf}", f"Fz{suf}", f"cp{suf}_x", f"cp{suf}_y", f"cp{suf}_z"]
    hdr += arm_j
    out_rows = []
    tilt_max = 0.0
    for i in range(i0, i1 + 1):
        r = rows[i]
        defl = max(0.0, float((cp[i] - cp0) @ a_b))         # ball travel past first contact
        u_axis = -a_b                                       # pad pushes back: opposite the hand motion
        th_full = 0.0
        if cell is not None and ax is not None and F_row[i] > TOUCH_N:
            th_full = 1.5 * defl / cell["L"]                # end-loaded cantilever tip rotation
        th = bend_scale * th_full                           # encoder travel overstates the pad's bend
        u = Rot.from_rotvec(ax * th).apply(u_axis) if th else u_axis
        u_full = Rot.from_rotvec(ax * th_full).apply(u_axis) if th_full else u_axis
        F = F_row[i] if F_row[i] > 0 else 0.0
        tilt_max = max(tilt_max, math.degrees(th))
        centre = cp[i] - BALL_R * a_b                       # recorded cp = centre + R*a (untilted)
        row = [r["t"], r["js_stamp"], r["phase"], r["level"], r["static"], f"{F:.4f}", f"{defl * 1000:.3f}"]
        for uu in (u, u_full, u_axis):
            row += [*(f"{v:.4f}" for v in F * uu), *(f"{v:.6f}" for v in centre - BALL_R * uu)]
        out_rows.append(row + [r[k] for k in arm_j])
    out_dir.mkdir(parents=True, exist_ok=True)
    with open(out_dir / f"{name}.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(hdr)
        w.writerows(out_rows)
    return dict(name=name, dir=CODE.get(name.split("_")[1], "?"), arm=arm, sensor=sensor, rows_in=len(rows),
                rows_out=len(out_rows), peak=float(Ff[pk]), defl_max=max(float((cp[i] - cp0) @ a_b) for i in range(i0, i1 + 1)),
                tilt_max=tilt_max), "ok"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cell", action="append", default=[],
                    help="cantilever model per load cell: '<sensor>:L=<m>:beam=<x>,<y>,<z>' (marker frame, "
                         "fixed end -> pad); repeat per cell. Omit -> pure-axis force for that cell.")
    ap.add_argument("--bend-scale", type=float, default=0.5,
                    help="fraction of the modelled cantilever tilt used for the main Fx/Fy/Fz (default 0.5: "
                         "the encoder-seen travel includes the arm's own give, so full tilt overestimates)")
    ap.add_argument("--raw", default=str(RAW))
    ap.add_argument("--out", default=str(OUT))
    args = ap.parse_args()
    cells = {}
    for spec in args.cell:
        s, *kv = spec.split(":")
        d = dict(x.split("=") for x in kv)
        beam = np.array([float(v) for v in d["beam"].split(",")])
        cells[int(s)] = dict(L=float(d["L"]), beam=beam / np.linalg.norm(beam))
    stats, skipped = [], {}
    for ep in sorted(glob.glob(os.path.join(args.raw, "contact_*", "*_s*"))):
        p = Path(ep)
        if not (p / "episode.json").exists():
            continue
        res, why = process(p, cells, Path(args.out), args.bend_scale)
        if res:
            stats.append(res)
        else:
            skipped[why] = skipped.get(why, 0) + 1
    print(f"processed {len(stats)} episodes -> {args.out}" + (f"; skipped {skipped}" if skipped else ""))
    if not stats:
        return
    rin, rout = sum(s["rows_in"] for s in stats), sum(s["rows_out"] for s in stats)
    print(f"rows kept {rout}/{rin} ({100 * rout / rin:.0f}%) -- the contact part only")
    for key in sorted({(s["arm"], s["dir"]) for s in stats}):
        ss = [s for s in stats if (s["arm"], s["dir"]) == key]
        print(f"  {key[0]:5s} {key[1]}: {len(ss):3d} eps, sensor {ss[0]['sensor']}, peak {np.median([s['peak'] for s in ss]):5.1f} N, "
              f"max deflection {np.median([s['defl_max'] for s in ss]) * 1000:5.1f} mm (median), "
              f"max tilt (main estimate) {np.median([s['tilt_max'] for s in ss]):5.1f} deg")


if __name__ == "__main__":
    main()
