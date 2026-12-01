#!/usr/bin/env python3
"""Build a one-joint-at-a-time test sequence for record_calibration_run.py.

Each arm joint in turn (right J1..J7, then left J1..J7) swings slowly away from
a common base pose and back while every other joint holds still. Every block is
one 'fourier' segment whose 'seed' is the Dynamixel ID of the joint it moves, so
the recorder's per-segment files read e.g. 03_fourier_seed3.csv (right J3) and
a halt names the joint whose motion was running.

Per block, only the tested joint moves:  q(t) = q_base + (B/w) * (1 - cos(w t))
which starts and ends at rest at q_base (so blocks join with no velocity step),
peaks at q_base + 2B/w, and has peak speed B. The swing goes toward whichever
side of q_base has more room; if that still leaves the joint's range or the
0.1 m clearance, the amplitude is halved until it fits (or the joint is skipped).

Usage:
    joint_isolation_sequence.py --out trajectory_sequence_joint_isolation.json
        [--base SEQ.json]   base pose = that sequence's begin pose
                            (default trajectory_sequence_x025_chunk01-11.json)
        [--swing 0.5] [--speed 0.15] [--cycles 2]
"""
import argparse
import copy
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from record_calibration_run import ALL_EXCITATION_JOINTS, SCENE_PATH, Sequence  # noqa: E402
from derive_sequence import check_physical  # noqa: E402

IDS = {**{f"arm_r_joint{i}": i for i in range(1, 8)}, **{f"arm_l_joint{i}": 30 + i for i in range(1, 8)}}
ORDER = [f"arm_r_joint{i}" for i in range(1, 8)] + [f"arm_l_joint{i}" for i in range(1, 8)]


def block(q_base, lo, hi, joint_idx, swing, speed, cycles):
    """One fourier segment moving only joint_idx through a (1 - cos) swing of `swing` rad."""
    w = 2.0 * speed / swing                  # peak speed B = w * swing / 2
    T = cycles * 2.0 * np.pi / w
    room_up, room_dn = hi[joint_idx] - q_base[joint_idx], q_base[joint_idx] - lo[joint_idx]
    sign = 1.0 if room_up >= room_dn else -1.0
    B = sign * speed
    joints = []
    for k, name in enumerate(ALL_EXCITATION_JOINTS):
        a = [0.0, 0.0, 0.0, 0.0]
        b = [0.0, 0.0, 0.0, 0.0]
        q0 = float(q_base[k])
        if k == joint_idx:
            b[0] = B                        # q = q0' - (B/w) cos(w t), q0' = q_base + B/w
            q0 = float(q_base[k] + B / w)
        joints.append({"name": name, "q0": q0, "wf": w, "phase": 0.0,
                       "lo": float(lo[k]), "hi": float(hi[k]), "a": a, "b": b})
    return {"type": "fourier", "seed": IDS[ALL_EXCITATION_JOINTS[joint_idx]],
            "duration_s": float(T), "joints": joints}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    here = Path(__file__).resolve().parent
    ap.add_argument("--base", type=Path, default=here / "trajectory_sequence_x025_chunk01-11.json")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--swing", type=float, default=0.5, help="total swing per joint (rad)")
    ap.add_argument("--speed", type=float, default=0.15, help="peak joint speed (rad/s)")
    ap.add_argument("--cycles", type=int, default=2, help="out-and-back cycles per joint")
    args = ap.parse_args()

    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    jid = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ALL_EXCITATION_JOINTS]
    lo = np.array([model.jnt_range[j][0] for j in jid]) + 0.02
    hi = np.array([model.jnt_range[j][1] for j in jid]) - 0.02
    q_base = Sequence(args.base).pose_at(0.0)

    segs = []
    for name in ORDER:
        k = ALL_EXCITATION_JOINTS.index(name)
        swing = args.swing
        while swing >= 0.1:
            seg = block(q_base, lo, hi, k, swing, args.speed, args.cycles)
            tmp = args.out.with_suffix(".one.tmp.json")
            json.dump({"segments": [seg], "total_duration_s": seg["duration_s"]}, open(tmp, "w"))
            ok, worst, where, what, n = check_physical(Sequence(tmp), model)
            tmp.unlink()
            peak = q_base[k] + 2 * seg["joints"][k]["b"][0] / seg["joints"][k]["wf"]
            if ok and lo[k] <= peak <= hi[k]:
                break
            swing /= 2
        else:
            print(f"  {name}: no safe swing >= 0.1 rad from the base pose -- skipped")
            continue
        segs.append(seg)
        print(f"  {name:13s} (ID {IDS[name]:2d}): {q_base[k]:+.3f} -> {peak:+.3f} rad and back, "
              f"{seg['duration_s']:.0f}s, min clearance {worst:.3f} m")

    data = {"segments": segs, "total_duration_s": float(sum(s["duration_s"] for s in segs))}
    json.dump(data, open(args.out, "w"), indent=1)
    seq = Sequence(args.out)
    ok, worst, where, what, n = check_physical(seq, model)
    print(f"\n{args.out.name}: {len(segs)} blocks, {seq.total_duration:.0f} s ({seq.total_duration / 60:.1f} min); "
          f"full-sequence check {'PASS' if ok else 'FAIL'}, min clearance {worst:.3f} m ({what})")
    if not ok:
        args.out.rename(args.out.with_suffix(".REJECTED.json"))
        sys.exit("rejected")


if __name__ == "__main__":
    main()
