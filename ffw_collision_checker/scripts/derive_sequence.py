#!/usr/bin/env python3
"""Derive new excitation sequences from an existing trajectory_sequence JSON,
in the same file format record_calibration_run.py / play_trajectory_sequence.py
already read -- no change to either consumer.

    chunk    keep segments [first, last] (1-based, inclusive, as numbered in
             the recorder's per-segment files: 01_fourier..., 02_transition...)
    reverse  play the path backwards in time: q_new(t) = q_old(T - t)
    mirror   swap the arms through the robot's sagittal plane:
             q_L_new = S * q_R_old,  q_R_new = S * q_L_old

Every derived file is then verified two ways before it is written:
  1. analytically -- the new file's pose_at() reproduces the transformed
     source path to float precision at every 10 ms sample;
  2. physically -- every 10 ms sample is joint-limit checked and collision-
     checked on the recorder's own model with the recorder's own rule
     (mj_kinematics + mj_comPos + mj_collision, clearance >= 0.1 m, lift at
     LIFT_PRESET). Reversal visits the same poses, so it should pass exactly as
     the source did; the mirror does NOT inherit the source's check, because
     the two grippers are different (the right one is the modified build).

Usage:
    derive_sequence.py SRC --chunk 1 11 --out OUT.json
    derive_sequence.py SRC --chunk 1 11 --reverse --out OUT.json
    derive_sequence.py SRC --chunk 1 11 --mirror --out OUT.json
"""
import argparse
import copy
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from record_calibration_run import (  # noqa: E402  (pure helpers + constants, no ROS node)
    ALL_EXCITATION_JOINTS, CLEARANCE_MIN_M, LIFT_JOINT, LIFT_PRESET, SCENE_PATH, Sequence)

# Mirror sign per joint 1..7, derived from the model (scene_inverse_kinematic.xml):
# pitch joints (axis along y: J1, J4, J6) keep their angle, roll/yaw joints (axis
# along x or z: J2, J3, J5, J7) flip -- a reflection reverses the sense of any
# rotation whose axis lies in the mirror plane. Verified exact (0.0 mm, 0.0 rotation
# error) on links 1-7 over 2000 random poses, and every left range maps exactly
# onto its right counterpart, including J2 [0, 3.14] <-> [-3.14, 0] and J7
# [-1.8201, 1.5804] <-> [-1.5804, 1.8201].
MIRROR_SIGN = np.array([1, -1, -1, 1, -1, 1, -1], dtype=float)
CHECK_DT = 0.01


def reverse_fourier(seg):
    """Time-reverse one Fourier segment of duration T in closed form.

    Each joint is q0 + sum_k A_k sin(k w t + phi) - B_k cos(k w t + phi) with
    A_k = a_k/(k w), B_k = b_k/(k w), one phase phi shared by all harmonics.
    q(T - t) has argument -k w t + (k w T + phi); writing psi = k w t + phi it is
    -psi + d_k with d_k = k w T + 2 phi, and expanding sin/cos(-psi + d_k) gives
    the same form with A'_k = -A_k cos d_k - B_k sin d_k,
                         B'_k =  B_k cos d_k - A_k sin d_k,
    keeping q0, w, phi, lo, hi unchanged."""
    out = copy.deepcopy(seg)
    T = seg["duration_s"]
    for j in out["joints"]:
        w, phi = j["wf"], j["phase"]
        a_new, b_new = [], []
        for k in range(1, len(j["a"]) + 1):
            A, B = j["a"][k - 1] / (k * w), j["b"][k - 1] / (k * w)
            dk = k * w * T + 2.0 * phi
            A2 = -A * np.cos(dk) - B * np.sin(dk)
            B2 = B * np.cos(dk) - A * np.sin(dk)
            a_new.append(float(A2 * k * w))
            b_new.append(float(B2 * k * w))
        j["a"], j["b"] = a_new, b_new
    return out


def reverse_transition(seg):
    """A velocity-matched quintic run backwards is the quintic between the swapped
    end poses with swapped, negated end velocities (the blend is unique given its
    end positions/velocities and zero end accelerations, which reversal keeps)."""
    out = copy.deepcopy(seg)
    out["q_start"], out["q_end"] = seg["q_end"], seg["q_start"]
    out["v_start"] = [-x for x in seg["v_end"]]
    out["v_end"] = [-x for x in seg["v_start"]]
    return out


def mirror_vec(v):
    v = np.asarray(v, dtype=float)
    return np.concatenate([MIRROR_SIGN * v[7:], MIRROR_SIGN * v[:7]]).tolist()


def mirror_fourier(seg):
    out = copy.deepcopy(seg)
    src = {j["name"]: j for j in seg["joints"]}
    joints = []
    for name in ALL_EXCITATION_JOINTS:
        side, idx = ("l", "r") if "_l_" in name else ("r", "l"), int(name[-1])
        s = MIRROR_SIGN[idx - 1]
        o = src[f"arm_{side[1]}_joint{idx}"]
        lo, hi = sorted([s * o["lo"], s * o["hi"]])
        joints.append({"name": name, "q0": s * o["q0"], "wf": o["wf"], "phase": o["phase"],
                       "lo": lo, "hi": hi, "a": [s * x for x in o["a"]], "b": [s * x for x in o["b"]]})
    out["joints"] = joints
    return out


def mirror_transition(seg):
    out = copy.deepcopy(seg)
    for key in ("q_start", "q_end", "v_start", "v_end"):
        out[key] = mirror_vec(seg[key])
    return out


def write_seq(segments, path):
    data = {"segments": segments, "total_duration_s": float(sum(s["duration_s"] for s in segments))}
    with open(path, "w") as f:
        json.dump(data, f, indent=1)
    return data


def check_physical(seq, model):
    """Joint limits + 0.1 m clearance at every CHECK_DT sample, exactly the
    recorder's leg-check rule. Returns (ok, min_clearance, where, pair, n_samples)."""
    data = mujoco.MjData(model)
    adr = np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)]
                    for n in ALL_EXCITATION_JOINTS])
    jid = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ALL_EXCITATION_JOINTS]
    lo = np.array([model.jnt_range[j][0] for j in jid]); hi = np.array([model.jnt_range[j][1] for j in jid])
    lift_adr = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, LIFT_JOINT)]
    worst, where, pair = np.inf, None, None
    n = int(round(seq.total_duration / CHECK_DT)) + 1
    for i in range(n):
        t = min(i * CHECK_DT, seq.total_duration)
        q = seq.pose_at(t)
        bad = np.flatnonzero((q < lo - 1e-9) | (q > hi + 1e-9))
        if bad.size:
            k = bad[0]
            return False, worst, t, f"{ALL_EXCITATION_JOINTS[k]}={q[k]:+.4f} outside [{lo[k]:+.4f}, {hi[k]:+.4f}]", n
        data.qpos[adr] = q
        data.qpos[lift_adr] = LIFT_PRESET
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        mujoco.mj_collision(model, data)
        for ci in range(data.ncon):
            c = data.contact[ci]
            if c.dist < worst:
                worst, where = float(c.dist), t
                g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1) or f"geom{c.geom1}"
                g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2) or f"geom{c.geom2}"
                b1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom1])
                b2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom2])
                pair = f"{g1} ({b1}) <-> {g2} ({b2})"
    return worst >= CLEARANCE_MIN_M, worst, where, pair, n


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("src", type=Path)
    p.add_argument("--chunk", nargs=2, type=int, metavar=("FIRST", "LAST"))
    p.add_argument("--reverse", action="store_true")
    p.add_argument("--mirror", action="store_true")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()

    src_data = json.load(open(args.src))
    segs = src_data["segments"]
    if args.chunk:
        a, b = args.chunk
        segs = segs[a - 1:b]
    if segs[0]["type"] != "fourier" or segs[-1]["type"] != "fourier":
        sys.exit("chunk must start and end on a fourier segment")
    tmp_src = args.out.with_suffix(".src.tmp.json")
    write_seq(copy.deepcopy(segs), tmp_src)
    base = Sequence(tmp_src)

    new = copy.deepcopy(segs)
    if args.reverse:
        new = [reverse_fourier(s) if s["type"] == "fourier" else reverse_transition(s) for s in reversed(new)]
    if args.mirror:
        new = [mirror_fourier(s) if s["type"] == "fourier" else mirror_transition(s) for s in new]
    write_seq(new, args.out)
    seq = Sequence(args.out)

    # 1. analytic check against the transformed source path. Exact segment-boundary
    # instants are skipped: the source itself steps there by up to ~1e-4 rad (the
    # generator writes transition end poses with 6 significant digits), and a
    # reversed file evaluates the other side of that step. Those source steps are
    # reported separately instead of being counted as a derivation error.
    T = base.total_duration
    ts = np.arange(0.0, T + 1e-9, CHECK_DT)
    bounds = np.array([b for _, b in base._bounds[:-1]])
    src_bounds = T - bounds if args.reverse else bounds
    err, n_cmp = 0.0, 0
    for t in ts:
        if np.min(np.abs(src_bounds - t)) < 1e-6:
            continue
        q_src = base.pose_at(T - t if args.reverse else t)
        if args.mirror:
            q_src = np.array(mirror_vec(q_src))
        err = max(err, float(np.max(np.abs(seq.pose_at(t) - q_src))))
        n_cmp += 1
    step = max(float(np.max(np.abs(base.pose_at(b) - base.pose_at(b + 1e-9)))) for b in bounds)
    vmax = max(float(np.max(np.abs(seq.velocity_at(t)))) for t in ts[::10])
    print(f"{args.out.name}: {len(new)} segments, {seq.total_duration:.0f} s ({seq.total_duration / 60:.1f} min)")
    print(f"  analytic check vs transformed source: max pose error {err:.2e} rad over {n_cmp} samples "
          f"(source's own step at segment boundaries: up to {step:.1e} rad, inherited unchanged)")
    print(f"  peak commanded joint speed {vmax:.3f} rad/s")
    print(f"  begin pose: {np.round(seq.pose_at(0.0), 4).tolist()}")

    # 2. physical check on the recorder's model
    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    ok, worst, where, what, n = check_physical(seq, model)
    status = "PASS" if ok else "FAIL"
    print(f"  collision/limit check ({n} samples @ {CHECK_DT * 1000:.0f} ms, >= {CLEARANCE_MIN_M} m): "
          f"{status}; min clearance {worst:.4f} m at t={where:.2f}s ({what})")
    tmp_src.unlink()
    if err > 1e-9 or not ok:
        args.out.rename(args.out.with_suffix(".REJECTED.json"))
        sys.exit(f"  REJECTED -> {args.out.with_suffix('.REJECTED.json').name}")


if __name__ == "__main__":
    main()
