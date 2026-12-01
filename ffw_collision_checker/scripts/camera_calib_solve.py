#!/usr/bin/env python3
"""Solve the head-camera mount correction from camera_calib_snapshots.py data,
with the robot base MOVING between snapshots.

Model (per board detection i in base-pose group g):
    T_W_base_g * T_base_cam_i * D * T_cam_board_i  ==  T_W_board
  D           6-DOF correction appended after head_camera_frame (same place as
              ffw_depthai camera_calib_lib: A @ D @ B). The new static transform is
              camera_calibration_link -> head_camera_frame  :=  old * D.
  T_W_base_g  planar pose of the base (x, y, yaw) per group: level floor.
  T_W_board   board fixed in the world at height h, with a small table tilt
              (roll_b, pitch_b) unless --level-board. World x, y, yaw are gauged
              to the board.
Groups are split automatically wherever the composed board pose jumps between
consecutive snapshots (base moved); head-only moves stay in one group.

  .venv/bin/python camera_calib_solve.py recordings/camera_calib_20260927/snapshots.jsonl
"""
import argparse
import json
import math

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

ROT_W = 0.5          # m per rad in the residual (1 deg ~ 8.7 mm)
REG_W = 0.05         # weak pull of D toward identity
OUTLIER_MM = 15.0


def M(p):
    T = np.eye(4)
    T[:3, :3] = Rot.from_quat(p[3:7]).as_matrix()
    T[:3, 3] = p[:3]
    return T


def D_of(x):
    T = np.eye(4)
    T[:3, :3] = Rot.from_rotvec(x[3:6]).as_matrix()
    T[:3, 3] = x[:3]
    return T


def planar(x, y, yaw):
    T = np.eye(4)
    T[:3, :3] = Rot.from_euler("z", yaw).as_matrix()
    T[:3, 3] = [x, y, 0.0]
    return T


def load(path, jump_mm, jump_deg):
    S = [json.loads(l) for l in open(path)]
    dets, groups, g, prev = [], [], -1, None
    for si, s in enumerate(S):
        ds = [d for d in s["cam_board"] if d["base_cam"] is not None]
        if not ds:
            continue
        Tb = M(ds[-1]["base_cam"]["pose"]) @ M(ds[-1]["pose"])
        yaw = math.degrees(math.atan2(Tb[1, 0], Tb[0, 0]))
        if prev is None or np.linalg.norm(Tb[:2, 3] - prev[0][:2, 3]) * 1000 > jump_mm \
                or abs((yaw - prev[1] + 180) % 360 - 180) > jump_deg:
            g += 1
            groups.append([])
        prev = (Tb, yaw)
        groups[g].append(si)
        js = s["joints"][-1]["pos"] if s["joints"] else {}
        # drop detections far from this window's median (settling frames)
        pos = np.array([(M(d["base_cam"]["pose"]) @ M(d["pose"]))[:3, 3] for d in ds])
        keep = np.linalg.norm(pos - np.median(pos, axis=0), axis=1) <= OUTLIER_MM / 1000
        dropped = int((~keep).sum())
        if dropped:
            print(f"  snapshot {si}: dropped {dropped} of {len(ds)} detections (> {OUTLIER_MM:.0f} mm from the window median)")
        ds = [d for d, k in zip(ds, keep) if k]
        for d in ds:
            dets.append(dict(A=M(d["base_cam"]["pose"]), B=M(d["pose"]), g=g, snap=si,
                             h1=js.get("head_joint1", np.nan), h2=js.get("head_joint2", np.nan)))
    return S, dets, groups


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("snapshots")
    ap.add_argument("--jump-mm", type=float, default=25.0, help="board xy jump that means the base moved")
    ap.add_argument("--jump-deg", type=float, default=0.5, help="board yaw jump that means the base moved")
    ap.add_argument("--level-board", action="store_true", help="force the board level (no table tilt)")
    ap.add_argument("--rot-only", action="store_true", help="solve only D's rotation (translation 0)")
    args = ap.parse_args()

    S, dets, groups = load(args.snapshots, args.jump_mm, args.jump_deg)
    G = len(groups)
    print(f"{len(dets)} detections from {sum(len(g) for g in groups)} snapshots, {G} base poses: "
          + " ".join(f"[{g[0]}-{g[-1]}]" if len(g) > 1 else f"[{g[0]}]" for g in groups))

    nD = 3 if args.rot_only else 6
    nB = 1 if args.level_board else 3

    def unpack(x):
        d = np.zeros(6)
        if args.rot_only:
            d[3:] = x[:3]
        else:
            d[:] = x[:6]
        o = nD
        h = x[o]
        rb, pb = (0.0, 0.0) if args.level_board else (x[o + 1], x[o + 2])
        o += nB
        base = x[o:].reshape(G, 3)
        return D_of(d), h, rb, pb, base

    def board_world(h, rb, pb):
        T = np.eye(4)
        T[:3, :3] = Rot.from_euler("xy", [rb, pb]).as_matrix()
        T[2, 3] = h
        return T

    def predict(x):
        D, h, rb, pb, base = unpack(x)
        return D, board_world(h, rb, pb), [planar(*base[d["g"]]) @ d["A"] @ D @ d["B"] for d in dets]

    def residuals(x):
        _, W, Ps = predict(x)
        r = []
        Winv = np.linalg.inv(W)
        for P in Ps:
            E = Winv @ P
            r.extend(E[:3, 3])
            r.extend(ROT_W * Rot.from_matrix(E[:3, :3]).as_rotvec())
        r.extend(REG_W * x[:nD])
        return np.array(r)

    # initial guess: identity D; per group, base planar pose that puts the
    # group's first composed board pose at the world origin with yaw 0
    x0 = np.zeros(nD + nB + 3 * G)
    first = {}
    for d in dets:
        first.setdefault(d["g"], d["A"] @ d["B"])
    zs = []
    for g in range(G):
        Tb = first[g]
        yaw = math.atan2(Tb[1, 0], Tb[0, 0])
        R = Rot.from_euler("z", -yaw).as_matrix()
        p = -R @ Tb[:3, 3]
        x0[nD + nB + 3 * g: nD + nB + 3 * g + 3] = [p[0], p[1], -yaw]
        zs.append(Tb[2, 3])
    x0[nD] = np.mean(zs)

    def report(x, title):
        D, W, Ps = predict(x)
        E = [np.linalg.inv(W) @ P for P in Ps]
        pos = np.array([e[:3, 3] for e in E]) * 1000
        ang = np.array([math.degrees(np.linalg.norm(Rot.from_matrix(e[:3, :3]).as_rotvec())) for e in E])
        rms = np.sqrt(np.mean(np.sum(pos ** 2, axis=1)))
        z = pos[:, 2]
        # board tilt as seen in base_link (what the 2D EKF throws away)
        tilts = []
        for d in dets:
            Tb = d["A"] @ D @ d["B"]
            n = Tb[:3, 2]
            tilts.append(math.degrees(math.acos(abs(n[2]))))
        print(f"\n{title}")
        print(f"  board position residual rms {rms:.1f} mm (x {np.std(pos[:, 0]):.1f}, y {np.std(pos[:, 1]):.1f}, "
              f"z {np.std(z):.1f} std), max {np.max(np.linalg.norm(pos, axis=1)):.1f} mm; "
              f"orientation residual rms {np.sqrt(np.mean(ang ** 2)):.2f} deg")
        print(f"  board tilt vs base_link: mean {np.mean(tilts):.2f} deg, range {np.min(tilts):.2f}-{np.max(tilts):.2f} deg")
        return rms

    x_id = x0.copy()
    # fit the nuisance parameters with D held at identity, for a fair 'before'
    free = np.arange(nD, len(x0))

    def res_nuis(y):
        z = x_id.copy()
        z[free] = y
        return residuals(z)
    x_id[free] = least_squares(res_nuis, x0[free], method="lm", max_nfev=20000).x
    report(x_id, "BEFORE (current calibration, D = identity):")

    sol = least_squares(residuals, x_id, method="lm", max_nfev=50000)
    x = sol.x
    report(x, "AFTER (with the solved correction D):")
    D, h, rb, pb, base = unpack(x)
    rv = Rot.from_matrix(D[:3, :3])
    print("\nsolved correction D (after head_camera_frame, camera optical axes):")
    print(f"  translation  {np.round(D[:3, 3] * 1000, 1)} mm")
    print(f"  rotation     rotvec {np.round(np.degrees(rv.as_rotvec()), 2)} deg  "
          f"(|{np.degrees(rv.magnitude()):.2f}| deg), xyz-euler {np.round(rv.as_euler('xyz', degrees=True), 2)} deg")
    print(f"  board: height {h * 1000:.1f} mm, table tilt roll {math.degrees(rb):+.2f} pitch {math.degrees(pb):+.2f} deg")

    # new static transform camera_calibration_link -> head_camera_frame := old * D
    old = None
    for s in S:
        if s.get("static_calib"):
            old = M(s["static_calib"]["pose"])
            break
    if old is not None:
        # static_calib was recorded as T(camera_calibration_link <- head_camera_frame)
        new = old @ D
        q = Rot.from_matrix(new[:3, :3]).as_quat()
        e = Rot.from_matrix(new[:3, :3]).as_euler("xyz")
        print("\nNEW static transform camera_calibration_link -> head_camera_frame:")
        print(f"  xyz  {new[0, 3]:.6f} {new[1, 3]:.6f} {new[2, 3]:.6f}")
        print(f"  quat xyzw {q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}")
        print(f"  rpy  {e[0]:.6f} {e[1]:.6f} {e[2]:.6f}  (rad)")
        oq = Rot.from_matrix(old[:3, :3]).as_quat()
        print(f"  (old xyz {old[0, 3]:.6f} {old[1, 3]:.6f} {old[2, 3]:.6f}, quat {np.round(oq, 6).tolist()})")


if __name__ == "__main__":
    main()
