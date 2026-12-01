#!/usr/bin/env python3
"""Refit the head-camera static transform from hand-centred pad snapshots.

Each snapshot (marker_ee_snapshot.py) has the ball centred over the load-cell
pad, so the ball's x,y in the marker frame should be the SAME at every base
pose. The camera -> board detection is rebuilt from the recorded raw board pose
and the URDF head-chain FK, using the static calibration live at recording time.
The static camera_calibration_link -> head_camera_frame is then re-solved so all
pad points agree in the 2D marker frame (the one the rig scripts use: board
+90 deg yaw, base-in-marker, z/roll/pitch dropped as the marker EKF does).

  python3 camera_calib_padfit.py --urdf urdf.xml \
      FILE[:rpy0,rpy1,rpy2] ...          # rpy = static calib live when recorded
"""
import argparse
import io
import contextlib
import json
import math

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R

XYZ = [-0.006335, -0.007832, 0.016026]     # static translation (unchanged so far)
Q90 = R.from_euler("z", math.pi / 2).as_matrix()


def tf(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = R.from_euler("xyz", rpy).as_matrix()
    T[:3, 3] = xyz
    return T


def M(p):
    T = np.eye(4)
    T[:3, :3] = R.from_quat(p[3:7]).as_matrix()
    T[:3, 3] = p[:3]
    return T


class Head:
    def __init__(self, urdf_xml):
        from urdf_parser_py.urdf import URDF
        with contextlib.redirect_stderr(io.StringIO()):
            self.u = URDF.from_xml_string(urdf_xml)
        self.chain = self.u.get_chain("base_link", "camera_calibration_link", links=False)

    def fk(self, js):
        T = np.eye(4)
        for n in self.chain:
            j = self.u.joint_map[n]
            o = j.origin
            T = T @ tf(o.xyz if o else [0, 0, 0], o.rpy if o else [0, 0, 0])
            if j.type in ("revolute", "continuous"):
                T = T @ tf([0, 0, 0], list(np.array(j.axis) * js.get(n, 0.0)))
            elif j.type == "prismatic":
                T = T @ tf(list(np.array(j.axis) * js.get(n, 0.0)), [0, 0, 0])
        return T


def marker2d(Tbb):
    Tbm = Tbb.copy()
    Tbm[:3, :3] = Tbb[:3, :3] @ Q90
    Tmb = np.linalg.inv(Tbm)
    yaw = math.atan2(Tmb[1, 0], Tmb[0, 0])
    P = np.eye(4)
    P[:3, :3] = R.from_euler("z", yaw).as_matrix()
    P[:2, 3] = Tmb[:2, 3]
    return P, Tmb


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", required=True)
    ap.add_argument("files", nargs="+")
    ap.add_argument("--reg", type=float, default=0.002, help="pull toward the start calib (m and rad)")
    args = ap.parse_args()
    head = Head(open(args.urdf).read())

    samples = []
    for spec in args.files:
        path, _, rpy = spec.partition(":")
        S_rec = tf(XYZ, [float(v) for v in rpy.split(",")])
        for line in open(path):
            s = json.loads(line)
            if not (s.get("board_raw") and s["ee"]["right"].get("measured")):
                continue
            Tbc_link = head.fk(s["joints"])                  # base -> camera_calibration_link
            Tbb = M(s["board_raw"]["T_base_board"]["pos"] + s["board_raw"]["T_base_board"]["quat_xyzw"])
            T_cam_board = np.linalg.inv(Tbc_link @ S_rec) @ Tbb
            samples.append(dict(link=Tbc_link, cb=T_cam_board,
                                p=np.array(s["ee"]["right"]["measured"]["base"]["pos"] + [1.0]),
                                label=s["label"], src=path.split("/")[-1],
                                pose=tuple(np.round(s["marker_tf"]["T_base_marker"]["pos"][:2], 2))))
    print(f"{len(samples)} pad-centre snapshots, {len(set(x['pose'] for x in samples))} base poses")

    def pad_points(S):
        out = []
        for x in samples:
            P, _ = marker2d(x["link"] @ S @ x["cb"])
            out.append((P @ x["p"])[:2])
        return np.array(out)

    def params_to_S(q, base_rpy, base_xyz):
        return tf(np.array(base_xyz) + q[:3], np.array(base_rpy) + q[3:6])

    def report(S, name):
        P = pad_points(S) * 1000
        m = P.mean(0)
        groups = {}
        for x, pt in zip(samples, P):
            groups.setdefault(x["pose"], []).append(pt)
        gm = np.array([np.mean(v, 0) for v in groups.values()])
        print(f"  {name:34s} pad x,y spread: std ({P[:, 0].std():3.1f},{P[:, 1].std():3.1f}) "
              f"max {np.max(np.linalg.norm(P - m, axis=1)):4.1f} mm | between poses max "
              f"{np.max(np.linalg.norm(gm - gm.mean(0), axis=1)):4.1f} mm")
        return P

    D_rpy = [-0.023212, 0.003704, 0.011447]
    old_rpy = [0.013260, -0.001668, 0.006747]
    print()
    report(tf(XYZ, old_rpy), "old calib")
    report(tf(XYZ, D_rpy), "D (live now)")

    fits = {}
    for mode in ("rot", "rot+trans"):
        n = 3 if mode == "rot" else 6

        def res(q):
            full = np.zeros(6)
            if mode == "rot":
                full[3:] = q
            else:
                full[:] = q
            P = pad_points(params_to_S(full, D_rpy, XYZ))
            return np.concatenate([(P - P.mean(0)).ravel(), args.reg * 0 + q * 0.5])  # weak ridge on q
        sol = least_squares(res, np.zeros(n), method="lm", max_nfev=5000)
        full = np.zeros(6)
        if mode == "rot":
            full[3:] = sol.x
        else:
            full[:] = sol.x
        S = params_to_S(full, D_rpy, XYZ)
        report(S, f"refit ({mode})")
        fits[mode] = (S, full)

    # leave-one-pose-out check for the rotation fit: does it generalise?
    poses = sorted(set(x["pose"] for x in samples))
    if len(poses) >= 4:
        errs = []
        for hold in poses:
            keep = [i for i, x in enumerate(samples) if x["pose"] != hold]
            test = [i for i, x in enumerate(samples) if x["pose"] == hold]

            def res_cv(q):
                S = params_to_S(np.concatenate([np.zeros(3), q]), D_rpy, XYZ)
                P = pad_points(S)[keep]
                return np.concatenate([(P - P.mean(0)).ravel(), q * 0.5])
            q = least_squares(res_cv, np.zeros(3), method="lm", max_nfev=5000).x
            S = params_to_S(np.concatenate([np.zeros(3), q]), D_rpy, XYZ)
            P = pad_points(S)
            errs.append(np.linalg.norm(P[test].mean(0) - P[keep].mean(0)) * 1000)
        print(f"\n  leave-one-pose-out (rotation refit): held-out pose error mean {np.mean(errs):.1f} mm, "
              f"max {np.max(errs):.1f} mm  (D live now, same test: see 'between poses' above)")

    for mode, (S, full) in fits.items():
        rpy = R.from_matrix(S[:3, :3]).as_euler("xyz")
        print(f"\n{mode}: static camera_calibration_link -> head_camera_frame")
        print(f"  --x {S[0, 3]:.6f} --y {S[1, 3]:.6f} --z {S[2, 3]:.6f} "
              f"--roll {rpy[0]:.6f} --pitch {rpy[1]:.6f} --yaw {rpy[2]:.6f}")
        print(f"  change vs D: translation {np.round(full[:3] * 1000, 1)} mm, rpy {np.round(np.degrees(full[3:]), 2)} deg")


if __name__ == "__main__":
    main()
