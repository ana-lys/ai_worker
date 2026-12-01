#!/usr/bin/env python3
"""Push contact classes from recorded peg_hole_teach probe sessions.

Signals per 100 Hz tick (push phases):
  F_ax   right arm: force along the peg axis (push-back < 0), from the right
         joint currents through J^T (load-cell K, effort->A), minus its median
         while the peg was still above the rim
  F_lat  right arm: force across the axis (magnitude), same reference
  tau7   left j7 torque change [N*m] (sideways / twist load at the hole; the
         j7 axis is along the push, so axial force cannot load it)
  d_cmd, d_enc   commanded / encoder depth below ON_TOP [mm]
Features per push: contact depth (|F_ax| > 3 N or |tau7| > 0.3 N*m), F_ax and tau7
at 3 / 8 mm commanded depth and at the end, the F_ax slope over the first 5 mm
after contact [N/mm], tau7/|F_ax|, final encoder depth, stop status.
Labels from the probe kind: clean (0), friction (+-0.25 / 0.5 mm), skew (tilt),
edge (+-10 mm). Classifier: nearest class centre on z-scored features,
evaluated leave-one-repeat-out.

  .venv/bin/python contact_classifier.py recordings/peg_hole_teach/<probe session> [--csv out.csv]
"""
import argparse
import csv
import glob
import json
import os
import re

import mujoco
import numpy as np

import hole_contact_wrench as hc
import peg_hole_teach as pt
import peg_hole_stroke as phs
from scipy.spatial.transform import Rotation as R

RJ = [f"arm_r_joint{i}" for i in range(1, 8)]


class RightAxial:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(str(hc.XML))
        self.d = mujoco.MjData(self.m)
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, "right_peg_site")
        ids = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in RJ]
        self.qadr = [self.m.jnt_qposadr[j] for j in ids]
        self.dadr = [self.m.jnt_dofadr[j] for j in ids]
        self.lift = self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, "lift_joint")]
        self.jp, self.jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))

    def force(self, q, lift, eff):
        self.d.qpos[self.qadr] = q
        self.d.qpos[self.lift] = lift
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        mujoco.mj_jacSite(self.m, self.d, self.jp, self.jr, self.site)
        J = self.jp[:, self.dadr]
        F, *_ = np.linalg.lstsq(J.T / hc.SIGMA[:, None], hc.K * hc.EFF_TO_A * eff / hc.SIGMA, rcond=None)
        return self.d.site_xmat[self.site].reshape(3, 3).T @ F        # peg site frame: x = axis


def label(kind):
    m = re.match(r"probe_y([+-][\d.]+)_z([+-][\d.]+)(?:_ry([+-][\d.]+)_rz([+-][\d.]+))?", kind)
    if not m:
        return None, None
    y, z = float(m.group(1)), float(m.group(2))
    ry, rz = float(m.group(3) or 0), float(m.group(4) or 0)
    if max(abs(y), abs(z)) > 2:
        return "edge", (y, z, ry, rz)
    if ry or rz:
        return "skew", (y, z, ry, rz)
    if y or z:
        return "friction", (y, z, ry, rz)
    return "clean", (y, z, ry, rz)


def features(f, ra, hole_off):
    z = np.load(f, allow_pickle=True)
    cols, D, P = list(z["columns"]), z["data"], list(z["phases"])
    meta = json.loads(str(z["meta"]))
    cls, off = label(meta["kind"])
    if cls is None:
        return None
    ph = D[:, cols.index("phase")].astype(int)
    idx = np.where(np.isin(ph, [P.index(p) for p in ("descend", "push", "push_hold") if p in P]))[0]
    if len(idx) < 30:
        return None
    top = pt.TOP_RECORDED + 0.0005
    T = lambda p, i: phs.T_from(D[i, [cols.index(f"{p}_{k}") for k in "xyz"]],
                                R.from_quat(D[i, [cols.index(f"{p}_q{k}") for k in "xyzw"]]).as_matrix())
    s = D[idx, cols.index("height_m")]
    d_enc = (top - s) * 1000
    d_cmd = np.array([(top - phs.axis_error(T("ee_l", i), T("cmd_r", i), hole_off, pt.PEG)[2]) * 1000 for i in idx])
    q = D[idx][:, [cols.index("pos_" + n) for n in RJ]]
    e = D[idx][:, [cols.index("eff_" + n) for n in RJ]]
    L = D[idx, cols.index("pos_lift_joint")]
    Fr = np.array([ra.force(qq, ll, ee) for qq, ll, ee in zip(q, L, e)])
    above = d_enc < -0.5
    if above.sum() < 5:
        return None
    Fr = Fr - np.median(Fr[above][-30:], axis=0)
    F_ax, F_lat = Fr[:, 0], np.hypot(Fr[:, 1], Fr[:, 2])
    e7 = D[idx, cols.index("eff_arm_l_joint7")]
    tau7 = hc.K[6] * hc.EFF_TO_A[6] * (e7 - np.median(e7[above][-30:]))
    at = lambda x, dd: float(np.interp(dd, d_cmd, x)) if d_cmd.max() >= dd else float(x[-1])
    on = np.where((d_enc > -0.5) & ((F_ax < -3.0) | (np.abs(tau7) > 0.3)))[0]
    d_c = float(d_cmd[on[0]]) if len(on) else float(d_cmd.max())
    seg = (d_cmd >= d_c) & (d_cmd <= d_c + 5.0)
    slope = float(np.polyfit(d_cmd[seg], F_ax[seg], 1)[0]) if seg.sum() > 5 and np.ptp(d_cmd[seg]) > 1 else 0.0
    return {"file": os.path.basename(f), "cls": cls, "off": off, "status": meta["status"],
            "d_contact": d_c, "Fax3": at(F_ax, 3), "Fax8": at(F_ax, 8), "Fax_end": float(F_ax[-1]),
            "Fax_min": float(F_ax.min()), "Flat_max": float(F_lat.max()), "tau7_max": float(np.abs(tau7).max()),
            "tau7_8": at(np.abs(tau7), 8), "slope": slope,
            "ratio": float(np.abs(tau7).max() / max(abs(F_ax.min()), 0.5)),
            "d_enc_end": float(d_enc.min() if False else d_enc.max()), "d_cmd_end": float(d_cmd.max())}


FEATS = ["d_contact", "Fax3", "Fax8", "Fax_min", "Flat_max", "tau7_max", "tau7_8", "slope", "ratio"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sessions", nargs="+")
    ap.add_argument("--hole-offset", type=float, default=-0.04545)
    ap.add_argument("--csv", default=None)
    a = ap.parse_args()
    ra = RightAxial()
    rows = [r for s in a.sessions for f in sorted(glob.glob(os.path.join(s, "episode_*.npz")))
            for r in [features(f, ra, a.hole_offset)] if r]
    if a.csv:
        with open(a.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=[k for k in rows[0] if k != "off"])
            w.writeheader()
            w.writerows([{k: v for k, v in r.items() if k != "off"} for r in rows])
    classes = ["clean", "friction", "skew", "edge"]
    print(f"{'class':9s} {'n':>3s} " + " ".join(f"{k:>9s}" for k in FEATS) + "   statuses")
    for c in classes:
        G = [r for r in rows if r["cls"] == c]
        if G:
            med = [np.median([r[k] for r in G]) for k in FEATS]
            st = {}
            for r in G:
                st[r["status"]] = st.get(r["status"], 0) + 1
            print(f"{c:9s} {len(G):3d} " + " ".join(f"{v:9.2f}" for v in med) + f"   {st}")
    # nearest class centre, leave-one-repeat-out (repeat = position of the push among its offset's pushes)
    X = np.array([[r[k] for k in FEATS] for r in rows])
    y = np.array([r["cls"] for r in rows])
    rep, seen = [], {}
    for r in rows:
        key = (r["cls"], r["off"])
        seen[key] = seen.get(key, 0) + 1
        rep.append(seen[key])
    rep = np.array(rep)
    pred = np.empty(len(rows), dtype=object)
    for k in np.unique(rep):
        tr, te = rep != k, rep == k
        mu, sd = X[tr].mean(0), X[tr].std(0) + 1e-9
        cents = {c: ((X[tr][y[tr] == c] - mu) / sd).mean(0) for c in classes if np.any(y[tr] == c)}
        for i in np.where(te)[0]:
            xz = (X[i] - mu) / sd
            pred[i] = min(cents, key=lambda c: np.sum((xz - cents[c]) ** 2))
    print("\nleave-one-repeat-out confusion (rows = true, cols = predicted):")
    print(f"{'':9s} " + " ".join(f"{c:>8s}" for c in classes))
    for c in classes:
        print(f"{c:9s} " + " ".join(f"{np.sum((y == c) & (pred == p)):8d}" for p in classes))
    print(f"accuracy {np.mean(pred == y) * 100:.0f}% on {len(rows)} pushes")


if __name__ == "__main__":
    main()
