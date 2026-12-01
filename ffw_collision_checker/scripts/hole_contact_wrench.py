#!/usr/bin/env python3
"""Contact force / moment on the hole, from the left arm's joint currents.

The left arm only holds the hole, so a change of its joint torques from the
still baseline before a push is the contact load:
    dtau_j = K_j * (I_j - I_j,base)                (I in A from /joint_states effort)
    J_hole^T W = dtau   -> W = (F, M) at the hole tool point, weighted LS (sigma_j)
J_hole from the IK-scene model at the recorded left joints + lift. F/M are
expressed in the hole frame: ax = insertion axis (up), y/z across it.

K (N*m/A) and the effort->A scales are the load-cell calibration's
(gravity_baseline_plan.md, fit_contact_model.py); sigma_j is the per-joint
torque residual of that fit (stiction), so forces below ~10-20 N are noise.

Library: HoleWrench(model).wrench(names, pos, eff, eff_base) -> (F3, M3)
CLI:     summarise recorded peg_hole_teach sessions per push
  .venv/bin/python hole_contact_wrench.py recordings/peg_hole_teach/<session> [...]
"""
import argparse
import csv
import glob
import json
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
XML = HERE.parent / "3rd_party" / "robotis_ffw" / "ffw_bg2_large_margin_no_gripper_joint.xml"
LEFT = [f"arm_l_joint{i}" for i in range(1, 8)]
K = np.array([5.37, 5.78, 4.46, 2.80, 3.42, 3.42, 4.28])            # N*m/A
EFF_TO_A = np.array([0.13] * 3 + [0.25] * 3 + [0.001])               # /joint_states effort -> A
SIGMA = np.array([9.9, 8.2, 11.3, 8.2, 3.8, 5.4, 4.5])               # N*m, per-joint residual


class HoleWrench:
    def __init__(self, xml=XML, site="left_hole_site"):
        self.m = mujoco.MjModel.from_xml_path(str(xml))
        self.d = mujoco.MjData(self.m)
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, site)
        ids = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in LEFT]
        self.qadr = [self.m.jnt_qposadr[j] for j in ids]
        self.dadr = [self.m.jnt_dofadr[j] for j in ids]
        self.lift = self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, "lift_joint")]
        self.jp, self.jr = np.zeros((3, self.m.nv)), np.zeros((3, self.m.nv))

    def wrench(self, q_left, lift, eff_left, eff_base):
        """(F, M) on the hole in its frame (x = insertion axis up, y/z across), N / N*m."""
        self.d.qpos[self.qadr] = q_left
        self.d.qpos[self.lift] = lift
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        mujoco.mj_jacSite(self.m, self.d, self.jp, self.jr, self.site)
        J = np.vstack([self.jp[:, self.dadr], self.jr[:, self.dadr]])      # 6 x 7, world frame
        dtau = K * EFF_TO_A * (np.asarray(eff_left) - np.asarray(eff_base))
        A = (J.T / SIGMA[:, None])                                          # weighted: J^T W = dtau
        W, *_ = np.linalg.lstsq(A, dtau / SIGMA, rcond=None)
        R = self.d.site_xmat[self.site].reshape(3, 3)                       # site x = insertion axis
        return R.T @ W[:3], R.T @ W[3:]


def summarise(session, hw):
    rows = []
    for f in sorted(glob.glob(os.path.join(session, "episode_*.npz"))):
        z = np.load(f, allow_pickle=True)
        cols, D, P = list(z["columns"]), z["data"], list(z["phases"])
        meta = json.loads(str(z["meta"]))
        ph = D[:, cols.index("phase")].astype(int)
        names = [p for p in ("descend", "push", "push_hold") if p in P]
        idx = np.where(np.isin(ph, [P.index(p) for p in names]))[0]
        if len(idx) < 50 or meta.get("baseline_effort_left") is None:
            continue
        base = np.array(meta["baseline_effort_left"])
        q = D[idx][:, [cols.index("pos_" + n) for n in LEFT]]
        e = D[idx][:, [cols.index("eff_" + n) for n in LEFT]]
        lift = D[idx, cols.index("pos_lift_joint")]
        s = D[idx, cols.index("height_m")]
        FM = np.array([np.concatenate(hw.wrench(qq, ll, ee, base)) for qq, ll, ee in zip(q, lift, e)])
        F, M = FM[:, :3], FM[:, 3:]
        Fmag = np.linalg.norm(F, axis=1)
        k = int(np.argmax(Fmag))
        on = np.where(Fmag > 15.0)[0]
        rows.append({"session": os.path.basename(session), "episode": meta["episode"], "kind": meta["kind"],
                     "status": meta["status"], "progress": meta["progress"],
                     "off_y_mm": (meta["offset_peg_tool"] or np.eye(4).tolist())[1][3] * 1000,
                     "off_z_mm": (meta["offset_peg_tool"] or np.eye(4).tolist())[2][3] * 1000,
                     "F_peak": Fmag[k], "F_ax_at_peak": F[k, 0], "F_lat_at_peak": float(np.hypot(F[k, 1], F[k, 2])),
                     "M_tilt_peak": float(np.max(np.hypot(M[:, 1], M[:, 2]))), "M_roll_peak": float(np.max(np.abs(M[:, 0]))),
                     "s_contact_cm": float(s[on[0]] * 100) if len(on) else float("nan"),
                     "s_min_cm": float(s.min() * 100)})
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sessions", nargs="+")
    ap.add_argument("--csv", default=None)
    a = ap.parse_args()
    hw = HoleWrench()
    rows = [r for s in a.sessions for r in summarise(s, hw)]
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    for st in sorted({r["status"].split()[0] for r in rows}):
        R = [r for r in rows if r["status"].split()[0] == st]
        g = lambda k: np.nanmedian([r[k] for r in R])
        print(f"{st:6s} n={len(R):3d}: |F| peak {g('F_peak'):5.1f} N (F_ax {g('F_ax_at_peak'):+5.1f}, F_lat {g('F_lat_at_peak'):4.1f}), "
              f"M_tilt {g('M_tilt_peak'):4.2f} N*m, M_roll {g('M_roll_peak'):4.2f}, contact from s {g('s_contact_cm'):.2f} cm, "
              f"deepest {g('s_min_cm'):.2f} cm")
    return rows


if __name__ == "__main__":
    main()
