#!/usr/bin/env python3
"""Replay the load-cell-calibrated axial force model over recorded pushes, to see
whether the friction / resistance build-up at the END of a push is detected.

Right arm (the peg): effort -> A (EFF_TO_A), K -> dtau, J^T weighted LS at the peg
site -> component along the peg axis. Same math as peg_hole_teach.EdgeForce.axial,
so the numbers are directly comparable to the stop rules.
Left arm (the hole): same through hole_contact_wrench (left j1..j7, hole site).

Reference per episode: median of the last 30 samples with s above the rim, exactly
like EdgeForce.
"""
import argparse, glob, json, os, sys
from collections import defaultdict
import numpy as np, mujoco

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hole_contact_wrench as hc

RJ = [f"arm_r_joint{i}" for i in range(1, 8)]
LJ = [f"arm_l_joint{i}" for i in range(1, 8)]


class ArmForce:
    def __init__(self, site, names):
        self.m = mujoco.MjModel.from_xml_path(str(hc.XML))
        self.d = mujoco.MjData(self.m)
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, site)
        ids = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names]
        self.names = names
        self.qadr = [self.m.jnt_qposadr[j] for j in ids]
        self.dadr = [self.m.jnt_dofadr[j] for j in ids]
        self.lift = self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, "lift_joint")]
        self.jp = np.zeros((3, self.m.nv))

    def site_z(self, q, lift):
        """World-z of the site for the given joints — a stand-in for the commanded
        insertion depth (cmd_r_z in the recording carries an absolute-pose offset)."""
        out = np.empty(len(q))
        for i in range(len(q)):
            self.d.qpos[self.qadr] = q[i]
            self.d.qpos[self.lift] = lift[i]
            mujoco.mj_kinematics(self.m, self.d)
            out[i] = self.d.site_xpos[self.site][2]
        return out

    def force(self, q, lift, eff):
        out = np.empty((len(q), 3))
        for i in range(len(q)):
            self.d.qpos[self.qadr] = q[i]
            self.d.qpos[self.lift] = lift[i]
            mujoco.mj_kinematics(self.m, self.d)
            mujoco.mj_comPos(self.m, self.d)
            mujoco.mj_jacSite(self.m, self.d, self.jp, None, self.site)
            J = self.jp[:, self.dadr]
            tau = hc.K * hc.EFF_TO_A * eff[i]
            F, *_ = np.linalg.lstsq(J.T / hc.SIGMA[:, None], tau / hc.SIGMA, rcond=None)
            out[i] = self.d.site_xmat[self.site].reshape(3, 3).T @ F
        return out


def replay(path, rf, lf):
    z = np.load(path, allow_pickle=True)
    cols, D, P = list(z["columns"]), z["data"], list(z["phases"])
    meta = json.loads(str(z["meta"]))
    c = lambda n: cols.index(n)
    ph = D[:, c("phase")].astype(int)
    s = D[:, c("height_m")]
    top = meta["top_m"]
    qr = D[:, [c("pos_" + n) for n in RJ]]
    ql = D[:, [c("pos_" + n) for n in LJ]]
    er = D[:, [c("eff_" + n) for n in RJ]]
    el = D[:, [c("eff_" + n) for n in LJ]]
    lift = D[:, c("pos_lift_joint")]
    Fr, Fl = rf.force(qr, lift, er), lf.force(ql, lift, el)
    above = np.where(s > top + 0.0005)[0]
    if len(above) < 30:
        return None
    ref_r = np.median(Fr[above[-30:], 0])
    ref_l = np.median(Fl[above[-30:], 0])
    push = np.where(np.isin(ph, [P.index(p) for p in ("push", "push_hold") if p in P]))[0]
    if len(push) < 50:
        return None
    prof = {k: v[push] for k, v in
            dict(s=s, t=D[:, c("t_s")], fax=Fr[:, 0] - ref_r, flat=np.hypot(Fr[:, 1], Fr[:, 2]),
                 F=Fl, dI7=D[:, c("eff_arm_l_joint7")],
                 qr=qr, ql=ql).items()}
    d = prof["dI7"] - np.median(D[above[-30:], c("eff_arm_l_joint7")])
    depth = top - prof["s"]
    return dict(meta=meta, depth=depth, fr=prof["fax"], flat=prof["flat"],
                Fl=prof["F"][:, 0] - ref_l, dI7=d, t=prof["t"], qr=prof["qr"], ql=prof["ql"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    a = ap.parse_args()
    rf = ArmForce("right_peg_site", RJ)
    lf = ArmForce("left_hole_site", LJ)
    eps = []
    for f in sorted(glob.glob(os.path.join(a.session, "episode_*.npz"))):
        r = replay(f, rf, lf)
        if r:
            eps.append(r)
    ok = [e for e in eps if e["meta"]["status"] == "ok"]
    print(f"{len(eps)} pushes ({len(ok)} ok)\n")

    # force vs depth profile, medians across ok pushes
    print("depth[mm]      right F_ax [N]      left F_ax [N]     left dI7 [mA]")
    bins = [(0, 3), (3, 6), (6, 9), (9, 12), (12, 15), (15, 18), (18, 21), (21, 24),
            (24, 27), (27, 30), (30, 33), (33, 36)]
    prof = defaultdict(list)
    for e in ok:
        for lo, hi in bins:
            m = (e["depth"] * 1000 >= lo) & (e["depth"] * 1000 < hi)
            if m.sum() > 3:
                prof[(lo, hi)].append((np.median(e["fr"][m]), np.median(e["Fl"][m]), np.median(e["dI7"][m])))
    for lo, hi in bins:
        v = np.array(prof[(lo, hi)])
        if len(v):
            print(f"  {lo:2d}-{hi:2d}   n={len(v):3d}   {np.median(v[:,0]):+7.2f}          "
                  f"{np.median(v[:,1]):+7.2f}        {np.median(v[:,2]):+8.1f}")

    print()
    for st in ("ok", "stall", "edge"):
        R = [e for e in eps if e["meta"]["status"].split()[0] == st]
        if not R:
            continue
        ends, peaks, dmax = [], [], []
        for e in R:
            tail = e["fr"][-30:]
            ends.append(np.median(tail))
            peaks.append(e["fr"][np.argmax(np.abs(e["fr"]))])
            dmax.append(e["depth"].max() * 1000)
        ends, peaks = np.array(ends), np.array(peaks)
        print(f"{st:6s} n={len(R):3d}  end-of-push F_ax {np.median(ends):+6.2f} N "
              f"(p10 {np.percentile(ends,10):+6.2f}, p90 {np.percentile(ends,90):+6.2f})   "
              f"peak |F_ax| {np.median(np.abs(peaks)):5.1f} N   depth {np.median(dmax):5.1f} mm")
        for thr in (4, 10, 25):
            n_end = int((ends < -thr).sum())
            n_any = int((np.array([e["fr"].min() for e in R]) < -thr).sum())
            print(f"         below -{thr:2d} N: at the end {n_end:2d}/{len(R)}   anywhere in the push {n_any:2d}/{len(R)}")

    # where does the rise start? per-push slope in the last 10 mm vs the middle
    print("\nfriction ramp, ok pushes (median over pushes):")
    for lo, hi in ((6, 12), (12, 18), (18, 22), (22, 40)):
        v = [np.median(e["fr"][(e["depth"]*1000 >= lo) & (e["depth"]*1000 < hi)])
             for e in ok if ((e["depth"]*1000 >= lo) & (e["depth"]*1000 < hi)).sum() > 3]
        if v:
            print(f"  {lo:2d}-{hi:2d} mm: {np.median(v):+6.2f} N   (n={len(v)})")


if __name__ == "__main__":
    main()
