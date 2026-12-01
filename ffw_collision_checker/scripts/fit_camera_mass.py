#!/usr/bin/env python3
"""Fit the wrist-camera mass and centre of mass per arm from gravity-only data, with the
torque constants anchored by the load-cell presses (fit_contact_model.py).

Why this split: the press K is fitted on current *changes* at nearly the same pose, so
gravity (and any CAD mass error) cancels -- K is mass-free. With K fixed, the gravity
current is linear in the camera's mass m and first moment m*c:

    I_j = ( g_rest,j(q) + Y_j(q) [m, m*c] ) / K_j,class + c_j

  g_rest   gravity torque of the model with the camera body's mass set to zero
  Y        point mass on arm_<s>_link7 at c (link7 frame): tau_j = 9.81*(m*Jz_j + (w_x,j (R m c)_y - w_y,j (R m c)_x))
  class    driving / backdriven / ambiguous per joint from sign(I * qd) and |qd| (the
           approach motion), using the drive / backdriven K from the presses
  c_j      per-joint current offset

Data: each press's zero-force approach window (the arm moving slowly towards the pad).
Held out by base pose, like the force evaluation. The camera COM is reported in link7
and in the gripper-site frame (x forward along the tool, z towards the camera side).

  .venv/bin/python fit_camera_mass.py
  .venv/bin/python fit_camera_mass.py --joints 1,2,3,4       # shoulder/elbow only
"""
import argparse
import glob

import mujoco
import numpy as np

import fit_contact_model as fc

G = 9.81


class GravityModel(fc.Model):
    def __init__(self):
        super().__init__()
        self.cam, self.l7, self.site_R = {}, {}, {}
        for arm, s in (("right", "r"), ("left", "l")):
            self.cam[arm] = self.m.body(f"camera_{s}_link").id
            self.l7[arm] = self.m.body(f"arm_{s}_link7").id
        # CAD camera as (m, m*c) in link7 frame, and the site orientation in link7
        mujoco.mj_kinematics(self.m, self.d)
        self.theta_cad = {}
        for arm in ("right", "left"):
            b, l7 = self.cam[arm], self.l7[arm]
            R7 = self.d.xmat[l7].reshape(3, 3)
            c = R7.T @ (self.d.xipos[b] - self.d.xpos[l7])
            mc = self.m.body_mass[b]
            self.theta_cad[arm] = np.r_[mc, mc * c]
            self.site_R[arm] = R7.T @ self.d.site_xmat[self.m.site(fc.SITE[arm]).id].reshape(3, 3)
        self.cam_mass0 = {a: self.m.body_mass[self.cam[a]] for a in self.cam}

    def rest_and_regressor(self, arm, q):
        """g_rest (7), Y (7 x 4) at q."""
        m, d = self.m, self.d
        b = self.cam[arm]
        m.body_mass[b] = 0.0
        g_rest, _ = self.gravity_jac(arm, q)
        m.body_mass[b] = self.cam_mass0[arm]
        l7 = self.l7[arm]
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        mujoco.mj_jac(m, d, jp, jr, d.xpos[l7], l7)
        dof = self.dadr[arm]
        jp, jr = jp[:, dof], jr[:, dof]
        R = d.xmat[l7].reshape(3, 3)
        Y = np.zeros((fc.NJ, 4))
        Y[:, 0] = G * jp[2]
        Y[:, 1:] = G * (np.outer(jr[0], R[1]) - np.outer(jr[1], R[0]))
        return g_rest, Y


def samples(presses, model, K2, sd2, sgnK, qd_min):
    """Per baseline: I (7), g_rest (7), Y (7x4), 1/K per joint (7), sigma (7)."""
    out = []
    cols = np.arange(fc.NJ)
    for meta, base, _ in presses:
        g_rest, Y = model.rest_and_regressor(meta["arm"], base["q"])
        qd = base["qd"]
        cl = np.where(base["I"] * sgnK * qd > 0, 0, 1)
        cl = np.where(np.abs(qd) < qd_min, 2, cl)
        out.append((meta, base["I"], g_rest, Y, 1.0 / K2[cl, cols], sd2[cl, cols]))
    return out


def fit(S, joints, theta_fixed=None):
    """Weighted LS for theta (4) and per-joint offsets c (7); theta_fixed pins theta."""
    nt = 0 if theta_fixed is not None else 4
    rows, rhs, w = [], [], []
    for _, I, g_rest, Y, invK, sd in S:
        for j in joints:
            r = np.zeros(nt + fc.NJ)
            if nt:
                r[:4] = Y[j] * invK[j]
            r[nt + j] = 1.0
            y = I[j] - g_rest[j] * invK[j]
            if theta_fixed is not None:
                y -= Y[j] @ theta_fixed * invK[j]
            rows.append(r)
            rhs.append(y)
            w.append(1.0 / max(sd[j], 0.05))
    A, b, w = np.array(rows), np.array(rhs), np.array(w)
    x = np.linalg.lstsq(A * w[:, None], b * w, rcond=None)[0]
    theta = x[:4] if nt else theta_fixed
    return theta, x[nt:]


def predict(S, theta, c):
    return np.array([(g_rest + Y @ theta) * invK + c for _, _, g_rest, Y, invK, _ in S])


def describe(theta, model, arm):
    m = theta[0]
    c7 = theta[1:] / m if abs(m) > 1e-6 else np.full(3, np.nan)
    cs = model.site_R[arm].T @ c7
    return m, c7, cs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--joints", default="1,2,3,4,5,6", help="joints used for the fit (1-based)")
    ap.add_argument("--qd-min", type=float, default=0.003,
                    help="approach joint speed (rad/s) needed to call it driving / backdriven")
    ap.add_argument("--dq-min", type=float, default=0.01)
    ap.add_argument("--folds", type=int, default=5)
    args = ap.parse_args()
    joints = [int(j) - 1 for j in args.joints.split(",")]

    fcols = (["Fx", "Fy", "Fz"], ["cp_x", "cp_y", "cp_z"])
    presses = [k for k in (fc.key_frames(p, fcols, 0.6) for p in sorted(glob.glob(str(fc.PROC / "*.csv"))))
               if k is not None]
    model = GravityModel()
    fc.build(presses, model)

    for arm in ("right", "left"):
        ap_ = [p for p in presses if p[0]["arm"] == arm]
        K2, _, sd2, _, K1, _ = fc.fit_joint_model(ap_, args.dq_min)
        S = samples(ap_, model, K2, sd2, np.sign(K1), args.qd_min)
        cad = model.theta_cad[arm]

        # held-out current error: CAD camera vs fitted camera (offsets fitted in both)
        gid = [(s[0]["session"], s[0]["pose"]) for s in S]
        err_cad, err_fit = [], []
        for test_g in fc.folds(gid, args.folds):
            tr = [s for s, g in zip(S, gid) if g not in test_g]
            te = [s for s, g in zip(S, gid) if g in test_g]
            I_te = np.array([s[1] for s in te])
            _, c0 = fit(tr, joints, theta_fixed=cad)
            err_cad.append(predict(te, cad, c0) - I_te)
            th, c1 = fit(tr, joints)
            err_fit.append(predict(te, th, c1) - I_te)
        err_cad, err_fit = np.vstack(err_cad), np.vstack(err_fit)

        th, _ = fit(S, joints)
        m0, c70, cs0 = describe(cad, model, arm)
        m1, c71, cs1 = describe(th, model, arm)
        print(f"\n== {arm} arm: {len(S)} zero-force poses, joints {args.joints} ==")
        print(f"  camera mass        CAD {m0 * 1000:6.0f} g    fitted {m1 * 1000:6.0f} g")
        print(f"  COM in link7 (mm)  CAD {np.round(c70 * 1000, 0)}   fitted {np.round(c71 * 1000, 0)}")
        print(f"  COM in site  (mm)  CAD {np.round(cs0 * 1000, 0)}   fitted {np.round(cs1 * 1000, 0)}"
              "   (site x = forward along tool, z = camera side)")
        dm = th[1:] - cad[1:]
        print(f"  first-moment change m*c (g*m, site frame): {np.round(model.site_R[arm].T @ dm * 1000, 1)}")
        print("  held-out RMS current error (A) per joint, CAD -> fitted:")
        for j in range(fc.NJ):
            a, b = np.sqrt((err_cad[:, j] ** 2).mean()), np.sqrt((err_fit[:, j] ** 2).mean())
            flag = "" if j in joints else "  (not in fit)"
            print(f"    J{j + 1}: {a:6.3f} -> {b:6.3f}{flag}")


if __name__ == "__main__":
    main()
