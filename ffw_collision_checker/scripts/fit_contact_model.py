#!/usr/bin/env python3
"""Fit the per-joint torque constant from the load-cell presses, then evaluate the
end-to-end force estimate on held-out base poses (contact_force_episode_plan.md, §6).

Input: recordings_processed/<episode>.csv (process_contact_episodes.py output).

  1. Key frames. One per static hold: the settled tail of the hold (--tail), averaging
     force, contact point, q, qd and current over that window. The force is 10.8 Hz
     zero-order-held on 100 Hz rows, so the time average is the right average; the
     number of fresh load-cell samples in the window is kept and holds with too few are
     dropped. Each press also gets a zero-force key frame from its approach rows.

  2. K fit, per arm and joint, on changes so gravity cancels:
        actuator torque  tau = g(q) - J_c(q)^T F        (F = force ON the robot)
        I_hold - I_base = (tau_hold - tau_base) / K     (K signed: absorbs the effort sign)
     g from mj_rne at zero velocity on the IK-scene model, J_c = mj_jac at cp on the
     ball's body. Reported two ways:
       single K       one slope per joint against the press's zero (for comparison)
       joint model    one fit over all presses: a friction offset per press and joint
                      (where the joint stuck) + a K per joint *state* -- driving,
                      backdriven or stuck, from the joint's net motion over the press.
                      Gear efficiency separates the first two: K = sqrt(K_drv*K_back),
                      eta = sqrt(K_drv/K_back). See fit_joint_model().

  3. End-to-end, leave-one-base-pose-out (groups = arm, session, pose). Per fold, K and
     the joint noise sigma_j are fitted on the training presses, then for each test hold
        J_c^T F = g(q) - K*(I - c)        solved for F by weighted least squares.
     Two gravity sources:
        model:    g(q) - K*(I - c) with I_base = a*g(q)/K + c fitted on training baselines
                  (no information from the test press -- the deployment number)
        baseline: (g(q) - g(q_base)) - K*(I - I_base) using the press's own zero
                  (only the K / Jacobian error)
     Reported per arm x push direction: |error|, magnitude error, direction error, and
     the error along the best- and worst-observed force directions (SVD of the weighted
     J_c^T); sigma_worst = 1/s_min is the force noise along the worst one.

  .venv/bin/python fit_contact_model.py                       # main force estimate
  .venv/bin/python fit_contact_model.py --force full          # 100% pad bend
  .venv/bin/python fit_contact_model.py --force axis          # no pad bend
"""
import argparse
import csv
import glob
import math
import os
import re
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
PROC = HERE / "recordings_processed"
OUT = HERE / "fit_contact_out"
SCENE = HERE.parent / "3rd_party" / "robotis_ffw" / "scene_inverse_kinematic.xml"
PROFILES = HERE.parent / "config" / "actuator_profiles.yaml"

NJ = 7
# raw /joint_states effort -> amps. The driver reports YM080 current / 13 and YM070
# current / 25 (0.01 A per count); the PH42 on J7 reports raw counts of 1 mA
# (PH42-020-S300-R e-manual: Present Current unit 1 mA, rated 1.5 A, limit 4.5 A).
EFF_TO_A = np.array([13 * 0.01] * 3 + [25 * 0.01] * 3 + [0.001])
# J7 is clipped at the driver's 1.5 A current limit: a pinned reading says nothing about
# the torque (the joint yields), so those holds are left out of J7's fit and solve.
I_CLIP_A = np.array([np.inf] * 6 + [1.45])
SITE = {"right": "right_gripper_site", "left": "left_gripper_site"}
NAME_RE = re.compile(r"^(right|left)_(\w\w)_s(\d+)_p(\d+)_o(\d+)_")
MIN_FRESH = 3             # fresh load-cell samples needed in a hold's window


def joint_names(arm):
    s = "r" if arm == "right" else "l"
    return [f"arm_{s}_joint{j}" for j in range(1, NJ + 1)]


# ------------------------------------------------------------------------ key frames

def window_mean(rows, cols):
    return np.array([[float(r[c]) for c in cols] for r in rows]).mean(axis=0)


def key_frames(path, fcols, tail):
    """(meta, base, holds) for one processed press, or None."""
    m = NAME_RE.match(os.path.basename(path))
    if not m:
        return None
    arm, dcode, sess, pose, orient = m.groups()
    rows = list(csv.DictReader(open(path)))
    jn = joint_names(arm)
    qc = [f"q_{n}" for n in jn]
    qdc = [f"qd_{n}" for n in jn]
    ec = [f"eff_{n}" for n in jn]
    fx, cpc = fcols
    meta = dict(file=os.path.basename(path), arm=arm, dir=dcode, session=int(sess),
                pose=int(pose), orient=int(orient))

    appr = [r for r in rows if r["phase"] == "approach"]
    if len(appr) < 5:
        return None
    base = dict(q=window_mean(appr, qc), qd=window_mean(appr, qdc),
                I=window_mean(appr, ec) * EFF_TO_A,
                I_sd=np.array([[float(r[c]) for c in ec] for r in appr]).std(axis=0) * EFF_TO_A)

    holds = []
    levels = sorted({int(r["level"]) for r in rows if r["static"] == "1"})
    for lv in levels:
        st = [r for r in rows if r["static"] == "1" and int(r["level"]) == lv]
        st = st[int(len(st) * (1.0 - tail)):]
        if len(st) < 10:
            continue
        Fraw = np.array([float(r["F"]) for r in st])
        fresh = 1 + int(np.count_nonzero(np.diff(Fraw)))
        if fresh < MIN_FRESH:
            continue
        E = np.array([[float(r[c]) for c in ec] for r in st]) * EFF_TO_A
        holds.append(dict(level=lv, phase=st[0]["phase"], fresh=fresh, n=len(st),
                          F=window_mean(st, fx), cp=window_mean(st, cpc),
                          q=window_mean(st, qc), qd=window_mean(st, qdc),
                          I=E.mean(axis=0), I_sd=E.std(axis=0)))
    if not holds:
        return None
    return meta, base, holds


# --------------------------------------------------------------------------- model

class Model:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(str(SCENE))
        self.d = mujoco.MjData(self.m)
        self.qadr, self.dadr, self.body = {}, {}, {}
        for arm in ("right", "left"):
            jn = joint_names(arm)
            self.qadr[arm] = [self.m.joint(n).qposadr[0] for n in jn]
            self.dadr[arm] = [self.m.joint(n).dofadr[0] for n in jn]
            self.body[arm] = self.m.site_bodyid[self.m.site(SITE[arm]).id]

    def gravity_jac(self, arm, q, cp=None):
        """(g, Jc): arm-joint gravity torques at zero velocity, and the 3x7 translational
        Jacobian at world point cp on the ball's body (None when cp is None)."""
        d, m = self.d, self.m
        d.qpos[:] = m.qpos0
        d.qpos[self.qadr[arm]] = q
        d.qvel[:] = 0.0
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        res = np.zeros(m.nv)
        mujoco.mj_rne(m, d, 0, res)
        g = res[self.dadr[arm]].copy()
        if cp is None:
            return g, None
        jacp = np.zeros((3, m.nv))
        mujoco.mj_jac(m, d, jacp, None, np.asarray(cp, float), self.body[arm])
        return g, jacp[:, self.dadr[arm]].copy()


# ------------------------------------------------------------------------- fitting

def build(presses, model):
    """Attach model terms: tau0 = g(q) - Jc^T F per hold, g at the baseline."""
    for meta, base, holds in presses:
        base["g"], _ = model.gravity_jac(meta["arm"], base["q"])
        for h in holds:
            h["g"], h["J"] = model.gravity_jac(meta["arm"], h["q"], h["cp"])
            h["tau"] = h["g"] - h["J"].T @ h["F"]


def fit_K(presses, mode="baseline"):
    """Signed K per joint by least squares through the origin on changes.
    Returns K, residual sd (A), R^2, n."""
    X, Y = [], []
    for meta, base, holds in presses:
        if mode == "baseline":
            for h in holds:
                X.append(h["tau"] - base["g"])
                Y.append(h["I"] - base["I"])
        else:   # free per-press offset: demean over the press's holds
            if len(holds) < 2:
                continue
            T = np.array([h["tau"] for h in holds])
            I = np.array([h["I"] for h in holds])
            X.extend(T - T.mean(axis=0))
            Y.extend(I - I.mean(axis=0))
    X, Y = np.array(X), np.array(Y)
    inv_k = (X * Y).sum(axis=0) / (X * X).sum(axis=0)
    r = Y - X * inv_k
    sd = r.std(axis=0)
    r2 = 1.0 - (r ** 2).sum(axis=0) / ((Y - Y.mean(axis=0)) ** 2).sum(axis=0)
    return 1.0 / inv_k, sd, r2, len(X)


def power_class(dI, dq, sgnK, dq_min):
    """Per joint: 0 = driving (motor does work on the load), 1 = backdriven (the load
    pushes the joint back), 2 = too little motion to tell. From measured quantities only
    (current change x motion since the baseline), so a deployed estimator can do the same."""
    c = np.where(dI * sgnK * dq > 0, 0, 1)
    return np.where(np.abs(dq) < dq_min, 2, c)


STATES = ("drive", "back", "stuck")


def press_states(base, holds, x, sgnK, motion_min):
    """Per joint, the press's state from its motion from the zero-force baseline to the
    top hold (the same motion history power_class() sees per hold): 0 driving (moved the
    way its torque pushes), 1 backdriven, 2 stuck (moved < motion_min rad)."""
    dq = holds[-1]["q"] - base["q"]
    dx = x[-1] * sgnK
    st = np.where(dx * dq > 0, 0, 1)
    return np.where(np.abs(dq) < motion_min, 2, st)


def fit_joint_model(presses, motion_min):
    """One model for all presses, directions and poses, per joint j:

        I[p,h,j] = offset[p,j] + x[p,h,j] / K[j, state(p,j)]     x = actuator torque change

    offset: where joint j stuck in its friction band in press p (nuisance, one per press
    and joint). K per state: driving / backdriven / stuck -- gear efficiency makes the
    first two differ; K = sqrt(K_drv*K_back), eta = sqrt(K_drv/K_back). Linear in 1/K, so
    it is one least-squares fit: pooled within-press slopes.

    Returns K (3 x NJ), sd_within (3 x NJ, around the press offset), sd_base (3 x NJ,
    vs the press's zero-force baseline after the mean offset -- the error an estimator
    sees), n (3 x NJ presses), the single K, and off (3 x NJ): the mean offset vs the
    baseline, signed by the torque direction (I_change ~ off*sign(x) + x/K)."""
    K1, _, _, _ = fit_K(presses)
    sgnK = np.sign(K1)
    Sxy, Sxx = np.zeros((3, NJ)), np.zeros((3, NJ))
    per = []
    for meta, base, holds in presses:
        if len(holds) < 2:
            continue
        x = np.array([h["tau"] - base["g"] for h in holds])
        y = np.array([h["I"] - base["I"] for h in holds])
        st = press_states(base, holds, x, sgnK, motion_min)
        clipped = (np.abs(np.array([h["I"] for h in holds])) >= I_CLIP_A).any(axis=0)
        xc, yc = x - x.mean(axis=0), y - y.mean(axis=0)
        for j in range(NJ):
            if clipped[j]:
                continue
            Sxy[st[j], j] += xc[:, j] @ yc[:, j]
            Sxx[st[j], j] += xc[:, j] @ xc[:, j]
        per.append((st, x, y, xc, yc, clipped))
    inv = np.where(Sxx > 0, Sxy / np.where(Sxx > 0, Sxx, 1.0), 1.0 / K1)
    K = 1.0 / inv
    rw = [[[] for _ in range(NJ)] for _ in range(3)]
    rb = [[[] for _ in range(NJ)] for _ in range(3)]
    n = np.zeros((3, NJ), int)
    for st, x, y, xc, yc, clipped in per:
        for j in range(NJ):
            if clipped[j]:
                continue
            c = st[j]
            n[c, j] += 1
            rw[c][j].extend(yc[:, j] - xc[:, j] * inv[c, j])
            rb[c][j].extend(y[:, j] - x[:, j] * inv[c, j])
    sd_w = np.array([[np.std(rw[c][j]) if rw[c][j] else np.nan for j in range(NJ)] for c in range(3)])
    # the offset vs the zero-force baseline: the jump in current when the joint sticks at
    # the first hold. It follows the load direction, so it is kept signed by sign(x).
    off = np.zeros((3, NJ))
    ob = [[[] for _ in range(NJ)] for _ in range(3)]
    for st, x, y, xc, yc, clipped in per:
        for j in range(NJ):
            if clipped[j]:
                continue
            c = st[j]
            ob[c][j].extend((y[:, j] - x[:, j] * inv[c, j]) * np.sign(x[:, j]))
    for c in range(3):
        for j in range(NJ):
            if ob[c][j]:
                off[c, j] = np.mean(ob[c][j])
    sd_b = np.array([[np.std(np.array(ob[c][j]) - off[c, j]) if ob[c][j] else np.nan
                      for j in range(NJ)] for c in range(3)])
    return K, sd_w, sd_b, n, K1, off


def fit_gravity_map(presses, K):
    """Per joint I_base = a * g / K + c on the training baselines (a: gravity scale)."""
    G = np.array([b["g"] for _, b, _ in presses]) / K
    I = np.array([b["I"] for _, b, _ in presses])
    a, c = np.zeros(NJ), np.zeros(NJ)
    for j in range(NJ):
        A = np.column_stack([G[:, j], np.ones(len(G))])
        a[j], c[j] = np.linalg.lstsq(A, I[:, j], rcond=None)[0]
    return a, c


def solve_force(J, rhs, sig, I=None):
    """Weighted LS for F in J^T F = rhs. Returns F, V (rows: best..worst), s.
    Joints clipped at their current limit (I) get no weight."""
    if I is not None:
        sig = np.where(np.abs(I) >= I_CLIP_A, 1e9, sig)
    A = J.T / sig[:, None]
    b = rhs / sig
    F = np.linalg.lstsq(A, b, rcond=None)[0]
    _, s, Vt = np.linalg.svd(A, full_matrices=False)
    return F, Vt, s


def angle_deg(a, b):
    c = a @ b / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-12)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def folds(groups, k, seed=0):
    g = sorted(set(groups))
    rng = np.random.default_rng(seed)
    rng.shuffle(g)
    return [set(g[i::k]) for i in range(k)]


def evaluate(presses, k_folds, dq_min, blind_N):
    out = []
    cols = np.arange(NJ)
    for arm in ("right", "left"):
        ap = [p for p in presses if p[0]["arm"] == arm]
        gid = [(p[0]["session"], p[0]["pose"]) for p in ap]
        for test_g in folds(gid, k_folds):
            train = [p for p, g in zip(ap, gid) if g not in test_g]
            test = [p for p, g in zip(ap, gid) if g in test_g]
            if not train or not test:
                continue
            K2, _, sd2, _, K1, off2 = fit_joint_model(train, dq_min)
            _, sd1, _, _ = fit_K(train)
            a, c = fit_gravity_map(train, K1)
            for meta, base, holds in test:
                for h in holds:
                    dq = h["q"] - base["q"]
                    # current change from the load: vs the press's zero, or vs model gravity
                    dI = {"baseline": h["I"] - base["I"],
                          "model": h["I"] - (a * h["g"] / K1 + c)}
                    for gsrc in ("model", "baseline"):
                        # gravity torque change not already inside dI
                        g_ref = h["g"] - base["g"] if gsrc == "baseline" else np.zeros(NJ)
                        for kmode in ("joint", "single"):
                            # tau = g - J^T F  ->  J^T F = g_ref - K * dI
                            Fh, Vt, s = solve_force(h["J"], g_ref - K1 * dI[gsrc], np.abs(K1) * sd1, h["I"])
                            if kmode == "joint":
                                # label each joint from the torque the first estimate implies
                                # (sign of the actuator torque change x motion), then re-solve;
                                # a measured-current label flips on small changes
                                for _ in range(2):
                                    dtau = g_ref - h["J"].T @ Fh
                                    cl = power_class(dtau, dq, np.ones(NJ), dq_min)
                                    K, sig = K2[cl, cols], np.abs(K2[cl, cols]) * sd2[cl, cols]
                                    dI_load = dI[gsrc] - off2[cl, cols] * np.sign(dtau)
                                    Fh, Vt, s = solve_force(h["J"], g_ref - K * dI_load, sig, h["I"])
                            e = Fh - h["F"]
                            out.append(dict(
                                meta, level=h["level"], gravity=gsrc, K=kmode,
                                F_meas=float(np.linalg.norm(h["F"])),
                                err_N=float(np.linalg.norm(e)),
                                mag_err_N=float(np.linalg.norm(Fh) - np.linalg.norm(h["F"])),
                                dir_err_deg=angle_deg(Fh, h["F"]),
                                err_best_N=float(abs(e @ Vt[0])),
                                err_worst_N=float(abs(e @ Vt[-1])),
                                sigma_worst_N=float(1.0 / s[-1]),
                                blind=int(1.0 / s[-1] > blind_N),
                                Fx=h["F"][0], Fy=h["F"][1], Fz=h["F"][2],
                                Fx_hat=Fh[0], Fy_hat=Fh[1], Fz_hat=Fh[2]))
    return out


# ------------------------------------------------------------------------ reporting

def prior_K():
    try:
        import yaml
        y = yaml.safe_load(open(PROFILES))
    except Exception:
        return {}
    k = {}
    for t in y.get("actuator_types", {}).values():
        for n in t.get("joints", []):
            k[n] = t.get("k_nm_per_a")
    return k


def print_K(presses, dq_min):
    kp = prior_K()
    print("\n== K fit (N m/A, drive direction; sign = effort sign convention) ==")
    for arm in ("right", "left"):
        ap = [p for p in presses if p[0]["arm"] == arm]
        if not ap:
            continue
        Kb, sdb, r2b, n = fit_K(ap, "baseline")
        dirs = sorted({p[0]["dir"] for p in ap})
        Kd = {d: fit_K([p for p in ap if p[0]["dir"] == d])[0] for d in dirs}
        K2, sdw, sdb2, n2, _, _ = fit_joint_model(ap, dq_min)
        print(f"\n{arm}: {len(ap)} presses, {n} holds")
        print(f"{'':<14}{'':>7}{'-- single K vs zero --':>26} |{'-- joint model: K per state (presses) --':>48} |")
        hdr = (f"{'joint':<14}{'prior':>7}{'K':>8}{'sd A':>7}{'R2':>6}{'':>5} |"
               f"{'drive':>12}{'back':>12}{'stuck':>12}{'K':>6}{'eta':>6} |{'sd in':>7}{'sd base':>8}")
        print(hdr)
        for j, name in enumerate(joint_names(arm)):
            pk = kp.get(name)
            eta = math.sqrt(K2[0, j] / K2[1, j]) if K2[0, j] / K2[1, j] > 0 else float("nan")
            Km = math.sqrt(K2[0, j] * K2[1, j]) if K2[0, j] * K2[1, j] > 0 else float("nan")
            st = "".join(f"{K2[c, j]:>7.2f} ({n2[c, j]:>3d})" for c in range(3))
            print(f"{name:<14}{(f'{pk:.2f}' if pk else '-'):>7}{Kb[j]:>8.2f}{sdb[j]:>7.2f}{r2b[j]:>6.2f}{'':>5} |"
                  f"{st}{Km:>6.2f}{eta:>6.2f} |{sdw[0, j]:>7.2f}{sdb2[0, j]:>8.2f}")
        print("  per push direction, single K:  " + "  ".join(
            f"{d}: " + " ".join(f"{v:.1f}" for v in Kd[d]) for d in dirs))


def print_eval(res, blind_N):
    print("\n== End-to-end, leave-one-base-pose-out (medians; blind = sigma_worst > "
          f"{blind_N:.0f} N, counted only; medians over all holds) ==")
    print(f"{'arm':<6}{'dir':<4}{'gravity':<9}{'K':<7}{'holds':>6}{'blind':>6}{'|F|':>7}{'|e|':>7}"
          f"{'mag':>7}{'deg':>6}{'best':>7}{'worst':>7}{'sig_w':>7}")
    keys = sorted({(r["arm"], r["dir"], r["gravity"], r["K"]) for r in res})
    for arm, d, gsrc, km in keys:
        rs = [r for r in res if (r["arm"], r["dir"], r["gravity"], r["K"]) == (arm, d, gsrc, km)]
        ok = rs
        nb = sum(r["blind"] for r in rs)
        med = lambda k: float(np.median([r[k] for r in ok]))
        print(f"{arm:<6}{d:<4}{gsrc:<9}{km:<7}{len(rs):>6}{nb:>6}{med('F_meas'):>7.1f}"
              f"{med('err_N'):>7.1f}{med('mag_err_N'):>+7.1f}{med('dir_err_deg'):>6.1f}"
              f"{med('err_best_N'):>7.1f}{med('err_worst_N'):>7.1f}{med('sigma_worst_N'):>7.1f}")


def write_csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--force", choices=["main", "full", "axis"], default="main",
                    help="pad-bend variant of the measured force / contact point")
    ap.add_argument("--tail", type=float, default=0.6,
                    help="fraction of each static hold (its end) used for the key frame")
    ap.add_argument("--folds", type=int, default=5)
    ap.add_argument("--dq-min", type=float, default=0.01,
                    help="joint motion (rad) needed to call it driving / backdriven rather than stuck")
    ap.add_argument("--blind-N", type=float, default=30.0,
                    help="flag a hold as blind when the force sd along its worst direction exceeds this")
    ap.add_argument("--min-level-N", type=float, default=0.0,
                    help="drop holds below this measured force")
    args = ap.parse_args()

    s = "" if args.force == "main" else f"_{args.force}"
    fcols = ([f"Fx{s}", f"Fy{s}", f"Fz{s}"],
             [f"cp{s}_x", f"cp{s}_y", f"cp{s}_z"] if s else ["cp_x", "cp_y", "cp_z"])

    presses = []
    for p in sorted(glob.glob(str(PROC / "*.csv"))):
        kf = key_frames(p, fcols, args.tail)
        if kf is None:
            continue
        meta, base, holds = kf
        # back-off holds (--unload-steps) reverse the joint motion; they need their own
        # state labels before they can enter the fit -- not handled yet
        holds = [h for h in holds if np.linalg.norm(h["F"]) >= args.min_level_N and h["phase"] != "backoff"]
        if holds:
            presses.append((meta, base, holds))
    nh = sum(len(h) for _, _, h in presses)
    print(f"{len(presses)} presses, {nh} hold key frames (force variant: {args.force}, tail {args.tail})")

    model = Model()
    build(presses, model)
    print_K(presses, args.dq_min)
    res = evaluate(presses, args.folds, args.dq_min, args.blind_N)
    print_eval(res, args.blind_N)

    OUT.mkdir(exist_ok=True)
    kf_rows = []
    for meta, base, holds in presses:
        for h in holds:
            row = dict(meta, level=h["level"], fresh=h["fresh"], n=h["n"])
            row.update({f"F{a}": v for a, v in zip("xyz", h["F"])})
            row.update({f"cp_{a}": v for a, v in zip("xyz", h["cp"])})
            for j in range(NJ):
                row[f"q{j + 1}"] = h["q"][j]
                row[f"qd{j + 1}"] = h["qd"][j]
                row[f"I{j + 1}"] = h["I"][j]
                row[f"Isd{j + 1}"] = h["I_sd"][j]
                row[f"dI{j + 1}"] = h["I"][j] - base["I"][j]
                row[f"tau{j + 1}"] = h["tau"][j]
                row[f"dtau{j + 1}"] = h["tau"][j] - base["g"][j]
            kf_rows.append(row)
    write_csv(OUT / f"keyframes_{args.force}.csv", kf_rows)
    write_csv(OUT / f"eval_{args.force}.csv", res)
    print(f"\nwrote {OUT}/keyframes_{args.force}.csv and eval_{args.force}.csv")


if __name__ == "__main__":
    main()
