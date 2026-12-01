#!/usr/bin/env python3
"""Right-arm orientation sweep about a fixed ball centre: a kinematics check.

The IK goal point (right_gripper_site) is the ball centre. This script holds that
point fixed in base_link and slowly rotates the hand around it: roll, pitch, then
yaw (base_link axes through the ball centre), each 0 -> +A -> -A -> 0, with
A <= 30 deg.

What it checks
  goal integrity  The goal we send, the solver's achieved site pose, and the
                  measured-joint FK ball centre should all stay at the start
                  point. Drift in "achieved" points at the solver or goal path
                  (a rebase, leash). Drift in "measured" only points at tracking.
  ball offset     (--contact) Rest the ball LIGHTLY on the pad first (~3-8 N).
                  If the model's ball centre is the real one, the ball just spins
                  in place and the pad force stays flat. An offset error e (site
                  frame) moves the real centre by (R - R0) e, which the pad sees
                  as dF = k * depth change. The script fits e with --k (N/mm).

Every angle step is pre-checked with /ik_shadow/solve_ee_pose; each direction's
amplitude is cut back to the last angle that solves. Keys: SPACE/q abort
(returns to the start orientation).

  .venv/bin/python orientation_sweep_check.py --dry-run
  .venv/bin/python orientation_sweep_check.py --allow-motion [--contact] [--amp 30]
"""
import argparse
import contextlib
import csv
import json
import math
import sys
import threading
import time
from datetime import datetime

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from scipy.spatial.transform import Rotation as Rot, Slerp

from contact_force_episodes import (
    Abort, ContactRig, KeyWatch, RECORD_ROOT, fmt_v, pose_msg, wait_ready)

ARM = "right"
AMP_MAX_DEG = 30.0
RATE_DEG_S = 5.0            # slow: sweep speed
HOLD_EXTREME_S = 2.0
CTRL_DT = 0.01
LOG_EVERY = 2               # 50 Hz log
CHECK_STEP_DEG = 10.0
IK_POS_TOL, IK_ROT_TOL = 0.008, math.radians(2.0)   # the solver residual alone is ~5 mm at some poses
IK_MIN_CLEARANCE = 0.02
DRIFT_ABORT_M = 0.020       # measured ball centre > 20 mm from the start point -> abort
CONTACT_F_MAX_N = 30.0      # --contact: abort above this
FORCE_STALE_S, JOINT_STALE_S = 0.6, 0.5
AXES = {"roll(x)": np.array([1.0, 0, 0]), "pitch(y)": np.array([0, 1.0, 0]), "yaw(z)": np.array([0, 0, 1.0])}


def rot_about(axis, deg, R0):
    return Rot.from_rotvec(math.radians(deg) * axis).as_matrix() @ R0


class Sweep:
    def __init__(self, node, args):
        self.node, self.args = node, args
        self.rows = []
        self.keys = None
        self.F0 = np.zeros(2)
        self.tick = 0

    def ik_ok(self, p, R):
        req = self.node.SolveEePose.Request()
        req.solve_right, req.right_target = True, pose_msg(p, R)
        req.skip_goal_constraints = False
        fut = self.node.ik_client.call_async(req)
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > 3.0:
                return False, "timeout"
            time.sleep(0.005)
        r = fut.result()
        ok = (not r.right_clamped and r.right_dist_to_goal <= IK_POS_TOL
              and r.right_rot_to_goal <= IK_ROT_TOL and r.min_collision_dist >= IK_MIN_CLEARANCE)
        return ok, (f"{r.right_dist_to_goal * 1000:.1f}mm {math.degrees(r.right_rot_to_goal):.1f}deg "
                    f"clr {r.min_collision_dist * 1000:.0f}mm{' CLAMPED' if r.right_clamped else ''}")

    def plan(self, p0, R0, amp):
        """Per axis and sign: largest angle (multiple of CHECK_STEP_DEG, <= amp)
        whose every step from 0 solves."""
        lim = {}
        for name, ax in AXES.items():
            for sgn in (+1, -1):
                angles = list(np.arange(CHECK_STEP_DEG, amp + 1e-6, CHECK_STEP_DEG))
                if not angles or angles[-1] < amp - 1e-6:
                    angles.append(amp)
                good = 0.0
                for a in angles:
                    ok, info = self.ik_ok(p0, rot_about(ax, sgn * a, R0))
                    if not ok:
                        print(f"  {name} {sgn * a:+.0f} deg: FAILS ({info})")
                        break
                    good = float(a)
                lim[(name, sgn)] = good
                print(f"  {name} {'+' if sgn > 0 else '-'}: up to {good:.0f} deg")
        return lim

    def safety(self):
        now = time.monotonic()
        f = self.node.latest_force()
        js = self.node.latest_js()
        if js is None or now - js[0] > JOINT_STALE_S:
            raise Abort("joint_states stale")
        if self.args.contact:
            if f is None or now - f[0] > FORCE_STALE_S:
                raise Abort("force stale")
            if np.max(np.abs(f[1] - self.F0)) > CONTACT_F_MAX_N:
                raise Abort(f"pad force above {CONTACT_F_MAX_N} N")
        _, tcp, _ = self.node.fk(ARM, js[1])
        if np.linalg.norm(tcp - self.p0) > DRIFT_ABORT_M:
            raise Abort(f"measured ball centre drifted {np.linalg.norm(tcp - self.p0) * 1000:.1f} mm")
        k = self.keys.pressed() if self.keys else None
        if k in (" ", "q"):
            raise Abort("operator key")
        return f, js, tcp

    def send(self, R):
        m_T = np.eye(4)
        m_T[:3, :3] = R
        m_T[:3, 3] = self.p0
        self.node.publish_goal_ee(m_T)

    def log(self, axis_name, deg, R, f, js, tcp):
        self.tick += 1
        if self.tick % LOG_EVERY:
            return
        with self.node.lock:
            ach = self.node.achieved.get(ARM)
        T_site, _, _ = self.node.fk(ARM, js[1])
        row = dict(t=time.monotonic() - self.t0, axis=axis_name, deg=deg)
        for i, c in enumerate("xyz"):
            row[f"goal_{c}"] = self.p0[i]
            row[f"meas_{c}"] = tcp[i]
            row[f"ach_{c}"] = ach[1][i, 3] if ach else math.nan
        row["meas_drift_mm"] = np.linalg.norm(tcp - self.p0) * 1000
        row["ach_drift_mm"] = np.linalg.norm(ach[1][:3, 3] - self.p0) * 1000 if ach else math.nan
        row["meas_rot_err_deg"] = math.degrees((Rot.from_matrix(R).inv() * Rot.from_matrix(T_site[:3, :3])).magnitude())
        if f is not None:
            row["f0"], row["f1"] = f[1][0], f[1][1]
            row["df0"], row["df1"] = f[1][0] - self.F0[0], f[1][1] - self.F0[1]
        gq = Rot.from_matrix(R).as_quat()
        mq = Rot.from_matrix(T_site[:3, :3]).as_quat()
        row.update(goal_qx=gq[0], goal_qy=gq[1], goal_qz=gq[2], goal_qw=gq[3],
                   meas_qx=mq[0], meas_qy=mq[1], meas_qz=mq[2], meas_qw=mq[3])
        for n in self.node.js_names:
            row[f"q_{n}"], _, row[f"eff_{n}"] = js[1].get(n, (math.nan,) * 3)
        self.rows.append(row)

    def ramp(self, axis_name, ax, a_from, a_to):
        n = max(1, int(abs(a_to - a_from) / (RATE_DEG_S * CTRL_DT)))
        for i in range(1, n + 1):
            deg = a_from + (a_to - a_from) * i / n
            R = rot_about(ax, deg, self.R0)
            f, js, tcp = self.safety()
            self.send(R)
            self.log(axis_name, deg, R, f, js, tcp)
            time.sleep(CTRL_DT)

    def hold(self, axis_name, ax, deg, secs):
        R = rot_about(ax, deg, self.R0)
        t_end = time.monotonic() + secs
        while time.monotonic() < t_end:
            f, js, tcp = self.safety()
            self.send(R)
            self.log(axis_name, deg, R, f, js, tcp)
            time.sleep(CTRL_DT)

    def back_to_start(self, R_from):
        """Slerp the orientation back to R0 at the sweep rate (used on abort)."""
        ang = math.degrees((Rot.from_matrix(R_from).inv() * Rot.from_matrix(self.R0)).magnitude())
        n = max(1, int(ang / (RATE_DEG_S * 2 * CTRL_DT)))
        sl = Slerp([0, 1], Rot.from_matrix(np.array([R_from, self.R0])))
        for i in range(1, n + 1):
            self.send(sl([i / n]).as_matrix()[0])
            time.sleep(CTRL_DT)


def fit_offset(rows, R0, k_n_per_mm):
    """Least-squares tool-offset error e (site frame, m) from pad force: the real
    ball centre is c = p + R e, so depth change = -((R - R0) e) . n_up and
    dF = k * depth change (compression positive). The pad normal is +z (pushing -Z)."""
    A, b = [], []
    n_up = np.array([0, 0, 1.0])
    F_ref = None
    for r in rows:
        if "df1" not in r:
            continue
        F = abs(r["df1"])
        if F_ref is None:
            F_ref = F
        R = Rot.from_quat([r["goal_qx"], r["goal_qy"], r["goal_qz"], r["goal_qw"]]).as_matrix()
        A.append(-(n_up @ (R - R0)) * k_n_per_mm * 1000.0)
        b.append(F - F_ref)
    if len(A) < 20:
        return None
    A, b = np.array(A), np.array(b)
    e, res, rank, _ = np.linalg.lstsq(A, b, rcond=None)
    pred = A @ e
    return e, float(np.sqrt(np.mean((b - pred) ** 2))), float(np.ptp(b)), int(rank)


def main():
    global RATE_DEG_S, HOLD_EXTREME_S
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--amp", type=float, default=AMP_MAX_DEG, help="max angle per direction (deg, <= 30)")
    ap.add_argument("--rate", type=float, default=RATE_DEG_S, help="sweep speed deg/s (<= 20)")
    ap.add_argument("--hold", type=float, default=HOLD_EXTREME_S, help="hold at each extreme (s)")
    ap.add_argument("--allow-motion", action="store_true")
    ap.add_argument("--dry-run", action="store_true", help="plan + shadow-check only, publish nothing")
    ap.add_argument("--contact", action="store_true",
                    help="ball resting lightly on the pad: watch pad force and fit the ball-offset error")
    ap.add_argument("--yes", action="store_true",
                    help="don't wait for Enter (e.g. launched without a terminal); abort with "
                         "pkill -INT -f orientation_sweep_check")
    ap.add_argument("--k", type=float, default=3.0, help="--contact: pad stiffness N/mm (measured ~3)")
    args = ap.parse_args()
    amp = min(abs(args.amp), AMP_MAX_DEG)
    RATE_DEG_S = min(abs(args.rate), 20.0)
    HOLD_EXTREME_S = max(0.0, args.hold)
    if not (args.allow_motion or args.dry_run):
        raise SystemExit("this moves the right arm: pass --allow-motion (or --dry-run)")

    rclpy.init()
    node = ContactRig(allow_motion=args.allow_motion and not args.dry_run, arm=ARM, want_ik=True)
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    tf_ex = SingleThreadedExecutor()
    tf_ex.add_node(node.tf_node)

    def spin(e):
        try:
            e.spin()
        except Exception:
            pass
    threads = [threading.Thread(target=spin, args=(e,), daemon=True) for e in (ex, tf_ex)]
    for t in threads:
        t.start()

    sw = Sweep(node, args)
    try:
        wait_ready(node, need_marker=False)
        if not node.ik_client.wait_for_service(timeout_sec=3.0):
            raise SystemExit("/ik_shadow/solve_ee_pose not available")
        t_wait = time.monotonic()
        while ARM not in node.achieved and time.monotonic() - t_wait < 3.0:
            time.sleep(0.05)
        if ARM not in node.achieved:
            raise SystemExit("no /ik_solver/achieved_ee_pose_r (is the teleop solver running?)")
        with node.lock:
            T_ach = node.achieved[ARM][1].copy()
        _, tcp_meas, _ = node.fk(ARM)
        sw.p0, sw.R0 = T_ach[:3, 3].copy(), T_ach[:3, :3].copy()
        print(f"ball centre (solver) {fmt_v(sw.p0)}, measured {fmt_v(tcp_meas)}, "
              f"gap {np.linalg.norm(tcp_meas - sw.p0) * 1000:.1f} mm")
        if args.contact:
            f = node.latest_force()[1]
            print(f"pad force now f0 {f[0]:+.1f} N, f1 {f[1]:+.1f} N "
                  f"(rest the ball lightly, ~3-8 N; the tare is taken with the load cell unloaded)")
        print(f"\nShadow-checking the sweep (+-{amp:.0f} deg, {CHECK_STEP_DEG:.0f} deg steps)...")
        lim = sw.plan(sw.p0, sw.R0, amp)
        if args.dry_run:
            print("\ndry run: nothing published.")
            return

        steps = []
        for name, ax in AXES.items():
            ap_, an_ = lim[(name, +1)], lim[(name, -1)]
            if ap_ == 0 and an_ == 0:
                print(f"  skipping {name}: no angle solves")
                continue
            steps.append((name, ax, ap_, an_))
        total = sum((2 * a + 2 * b) / RATE_DEG_S + 2 * HOLD_EXTREME_S for _, _, a, b in steps)
        print(f"\nSweep takes ~{total:.0f} s. Keys: SPACE/q abort.")
        if not args.yes:
            input("Press Enter to take the right arm and start (Ctrl-C cancels)...")
        # --contact: raw force is used (the cell reads ~0 unloaded); the offset fit
        # works on force changes relative to the first sample.
        sw.t0 = time.monotonic()
        node.set_hold(True)
        time.sleep(0.3)
        R_last = sw.R0
        with (KeyWatch() if sys.stdin.isatty() else contextlib.nullcontext()) as kw:
            sw.keys = kw
            try:
                for name, ax, a_pos, a_neg in steps:
                    print(f"  {name}: 0 -> +{a_pos:.0f} -> -{a_neg:.0f} -> 0")
                    sw.ramp(name, ax, 0.0, a_pos)
                    R_last = rot_about(ax, a_pos, sw.R0)
                    sw.hold(name, ax, a_pos, HOLD_EXTREME_S)
                    sw.ramp(name, ax, a_pos, -a_neg)
                    R_last = rot_about(ax, -a_neg, sw.R0)
                    sw.hold(name, ax, -a_neg, HOLD_EXTREME_S)
                    sw.ramp(name, ax, -a_neg, 0.0)
                    R_last = sw.R0
                    sw.hold(name, ax, 0.0, 1.0)
                result = "ok"
            except Abort as e:
                result = f"abort: {e}"
                print(f"\n  ABORT: {e} -> back to the start orientation")
                sw.back_to_start(R_last)
            finally:
                node.set_hold(False)
                print("Released the arm to the SpaceMouse (external_hold off).")

        # report
        out = RECORD_ROOT / f"sweep_{datetime.now():%Y%m%d}" / f"right_{datetime.now():%H%M%S}"
        out.mkdir(parents=True, exist_ok=True)
        summary = dict(result=result, p0=sw.p0.tolist(), amp_deg=amp,
                       limits={f"{k[0]}{'+' if k[1] > 0 else '-'}": v for k, v in lim.items()})
        print("\nper axis (max over the sweep):")
        for name in AXES:
            rr = [r for r in sw.rows if r["axis"] == name]
            if not rr:
                continue
            d = dict(meas_drift_mm=max(r["meas_drift_mm"] for r in rr),
                     ach_drift_mm=max(r["ach_drift_mm"] for r in rr),
                     meas_rot_err_deg=max(r["meas_rot_err_deg"] for r in rr))
            if args.contact and "df1" in rr[0]:
                d["pad_F_range_N"] = float(np.ptp([abs(r["df1"]) for r in rr]))
            summary[name] = d
            print(f"  {name:9s} measured drift {d['meas_drift_mm']:5.1f} mm | solver drift {d['ach_drift_mm']:5.1f} mm | "
                  f"orientation err {d['meas_rot_err_deg']:4.1f} deg"
                  + (f" | pad force range {d['pad_F_range_N']:.1f} N" if "pad_F_range_N" in d else ""))
        if args.contact:
            fr = fit_offset(sw.rows, sw.R0, args.k)
            if fr:
                e, rms, span, rank = fr
                summary["offset_error_site_mm"] = (e * 1000).tolist()
                print(f"\nball-offset error (site frame, x = along the tool): {fmt_v(e)}  "
                      f"[fit rms {rms:.2f} N of {span:.1f} N span, rank {rank}/3, k={args.k} N/mm]")
                print("  -> if x is large, change the gripper_site z in ffw_bg2.xml by -x (site +x = link7 -z)")
        if sw.rows:
            keys = list(sw.rows[0].keys())
            for r in sw.rows:
                for k in r:
                    if k not in keys:
                        keys.append(k)
            with open(out / "samples.csv", "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=keys)
                w.writeheader()
                w.writerows(sw.rows)
        (out / "summary.json").write_text(json.dumps(summary, indent=2))
        print(f"\nsaved {len(sw.rows)} samples -> {out}")
    except KeyboardInterrupt:
        print()
    finally:
        if node.hold_active:
            node.set_hold(False)
        tf_ex.shutdown()
        ex.shutdown()
        for t in threads:
            t.join(timeout=1.0)
        node.tf_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
