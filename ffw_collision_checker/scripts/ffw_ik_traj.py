#!/usr/bin/env python3
"""Python front end to bin/ffw_ik_traj (the C++ collision IK, no ROS).

Targets are the EE sites (left_gripper_site / right_gripper_site) in base_link,
[x, y, z, qw, qx, qy, qz] or a 4x4 matrix; None holds that EE. The model is the
IK scene (0.30 m pair detection band, no peg/hole geoms) with the teleop tuning:
d_safe 0.10 m, left<->right gripper bodies 0.01 m.

    from ffw_ik_traj import IKTraj
    with IKTraj() as ik:                       # one persistent solver process
        r = ik.solve(joints, target_r=T_r, frozen=["head", "lift"], gripper_r=0.98)
        r["trajectory"]   # (N, 17) qpos per solver step, order r["joint_names"]
        r["final"]        # q (dict), ee_l/ee_r, pos/rot errors, min_dist, closest contacts

    IKTraj.once(joints, target_l=...)          # a single call, new process

Command line (same options as the binary, e.g. --target-r "x y z qw qx qy qz"):
    python ffw_ik_traj.py --joints "arm_r_joint1=-0.47,..." --target-r "..."
"""
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
BIN = Path(os.environ.get("FFW_IK_TRAJ_BIN", HERE / "bin" / "ffw_ik_traj"))


def _pose7(T):
    if T is None:
        return None
    T = np.asarray(T, dtype=float)
    if T.shape == (7,):
        return T.tolist()
    if T.shape == (4, 4):
        from scipy.spatial.transform import Rotation as Rot
        x, y, z, w = Rot.from_matrix(T[:3, :3]).as_quat()
        return [*T[:3, 3].tolist(), w, x, y, z]
    raise ValueError("target must be [x y z qw qx qy qz] or a 4x4 matrix")


def _request(joints=None, q=None, target_l=None, target_r=None, **opts):
    req = {k: v for k, v in opts.items() if v is not None}
    if q is not None:
        req["q"] = [float(v) for v in q]
    elif joints is not None:
        req["joints"] = {k: float(v) for k, v in joints.items()}
    for key, T in (("target_l", target_l), ("target_r", target_r)):
        if T is not None:
            req[key] = _pose7(T)
    return req


def _finish(reply):
    if not reply.get("ok", False):
        raise RuntimeError(f"ffw_ik_traj: {reply.get('error_message', reply)}")
    reply["trajectory"] = np.asarray(reply["trajectory"], dtype=float)
    return reply


class IKTraj:
    """Persistent `ffw_ik_traj --serve` process: the model is loaded once."""

    def __init__(self, binary=BIN, model=None):
        cmd = [str(binary), "--serve"] + (["--model", str(model)] if model else [])
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def solve(self, joints=None, target_l=None, target_r=None, *, q=None, **opts):
        """joints: {name: rad/m} (missing = 0; gripper_*_joint1 accepted as finger angles).
        opts: the binary's request keys -- gripper_l, gripper_r, frozen, position_only,
        left_weight, right_weight, max_steps, tolerance, margin, pair_margins
        ([[prefix_a, prefix_b, d_safe], ...], replaces the default finger pair),
        nullspace_weight, inertia_weight, damping, step_size, arm_fold_weight,
        polish_steps (0 = teleop solve only), polish_tolerance, polish_arm_fold_weight, stride."""
        req = _request(joints, q, target_l, target_r, **opts)
        self.p.stdin.write(json.dumps(req) + "\n")
        self.p.stdin.flush()
        line = self.p.stdout.readline()
        if not line:
            raise RuntimeError(f"ffw_ik_traj exited (code {self.p.poll()})")
        return _finish(json.loads(line))

    def close(self):
        if self.p.poll() is None:
            self.p.stdin.close()
            self.p.wait(timeout=5)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    @staticmethod
    def once(joints=None, target_l=None, target_r=None, binary=BIN, **kw):
        with IKTraj(binary) as ik:
            return ik.solve(joints, target_l, target_r, **kw)


if __name__ == "__main__":
    sys.exit(subprocess.call([str(BIN)] + sys.argv[1:]))
