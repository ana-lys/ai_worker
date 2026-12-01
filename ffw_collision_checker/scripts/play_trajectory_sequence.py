#!/usr/bin/env python3
# Copyright 2024 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Play back the glued 16-trajectory excitation sequence in the MuJoCo GUI.

Sim only -- no ROS, no hardware, no physics stepping. Loads
scene_inverse_kinematic.xml (same model the real IK solver uses) and
trajectory_sequence.json (written by excitation_trajectory_search --
16 Fourier excitation segments joined by collision-checked quintic
transitions). Every frame: evaluate whichever segment the current
(speed-scaled) elapsed time falls into, write qpos directly, then
mj_forward -- NOT mj_step -- to recompute poses and contacts for
rendering. mj_forward matches every non-integrating update in the real
IK solver (ffw_ik_solver.cpp never calls bare mj_kinematics); it still
does no time integration, but unlike mj_kinematics alone it keeps
d.contact live and accurate every frame instead of stale.

Usage:
    scripts/.venv/bin/python3 scripts/play_trajectory_sequence.py
    scripts/.venv/bin/python3 scripts/play_trajectory_sequence.py --speed 4
    scripts/.venv/bin/python3 scripts/play_trajectory_sequence.py --speed 16 --loop 1
    scripts/.venv/bin/python3 scripts/play_trajectory_sequence.py --sequence path/to/other.json
    scripts/.venv/bin/python3 scripts/play_trajectory_sequence.py --first-pose-only
"""
import argparse
import json
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

DEFAULT_SEQUENCE_PATH = Path(__file__).resolve().parent / "trajectory_sequence.json"
SCENE_PATH = (
    Path(__file__).resolve().parent.parent
    / "3rd_party" / "robotis_ffw" / "scene_inverse_kinematic.xml"
)

ARM_JOINTS = [f"arm_l_joint{i}" for i in range(1, 8)] + \
             [f"arm_r_joint{i}" for i in range(1, 8)]
RENDER_HZ = 60.0

# Custom contact display: red spheres only (MuJoCo's default contact-point
# and contact-force glyphs are disabled), alpha ramping from fully
# transparent at CONTACT_FAR_M down to fully opaque at CONTACT_NEAR_M.
# Anything farther than CONTACT_FAR_M is ignored entirely, not just faint.
CONTACT_NEAR_M = 0.1
CONTACT_FAR_M = 0.2
CONTACT_SPHERE_RADIUS = 0.02


def clearance_to_alpha(dist):
    """None if beyond CONTACT_FAR_M (ignore); else 0 at CONTACT_FAR_M
    ramping linearly to 1 at CONTACT_NEAR_M or closer."""
    if dist > CONTACT_FAR_M:
        return None
    t = (CONTACT_FAR_M - dist) / (CONTACT_FAR_M - CONTACT_NEAR_M)
    return float(np.clip(t, 0.0, 1.0))


def update_contact_markers(viewer, data):
    """Redraw viewer.user_scn each frame as red spheres at live contact
    points, sized by nothing but colored by clearance_to_alpha(dist)."""
    scn = viewer.user_scn
    scn.ngeom = 0
    identity_mat = np.eye(3).flatten()
    for i in range(data.ncon):
        if scn.ngeom >= scn.maxgeom:
            break
        c = data.contact[i]
        alpha = clearance_to_alpha(c.dist)
        if alpha is None:
            continue
        mujoco.mjv_initGeom(
            scn.geoms[scn.ngeom],
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=np.array([CONTACT_SPHERE_RADIUS, 0, 0]),
            pos=np.array(c.pos),
            mat=identity_mat,
            rgba=np.array([1.0, 0.0, 0.0, alpha], dtype=np.float32),
        )
        scn.ngeom += 1


def eval_fourier(joint, t):
    q = joint["q0"]
    a, b = joint["a"], joint["b"]
    for k in range(1, len(a) + 1):
        wt = k * joint["wf"] * t + joint["phase"]
        q += a[k - 1] / (k * joint["wf"]) * np.sin(wt) - b[k - 1] / (k * joint["wf"]) * np.cos(wt)
    return float(np.clip(q, joint["lo"], joint["hi"]))


def quintic_blend_matched(q0, v0, q1, v1, t, duration):
    """Quintic matching POSITION AND VELOCITY at both endpoints (boundary
    acceleration fixed at zero) -- see record_calibration_run.py for the
    real-hardware fault this fixes (a transition ending at v=0 while the
    next Fourier segment starts at a nonzero commanded velocity)."""
    t = np.clip(t, 0.0, duration)
    T = duration
    c0, c1, c2 = q0, v0, 0.0
    c3 = (20 * (q1 - q0) - (8 * v1 + 12 * v0) * T) / (2 * T**3)
    c4 = (30 * (q0 - q1) + (14 * v1 + 16 * v0) * T) / (2 * T**4)
    c5 = (12 * (q1 - q0) - (6 * v1 + 6 * v0) * T) / (2 * T**5)
    return c0 + c1 * t + c2 * t**2 + c3 * t**3 + c4 * t**4 + c5 * t**5


class Sequence:
    """Wraps the segment list from trajectory_sequence.json and answers
    "what are all 14 joint positions at this elapsed time," handling
    segment lookup and looping."""

    def __init__(self, path):
        with open(path) as f:
            data = json.load(f)
        self.segments = data["segments"]
        self.total_duration = data["total_duration_s"]

        # Precompute per-segment (start_time, end_time) for fast lookup.
        self._bounds = []
        t = 0.0
        for seg in self.segments:
            d = seg["duration_s"]
            self._bounds.append((t, t + d))
            t += d

    def pose_at(self, t_local):
        """t_local wrapped into [0, total_duration)."""
        t_local = t_local % self.total_duration
        for seg, (t0, t1) in zip(self.segments, self._bounds):
            if t_local <= t1 or seg is self.segments[-1]:
                t_in_seg = t_local - t0
                if seg["type"] == "fourier":
                    return np.array([eval_fourier(j, t_in_seg) for j in seg["joints"]])
                elif seg["type"] == "transition":
                    q_start = np.array(seg["q_start"])
                    q_end = np.array(seg["q_end"])
                    v_start = np.array(seg.get("v_start", np.zeros_like(q_start)))
                    v_end = np.array(seg.get("v_end", np.zeros_like(q_end)))
                    return quintic_blend_matched(q_start, v_start, q_end, v_end,
                                                  t_in_seg, seg["duration_s"])
                else:
                    raise ValueError(f"unknown segment type: {seg['type']}")
        raise RuntimeError("pose_at fell through -- shouldn't happen")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", type=Path, default=DEFAULT_SEQUENCE_PATH,
                         help="path to trajectory_sequence.json (default: alongside this script)")
    parser.add_argument("--speed", type=float, default=1.0,
                         help="playback speed multiplier: 1=realtime, 2=2x, 16=16x, etc.")
    parser.add_argument("--loop", type=int, default=1,
                         help="1 to loop forever, 0 to stop after one pass")
    parser.add_argument("--first-pose-only", action="store_true",
                         help="don't play the sequence -- just hold the sequence's t=0 "
                              "pose (the same pose move_arms_to_begin_pose() interpolates "
                              "to on the real robot), print its per-joint values and "
                              "self-collision clearance, and keep the viewer open on it "
                              "so you can eyeball it / manually pre-position the real arms "
                              "close to it before a real run")
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    data = mujoco.MjData(model)

    seq = Sequence(args.sequence)
    joint_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ARM_JOINTS]
    if any(j < 0 for j in joint_ids):
        missing = [n for n, j in zip(ARM_JOINTS, joint_ids) if j < 0]
        raise RuntimeError(f"joints not found in model: {missing}")

    print(f"Loaded {SCENE_PATH}")
    print(f"Loaded {args.sequence} -- {len(seq.segments)} segments, "
          f"{seq.total_duration:.1f}s of trajectory time")

    if args.first_pose_only:
        pose = seq.pose_at(0.0)
        for jid, q in zip(joint_ids, pose):
            data.qpos[model.jnt_qposadr[jid]] = q
        mujoco.mj_forward(model, data)

        print("\nFirst pose of the sequence (t=0.0s):")
        for name, q in zip(ARM_JOINTS, pose):
            print(f"  {name:>14s} = {q:+.4f} rad ({np.degrees(q):+.1f} deg)")

        if data.ncon == 0:
            print(f"\nNo contacts within the model's collision margin at this pose.")
        else:
            min_dist = min(c.dist for c in data.contact)
            status = "OK" if min_dist >= CONTACT_NEAR_M else "TOO CLOSE"
            print(f"\nMin self-collision distance at this pose: {min_dist:.4f} m  [{status}]  "
                  f"(safety threshold is {CONTACT_NEAR_M} m)")

        print("\nHolding this pose in the viewer -- compare it against the real robot's "
              "current arm pose before running for real. Close the viewer window to stop.")
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = False
            viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = False
            dt = 1.0 / RENDER_HZ
            while viewer.is_running():
                mujoco.mj_forward(model, data)
                update_contact_markers(viewer, data)
                viewer.sync()
                time.sleep(dt)
        return

    real_duration = seq.total_duration / args.speed
    print(f"Playing at {args.speed}x -> {real_duration:.1f}s ({real_duration/60:.2f} min) "
          f"wall-clock per pass, loop={'on' if args.loop else 'off'}")
    print("Close the viewer window to stop.")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # Only our own red spheres should be visible -- turn off MuJoCo's
        # default contact-point and contact-force glyphs.
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = False
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = False

        t0 = time.time()
        dt = 1.0 / RENDER_HZ
        last_reported_pct = -1
        while viewer.is_running():
            elapsed_wall = time.time() - t0
            t_traj = elapsed_wall * args.speed

            if not args.loop and t_traj >= seq.total_duration:
                print("Reached end of sequence (--loop 0). Done.")
                break

            pose = seq.pose_at(t_traj)
            for jid, q in zip(joint_ids, pose):
                data.qpos[model.jnt_qposadr[jid]] = q

            # mj_forward, matching every non-integrating update in the real
            # IK solver (ffw_ik_solver.cpp/ffw_ik_solver_teleop.cpp never
            # call bare mj_kinematics -- they always use mj_forward, even
            # when only site positions are needed). Still not mj_step: no
            # time integration, nothing here moves anything. Always fully
            # recomputes from the current qpos, so d.contact can't go
            # stale the way it did with mj_kinematics alone (which never
            # touches contacts at all, leaving whatever launch_passive's
            # internal one-time mj_forward() call happened to leave behind).
            mujoco.mj_forward(model, data)
            update_contact_markers(viewer, data)
            viewer.sync()

            pct = int(100 * (t_traj % seq.total_duration) / seq.total_duration)
            if pct != last_reported_pct and pct % 10 == 0:
                print(f"  {pct}% through sequence (t={t_traj % seq.total_duration:.1f}s)")
                last_reported_pct = pct

            time.sleep(dt)


if __name__ == "__main__":
    main()
