#!/usr/bin/env python3
"""Open 3rd_party/robotis_ffw/scene_zero_margin.xml (regenerate with
generate_zero_margin_peg_hole.py there) in the MuJoCo viewer, starting at the robot's
current /joint_states pose (read once at startup, subscribe only -- nothing is
published). Position-actuator targets are set to the same pose so the arms
hold it, and the Control sliders start from there.

  python3 view_zero_margin.py               # wait up to 5 s for /joint_states
  python3 view_zero_margin.py --no-sync     # start at the zero pose
"""
import argparse
import functools
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

print = functools.partial(print, flush=True)
SCENE = (Path(__file__).resolve().parent / ".." / "3rd_party" / "robotis_ffw" / "scene_zero_margin.xml").resolve()

# The no-gripper-joint model has the fingers welded at 0. In ffw_bg2.xml each
# finger body has a hinge about its own x at the body origin, all mimicking
# gripper_<s>_joint1 (polycoef 0 1); axis sign per body from those <joint>s.
FINGER_AXIS_SIGN = {"r1": 1.0, "r2": -1.0, "l1": -1.0, "l2": 1.0}


def pose_fingers(m, side, q):
    """Rotate the welded finger bodies as if gripper_<side>_joint1 = q."""
    for finger, sign in FINGER_AXIS_SIGN.items():
        b = m.body(f"gripper_{side}_rh_p12_rn_{finger}").id
        rot = np.zeros(4)
        mujoco.mju_axisAngle2Quat(rot, np.array([1.0, 0.0, 0.0]), sign * q)
        out = np.zeros(4)
        mujoco.mju_mulQuat(out, m.body_quat[b].copy(), rot)
        m.body_quat[b] = out


def read_joint_states(timeout):
    import rclpy
    from sensor_msgs.msg import JointState

    rclpy.init()
    node = rclpy.create_node("zero_margin_viewer_sync")
    got = {}
    node.create_subscription(JointState, "/joint_states",
                             lambda msg: got.update(zip(msg.name, msg.position)), 10)
    t_end = time.time() + timeout
    while not got and time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return got


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=float, default=5.0, help="seconds to wait for /joint_states")
    ap.add_argument("--no-sync", action="store_true")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(str(SCENE))
    d = mujoco.MjData(m)

    if not args.no_sync:
        js = read_joint_states(args.timeout)
        if not js:
            print(f"no /joint_states within {args.timeout:.0f} s -- starting at the zero pose")
        matched = []
        for j in range(m.njnt):
            name = m.joint(j).name
            if name in js:
                q = js[name]
                if m.jnt_limited[j]:
                    q = float(np.clip(q, *m.jnt_range[j]))
                d.qpos[m.jnt_qposadr[j]] = q
                matched.append(name)
        for a in range(m.nu):
            j = m.actuator_trnid[a][0]
            d.ctrl[a] = d.qpos[m.jnt_qposadr[j]]
        for side in ("l", "r"):
            name = f"gripper_{side}_joint1"
            if name in js:
                q = float(np.clip(js[name], 0.0, 1.125))   # range in ffw_bg2.xml
                pose_fingers(m, side, q)
                print(f"{name} = {q:.3f} rad (fingers posed, fixed for this session)")
        if js:
            missing = [m.joint(j).name for j in range(m.njnt) if m.joint(j).name not in js]
            print(f"synced {len(matched)}/{m.njnt} joints from /joint_states"
                  + (f"; not in the message: {missing}" if missing else ""))

    mujoco.mj_forward(m, d)
    mujoco.viewer.launch(m, d)


if __name__ == "__main__":
    main()
