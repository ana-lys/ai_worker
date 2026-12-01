#!/usr/bin/env python3
"""Play two trajectory_sequence JSONs side by side, in sync, on two copies of
the robot model the IK scene uses (ffw_bg2_large_margin_no_gripper_joint.xml,
RH-P12-RN on both wrists, same model as calibration and the recorder's checks) -- e.g. a sequence and its left/right mirror from derive_sequence.py.

Sim only: no ROS, no publishers. mj_forward on a local MjData, nothing steps.

The camera starts in front of the robots (looking back along -x), so each
robot's own left arm is on YOUR right. Robot A (--a) stands on the screen's
left, robot B (--b) on the screen's right. For a mirrored pair, B's LEFT arm
should do the mirror image of what A's RIGHT arm does, and vice versa.

Usage:
    compare_sequences_gui.py                       # chunk 01-11 vs its mirror, 4x
    compare_sequences_gui.py --speed 8
    compare_sequences_gui.py --a X.json --b Y.json
"""
import argparse
import sys
import time
import warnings
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from record_calibration_run import ALL_EXCITATION_JOINTS, LIFT_JOINT, LIFT_PRESET, Sequence  # noqa: E402

MODEL = HERE.parent / "3rd_party" / "robotis_ffw" / "ffw_bg2_large_margin_no_gripper_joint.xml"


def build_model(gap):
    parent = mujoco.MjSpec()
    parent.meshdir = str(MODEL.parent / "assets")
    parent.worldbody.add_light(pos=[0, 0, 3], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    parent.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[4, 4, 0.05], rgba=[0.85, 0.87, 0.9, 1])
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")  # solver-option merge notices from attach; irrelevant here
        for prefix, y in (("A_", -gap / 2), ("B_", gap / 2)):
            child = mujoco.MjSpec.from_file(str(MODEL))
            parent.attach(child, prefix=prefix, frame=parent.worldbody.add_frame(pos=[0, y, 0]))
    return parent.compile()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--a", type=Path, default=HERE / "trajectory_sequence_x025_chunk01-11.json")
    ap.add_argument("--b", type=Path, default=HERE / "trajectory_sequence_x025_chunk01-11_mirrored.json")
    ap.add_argument("--speed", type=float, default=4.0)
    ap.add_argument("--gap", type=float, default=1.6, help="distance between the two robots (m)")
    args = ap.parse_args()

    seq_a, seq_b = Sequence(args.a), Sequence(args.b)
    total = max(seq_a.total_duration, seq_b.total_duration)
    model = build_model(args.gap)
    data = mujoco.MjData(model)
    adr = {p: np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, p + n)]
                        for n in ALL_EXCITATION_JOINTS]) for p in ("A_", "B_")}
    for p in ("A_", "B_"):
        data.qpos[model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, p + LIFT_JOINT)]] = LIFT_PRESET

    print(f"A (screen left):  {args.a.name}")
    print(f"B (screen right): {args.b.name}")
    print(f"{total:.0f}s of sequence at {args.speed}x -> {total / args.speed / 60:.1f} min per pass, looping. "
          f"Close the window to stop.")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = [0.0, 0.0, 1.0]
        viewer.cam.distance = 3.6
        viewer.cam.azimuth = 180.0
        viewer.cam.elevation = -12.0
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = False
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = False
        t0 = time.time()
        while viewer.is_running():
            t = ((time.time() - t0) * args.speed) % total
            data.qpos[adr["A_"]] = seq_a.pose_at(t)
            data.qpos[adr["B_"]] = seq_b.pose_at(t)
            mujoco.mj_forward(model, data)
            try:
                viewer.set_texts([
                    (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                     f"A: {args.a.stem}\n{seq_a.segment_info_at(t)}", ""),
                    (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPRIGHT,
                     f"B: {args.b.stem}\n{seq_b.segment_info_at(t)}", ""),
                    (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                     f"t = {t:6.1f} / {total:.0f} s   ({args.speed}x, sim only)\n"
                     f"mirror check: B's LEFT arm = mirror of A's RIGHT arm", ""),
                ])
            except Exception:
                pass  # HUD is best-effort
            viewer.sync()
            time.sleep(1 / 60)


if __name__ == "__main__":
    main()
