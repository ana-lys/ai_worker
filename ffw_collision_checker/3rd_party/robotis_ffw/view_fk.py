#!/usr/bin/env python3
"""Kinematic-only MuJoCo viewer: the Control sliders are joint angles, no physics.

These models inflate collision margins for the solver's distance queries, so they are
not meant to be stepped (mj_step fights its own contacts). This viewer only runs
mj_forward: each actuator's slider value is written to its joint's qpos, joints tied
by <equality joint> (gripper mimics) follow, and the scene is redrawn.

  ../../scripts/.venv/bin/python view_fk.py                # scene_smtm.xml
  ../../scripts/.venv/bin/python view_fk.py scene.xml
"""
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

path = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).with_name("scene_smtm.xml"))
m = mujoco.MjModel.from_xml_path(str(path))
d = mujoco.MjData(m)

# actuator -> qpos address of its joint
act_q = []
for a in range(m.nu):
    if m.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT:
        act_q.append((a, m.jnt_qposadr[m.actuator_trnid[a, 0]]))
# <equality joint>: q1 = c0 + c1*q2 + c2*q2^2 + ...
mimic = []
for e in range(m.neq):
    if m.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT and m.eq_obj2id[e] >= 0:
        mimic.append((m.jnt_qposadr[m.eq_obj1id[e]], m.jnt_qposadr[m.eq_obj2id[e]], m.eq_data[e, :5].copy()))

if m.nkey:
    mujoco.mj_resetDataKeyframe(m, d, 0)
for a, qa in act_q:                                   # sliders start at the current pose
    lo, hi = m.actuator_ctrlrange[a]
    d.ctrl[a] = np.clip(d.qpos[qa], lo, hi) if m.actuator_ctrllimited[a] else d.qpos[qa]

print(f"{path.name}: {len(act_q)} sliders -> joints, {len(mimic)} mimic joints; kinematics only (no mj_step)")
with mujoco.viewer.launch_passive(m, d) as v:
    while v.is_running():
        with v.lock():
            for a, qa in act_q:
                d.qpos[qa] = d.ctrl[a]
            for q1, q2, c in mimic:
                x = d.qpos[q2]
                d.qpos[q1] = c[0] + c[1] * x + c[2] * x**2 + c[3] * x**3 + c[4] * x**4
            d.qvel[:] = 0
            mujoco.mj_forward(m, d)
        v.sync()
        time.sleep(1 / 60)
