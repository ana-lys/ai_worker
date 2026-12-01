#!/usr/bin/env python3
"""Kinematic MuJoCo replay of a record_joint_motion.py recording (.txt or .csv).

Sets qpos straight from the file (no physics), loops forever; close the viewer
to quit. Joints in the file but not in the model (wheels) are ignored.

Needs MuJoCo >= 3.13 for scene_smtm.xml; the collision_checker venv has it (4.0.1):
  ~/robotis_ws/src/ai_worker/ffw_collision_checker/scripts/.venv/bin/python \
      play_joint_motion.py ~/joint_motion_recordings/run_20261111_131358.txt
Options: --speed 0.5, --model <scene.xml>, --once
"""
import argparse
import csv
import os
import time

import mujoco
import mujoco.viewer
import numpy as np

DEFAULT_MODEL = os.path.expanduser(
    '~/robotis_ws/src/ai_worker/ffw_collision_checker/3rd_party/robotis_ffw/scene_smtm.xml')


def load_recording(path):
    with open(path) as f:
        lines = [ln for ln in f if not ln.startswith('#')]
    delim = '\t' if '\t' in lines[0] else ','
    rows = list(csv.reader(lines, delimiter=delim))
    header = rows[0]
    data = np.array([[float(x) for x in r] for r in rows[1:] if r])
    t = data[:, 0]
    cols = {}
    for i, h in enumerate(header[1:], start=1):
        if h == 'stamp' or h.endswith('_vel'):
            continue
        cols[h[:-4] if h.endswith('_pos') else h] = data[:, i]
    return t, cols


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('recording')
    p.add_argument('--model', default=DEFAULT_MODEL)
    p.add_argument('--speed', type=float, default=1.0)
    p.add_argument('--once', action='store_true')
    a = p.parse_args()

    t, cols = load_recording(a.recording)
    m = mujoco.MjModel.from_xml_path(a.model)
    d = mujoco.MjData(m)

    mapping = []  # (qpos addr, series)
    for name, series in cols.items():
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid >= 0:
            mapping.append((m.jnt_qposadr[jid], series))
    skipped = [n for n in cols if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) < 0]
    print(f'{len(t)} frames, {t[-1]:.2f} s; driving {len(mapping)} joints; ignored {skipped}')

    # joint-equality (gripper mimic) followers: q2 = c0 + c1*q1 + ...
    mimics = []
    for e in range(m.neq):
        if m.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT and m.eq_obj2id[e] >= 0:
            mimics.append((m.jnt_qposadr[m.eq_obj1id[e]], m.jnt_qposadr[m.eq_obj2id[e]],
                           m.eq_data[e, :5].copy()))

    def set_frame(i):
        for adr, s in mapping:
            d.qpos[adr] = s[i]
        for a1, a2, c in mimics:
            x = d.qpos[a2]
            d.qpos[a1] = c[0] + c[1] * x + c[2] * x**2 + c[3] * x**3 + c[4] * x**4
        mujoco.mj_forward(m, d)

    with mujoco.viewer.launch_passive(m, d) as v:
        while v.is_running():
            start = time.time()
            i = 0
            while v.is_running() and i < len(t):
                el = (time.time() - start) * a.speed
                i = int(np.searchsorted(t, el, side='right')) - 1
                set_frame(max(i, 0))
                v.sync()
                time.sleep(0.01)
                if el > t[-1]:
                    break
            if a.once:
                break
            time.sleep(1.0)  # pause at the end before looping


if __name__ == '__main__':
    main()
