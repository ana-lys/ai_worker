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
"""Regenerate ffw_bg2_large_margin_no_gripper_joint.xml from ffw_bg2.xml.

ffw_bg2.xml is the single hand-edited source of truth for the robot's
masses, inertias, link positions and geometry. This script mechanically
derives the variant the IK solver (ffw_ik_solver_teleop) actually loads,
so that fixes to ffw_bg2.xml (e.g. corrected link inertias) can never
silently drift out of sync with the live model the way they did before.

Applied on top of ffw_bg2.xml (which now itself uses margin=0.15, i.e. a 0.30 m
pair band on MuJoCo >= 4 where pair margins add, so no
margin override is needed here -- both files share one margin value):
  - <flag nativeccd="disable"/> added to <option>
  - 4 extra reference sites (left/right _UA_/_UB_site) that
    ffw_ik_solver.cpp looks up by name (id_lUA_, id_lUB_, id_rUA_,
    id_rUB_ in src/ffw_ik_solver.cpp) -- NOT present in ffw_bg2.xml
  - the 8 gripper <joint> elements removed (the QP solver in
    ffw_ik_solver.cpp sizes its whole problem off m->nv with no native
    way to exclude equality-coupled DOFs, so the finger joints are
    removed from the model entirely rather than frozen by name)
  - the corresponding gripper <equality> mimic constraints,
    <actuator> entries and <sensor> entries removed (dangling
    references to the removed joints/actuators would fail to compile)
  - <keyframe> blocks dropped (unused by the IK solver; ffw_bg2.xml's
    own keyframes are separately stale -- 19 qpos values for a 25-DOF
    model -- and not this script's concern)

Do not hand-edit the generated file -- edit ffw_bg2.xml and/or this
script instead, then re-run (CMakeLists.txt does this automatically
at build time).
"""
import re
import sys
from pathlib import Path

HERE = Path(__file__).parent
SRC = HERE / "ffw_bg2.xml"
DST = HERE / "ffw_bg2_large_margin_no_gripper_joint.xml"

GRIPPER_JOINT_NAMES = [
    "gripper_l_joint1", "gripper_l_joint2", "gripper_l_joint3", "gripper_l_joint4",
    "gripper_r_joint1", "gripper_r_joint2", "gripper_r_joint3", "gripper_r_joint4",
]

# (anchor line to insert after, new line to insert)
EXTRA_SITES = [
    ('<site name="left_3_site" type="sphere" size="0.05" pos="0 0 0.0" quat="1 0 0 0" rgba="0.0 0.0 1.0 0.6"/>',
     '            <site name="left_UA_site" type="sphere" size="0.03" pos="0.0 0 -0.275" quat="1 0 0 0" rgba="1.0 0.0 1.0 0.6"/>\n'),
    ('<site name="left_7_site" type="sphere" size="0.05" pos="0 0 0.0" quat="1 0 0 0" rgba="1.0 0.0 0.0 0.6"/>',
     '                    <site name="left_UB_site" type="sphere" size="0.03" pos="0.0 0 0.2" quat="1 0 0 0" rgba="1.0 0.0 1.0 0.6"/>\n'),
    ('<site name="right_3_site" type="sphere" size="0.05" pos="0 0 0.0" quat="1 0 0 0" rgba="0.0 0.0 1.0 0.6"/>',
     '            <site name="right_UA_site" type="sphere" size="0.03" pos="0.0 0 -0.275" quat="1 0 0 0" rgba="1.0 0.0 1.0 0.6"/>\n'),
    ('<site name="right_7_site" type="sphere" size="0.05" pos="0 0 0.0" quat="1 0 0 0" rgba="1.0 0.0 0.0 0.6"/>',
     '                    <site name="right_UB_site" type="sphere" size="0.03" pos="0.0 0 0.2" quat="1 0 0 0" rgba="1.0 0.0 1.0 0.6"/>\n'),
]


def main():
    text = SRC.read_text()

    # ffw_bg2.xml and this generated file are meant to share one margin
    # value now -- fail loudly if ffw_bg2.xml's own margin ever changes,
    # instead of silently generating a mismatched child.
    if 'margin="0.15"' not in text:
        sys.exit('ffw_bg2.xml no longer has margin="0.15" -- update this '
                  'script (and check whether the margins should still match)')

    # 1. Disable native CCD (matches the live file's <option> block).
    text, n = re.subn(
        r'(ls_iterations="20")/>',
        r'\1>\n    <flag nativeccd="disable"/>\n  </option>',
        text, count=1)
    if n != 1:
        sys.exit('could not find <option ... ls_iterations="20"/> to patch')

    # 2. Drop <keyframe> blocks entirely (unused by the IK solver).
    text = re.sub(r'\n?  <keyframe>.*?</keyframe>\n?', '\n', text, flags=re.DOTALL)

    lines = text.splitlines(keepends=True)
    out = []
    removed_joints = set()
    removed_actuators = set()
    removed_sensors = 0
    removed_equality = 0
    in_equality = False

    for line in lines:
        stripped = line.strip()

        if stripped.startswith('<equality'):
            in_equality = True
            out.append(line)
            continue
        if stripped.startswith('</equality'):
            in_equality = False
            out.append(line)
            continue
        if in_equality and 'gripper' in stripped:
            removed_equality += 1
            continue

        gripper_joint_match = next(
            (n for n in GRIPPER_JOINT_NAMES if f'<joint name="{n}"' in line), None)
        if gripper_joint_match:
            removed_joints.add(gripper_joint_match)
            continue

        if '<position' in line and 'gripper' in line and 'joint="gripper' in line:
            removed_actuators.add(line.strip())
            continue

        if '<actuatorfrc' in line and 'gripper' in line.lower():
            removed_sensors += 1
            continue

        out.append(line)

        for anchor, new_line in EXTRA_SITES:
            if anchor in line:
                out.append(new_line)

    missing_joints = set(GRIPPER_JOINT_NAMES) - removed_joints
    if missing_joints:
        sys.exit(f'never found joints to remove: {sorted(missing_joints)}')
    if removed_equality != 8:  # 6 <joint> constraints + 2 descriptive comments
        sys.exit(f'expected 8 gripper equality lines removed, got {removed_equality}')
    if len(removed_actuators) != 2:
        sys.exit(f'expected 2 gripper actuator lines removed, got {len(removed_actuators)}')
    if removed_sensors != 2:
        sys.exit(f'expected 2 gripper sensor lines removed, got {removed_sensors}')

    header = (
        '<!-- AUTO-GENERATED by generate_no_gripper_joint.py from ffw_bg2.xml -->\n'
        '<!-- Do not hand-edit this file -- edit ffw_bg2.xml and/or the generator -->\n'
        '<!-- script instead, then re-run it (CMakeLists.txt does this at build time). -->\n'
    )
    result = ''.join(out)
    result = result.replace('<mujoco model="ffw_bg2">', '<mujoco model="ffw_bg2">\n' + header, 1)

    DST.write_text(result)
    print(f'wrote {DST}')
    print(f'  stripped {len(removed_joints)} gripper joints, {removed_equality} equality '
          f'lines, {len(removed_actuators)} actuators, {removed_sensors} sensors')
    print(f'  added {len(EXTRA_SITES)} solver reference sites, nativeccd flag')


if __name__ == '__main__':
    main()
