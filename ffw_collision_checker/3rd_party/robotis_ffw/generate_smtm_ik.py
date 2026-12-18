#!/usr/bin/env python3
"""IK-solver variant of the SG2 SMTM model.

  ffw_bg2_smtm.xml  ->  ffw_bg2_smtm_large_margin_no_gripper_joint.xml
                        scene_inverse_kinematic_smtm.xml

ffw_bg2_smtm.xml is itself generated (generate_smtm.py from ffw_bg2.xml + ee_frames.json +
smtm_collision.json). This script derives the variant that ffw_ik_solver_teleop /
ffw_ik_solver_test load with ik_scene:=scene_inverse_kinematic_smtm.xml, the same way
generate_no_gripper_joint.py derives the bg2 solver model from ffw_bg2.xml:

  - default geom margin 0.15, gap 0. The solver reads distances from mj_collision with
    a 0.30 m band (ffw_ik_solver.cpp assumes 0.30). MuJoCo >= 4 adds both geoms' margins,
    so 0.15 per geom reports a pair from 0.30 m (3.4.0 took the max and needed 0.30;
    0.15 halves the reported contacts' cost, ~1.75x faster solveStep). The sim model's
    margin 0 + gap trick does not work for the solver.
  - <flag nativeccd="disable"/>, like the bg2 solver model.
  - left_/right_ UA/UB reference sites (ffw_ik_solver.cpp looks them up by name).
  - every gripper joint removed (left gripper_l_joint1..4, right gripper_r_joint1): the QP
    is sized off m->nv, so gripper DOFs would become free IK variables. Their mimic
    equalities, actuators and actuatorfrc sensors go with them.
  - the right top jaw keeps its body; its hinge becomes gripper_r_hinge_site (pos = hinge
    point, z axis = hinge axis) plus <numeric name="gripper_r_jaw_range"> (open closed, rad),
    so the teleop viewer can swing the jaw (body pos/quat) from the gripper command, the
    same way it poses the left RH-P12 finger bodies.
  - the right-wrist gripper collision geoms (XM540 capsule, bottom jaw, bottom pad) are
    moved from arm_r_link7 into a welded child body gripper_r_jaw_smtm, so the solver's
    gripper_l_/gripper_r_ pair margin (1 cm instead of the global d_safe, teleop handover)
    covers the new right gripper like it covered the RH-P12. Masks unchanged (contype 64
    vs conaffinity 303 never hits the right lower arm), so no new contact pairs appear.

The site set (left/right_gripper_site TCPs, left/right_conn_origin_site, peg sites,
wrist_cam_r) is kept as is. Do not hand-edit the outputs; re-run this script
(CMakeLists.txt does it at build time).
"""
import re
import sys
from pathlib import Path

HERE = Path(__file__).parent
SRC = HERE / "ffw_bg2_smtm.xml"
DST = HERE / "ffw_bg2_smtm_large_margin_no_gripper_joint.xml"
SCENE_SRC = HERE / "scene_inverse_kinematic.xml"
SCENE_DST = HERE / "scene_inverse_kinematic_smtm.xml"

GRIPPER_JOINTS = ["gripper_l_joint1", "gripper_l_joint2", "gripper_l_joint3",
                  "gripper_l_joint4", "gripper_r_joint1"]
# right-wrist geoms that belong to the gripper (pair-margin prefix gripper_r_)
R_JAW_GEOMS = ["r_grip_motor", "r_grip_bot_cap1", "r_grip_bot_cap2", "r_grip_bot_tip", "r_pad_bot"]

# same reference sites and anchors as generate_no_gripper_joint.py
EXTRA_SITES = [
    ('left_3_site', '<site name="left_UA_site" type="sphere" size="0.03" pos="0.0 0 -0.275" quat="1 0 0 0" rgba="1.0 0.0 1.0 0.6"/>'),
    ('left_7_site', '<site name="left_UB_site" type="sphere" size="0.03" pos="0.0 0 0.2" quat="1 0 0 0" rgba="1.0 0.0 1.0 0.6"/>'),
    ('right_3_site', '<site name="right_UA_site" type="sphere" size="0.03" pos="0.0 0 -0.275" quat="1 0 0 0" rgba="1.0 0.0 1.0 0.6"/>'),
    ('right_7_site', '<site name="right_UB_site" type="sphere" size="0.03" pos="0.0 0 0.2" quat="1 0 0 0" rgba="1.0 0.0 1.0 0.6"/>'),
]


def once(t, old, new):
    n = t.count(old)
    if n != 1:
        sys.exit(f"expected exactly one match, found {n}: {old[:90]!r}")
    return t.replace(old, new, 1)


def main():
    t = SRC.read_text()

    # 1. margin band for the solver, CCD off
    t = once(t, '<geom margin="0.0" gap="0.0" />', '<geom margin="0.15" gap="0.0" />')
    if re.search(r'<geom (?![^>]*margin="0\.15")[^>]*margin=', t):
        sys.exit("a geom overrides margin locally -- check it before deriving the solver model")
    t = once(t, 'ls_iterations="20"/>', 'ls_iterations="20">\n    <flag nativeccd="disable"/>\n  </option>')
    t = re.sub(r'\n?  <keyframe>.*?</keyframe>\n?', '\n', t, flags=re.S)

    # 2. right top jaw: hinge -> site + jaw range numeric
    m = re.search(r'\n( *)<joint name="gripper_r_joint1"[^>]*pos="([^"]*)"[^>]*axis="([^"]*)"[^>]*range="([^"]*)"[^>]*/>', t)
    if not m:
        sys.exit("gripper_r_joint1 hinge not found")
    ind, hpos, haxis, hrange = m.groups()
    t = t.replace(m.group(0),
                  f'\n{ind}<!-- IK model: no jaw joint (QP sized off nv); the teleop viewer swings this body about this site -->'
                  f'\n{ind}<site name="gripper_r_hinge_site" type="sphere" size="0.004" pos="{hpos}" zaxis="{haxis}" rgba="1 1 0 0.6"/>', 1)
    t = once(t, '  </asset>', f'  </asset>\n\n  <custom>\n    <numeric name="gripper_r_jaw_range" data="{hrange}"/>\n  </custom>')

    # 3. remaining gripper joints, mimic equalities, actuators, sensors
    for j in GRIPPER_JOINTS[:4]:
        t, n = re.subn(r'\n *<joint name="' + j + r'"[^>]*/>', '', t)
        if n != 1:
            sys.exit(f"{j}: {n} joint lines")
    t, n = re.subn(r'\n *<joint joint1="gripper_[lr]_joint\d"[^>]*/>', '', t)
    if n != 3:
        sys.exit(f"expected 3 left mimic equalities, got {n}")
    t, n = re.subn(r'\n *<position name="[^"]*" joint="gripper_[lr]_joint1"[^>]*/>', '', t)
    if n != 2:
        sys.exit(f"expected 2 gripper actuators, got {n}")
    t, n = re.subn(r'\n *<actuatorfrc name="[^"]*" actuator="[^"]*gripper[^"]*"/>', '', t)
    if n != 2:
        sys.exit(f"expected 2 gripper sensors, got {n}")
    if re.search(r'(<joint name|joint|joint1|joint2|actuator)="[^"]*gripper_[lr]_joint', t):
        sys.exit("dangling gripper joint reference left")

    # 4. right gripper collision geoms -> welded child body gripper_r_jaw_smtm
    moved = []
    for g in R_JAW_GEOMS:
        mg = re.search(r'\n *(<geom group="3" name="' + g + r'"[^>]*/>)', t)
        if not mg:
            sys.exit(f"right jaw geom {g} not found")
        moved.append(mg.group(1))
        t = t.replace(mg.group(0), '', 1)
    ma = re.search(r'\n( *)<body name="gripper_r_mount_smtm">', t)
    ind = ma.group(1)
    block = (f'\n{ind}<!-- IK model: right gripper collision geoms in their own welded body (link7 frame) so the\n'
             f'{ind}     gripper_l_/gripper_r_ pair margin applies to them -->\n'
             f'{ind}<body name="gripper_r_jaw_smtm">\n'
             + ''.join(f'{ind}  {g}\n' for g in moved) +
             f'{ind}</body>')
    t = t.replace(ma.group(0), block + ma.group(0), 1)

    # 5. solver reference sites
    for anchor, site in EXTRA_SITES:
        ms = re.search(r'\n( *)<site name="' + anchor + r'"[^>]*/> *\n', t)
        if not ms:
            sys.exit(f"anchor site {anchor} not found")
        t = t.replace(ms.group(0), ms.group(0) + ms.group(1) + site + '\n', 1)

    t = t.replace('<!-- GENERATED by generate_smtm.py from ffw_bg2.xml -- edit the generator, not this file -->',
                  '<!-- AUTO-GENERATED by generate_smtm_ik.py from ffw_bg2_smtm.xml (itself generated by generate_smtm.py) -->\n'
                  '<!-- IK-solver variant: margin 0.15 (0.30 m pair band on MuJoCo >= 4), no gripper joints. Do not hand-edit; re-run the generators. -->', 1)
    t = once(t, '<mujoco model="ffw_bg2_smtm">', '<mujoco model="ffw_bg2_smtm_ik">')
    DST.write_text(t)

    scene = SCENE_SRC.read_text()
    scene = once(scene, '<include file="ffw_bg2_large_margin_no_gripper_joint.xml"/>',
                 '<include file="ffw_bg2_smtm_large_margin_no_gripper_joint.xml"/>\n'
                 '  <!-- live detected SMTM parts (mocap, visual only; generate_smtm_parts.py) -->\n'
                 '  <include file="smtm_parts_live.xml"/>')
    scene = once(scene, '<mujoco model="ffw scene alx6186">',
                 '<!-- AUTO-GENERATED by generate_smtm_ik.py from scene_inverse_kinematic.xml -->\n'
                 '<mujoco model="ffw scene smtm ik">')
    SCENE_DST.write_text(scene)
    print(f"wrote {DST.name}, {SCENE_DST.name}")
    print(f"  removed {len(GRIPPER_JOINTS)} gripper joints (jaw hinge -> gripper_r_hinge_site, range {hrange}),"
          f" moved {len(moved)} right jaw geoms to gripper_r_jaw_smtm, added {len(EXTRA_SITES)} UA/UB sites")


if __name__ == "__main__":
    main()
