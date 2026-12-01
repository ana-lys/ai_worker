# MuJoCo geom margin (0.30 m) in the IK models

Snapshot 2026-10-12. Paths are relative to `ffw_collision_checker/` unless noted.

The IK models set one global default, `<geom margin="0.30" gap="0.0"/>`, and no geom
overrides it. It is a **detection margin**: MuJoCo reports a contact for any geom pair
closer than 0.30 m, so the solver sees obstacles well before real touching. It is not the
safety distance. The solver's real `d_safe` lives in C++ (`collision_margin`, see 3a) and
only works because it is smaller than 0.30.

## 1. Where the value comes from

| File | Role |
|---|---|
| `3rd_party/robotis_ffw/ffw_bg2.xml:19` | Source of the value |
| `3rd_party/robotis_ffw/generate_no_gripper_joint.py:76` | Exits if `ffw_bg2.xml` no longer contains `margin="0.30"` |
| → `3rd_party/robotis_ffw/ffw_bg2_large_margin_no_gripper_joint.xml:25` | IK model, included by `scene_inverse_kinematic.xml` (default) |
| `3rd_party/robotis_ffw/generate_no_finger.py` → `ffw_bg2_large_margin_no_finger.xml:26` | Same model without the 8 finger bodies, margin copied unchanged; included by `scene_inverse_kinematic_no_finger.xml` (`no_finger:=true`). Regenerate after any change |
| `3rd_party/robotis_ffw/generate_zero_margin_peg_hole.py:74` | Replaces the exact string `<geom margin="0.30" gap="0.0" />` with 0.0. A changed value trips the assert at line 85. Output `scene_zero_margin.xml` is used by `ffw_peg_hole_env/sim_backend.py` |

## 2. Code that loads the 0.30 model directly

- `src/ffw_ik_solver_teleop.cpp` (SpaceMouse / Quest unified teleop; scene picked by the `ik_scene` param, set from `no_finger` in `ffw_spacemouse/launch/spacemouse_unified_teleop.launch.py:312`)
- `src/ffw_ik_shadow_solver.cpp` (default `scene_inverse_kinematic_no_finger.xml`)
- `ffw_radio/src/radio_control_mapper.cpp:501`
- `src/ffw_ik_traj_cli.cpp`, `scripts/ffw_ik_traj.py`, `src/excitation_trajectory_search.cpp`,
  `src/ffw_workspace_explorer.cpp`, `src/ffw_ik_solver_test.cpp`, `src/proxsuite_example.cpp`
- Kinematics / FK only, where the margin has no effect: `scripts/survey_peg_hole_region.py`,
  `scripts/hole_contact_wrench.py`, `scripts/compare_sequences_gui.py`, `scripts/peg_hole_teach.py`,
  `ffw_peg_hole_env/ffw_peg_hole_env/reward.py`, and others

## 3. Code that depends on it indirectly

### a) `d_safe` must stay below 0.30

Contacts farther than the detection margin are never generated, so any `d_safe` above it is
silently ignored.

- `include/teleop_solver_config.hpp:35-38`: global `collision_margin = 0.10`; pair
  `gripper_l_` ↔ `gripper_r_` = 0.01. Teleop and the shadow solver multiply both by
  `collision_scale` (clamped to [0.2, 1.0]) (`ffw_ik_solver_teleop.cpp:2767-2771`,
  `ffw_ik_shadow_solver.cpp:303-304`)
- `ffw_radio/src/radio_control_mapper.cpp:544`: 0.10, not scaled by `collision_scale`
- The band from `d_safe` up to 0.30 is where the solver builds its collision cost early.
  Lowering 0.30 shrinks that band; raising it means more contacts to process each tick.

### b) 0.30 hardcoded as the "no contacts found" value

These would no longer match a changed margin:

- `src/ffw_ik_solver.cpp:322`, `:325` (`0.30 - collision_margin`), `:910`, `:936`
- `src/ffw_ik_solver_teleop.cpp:1387`
- `src/ffw_ik_traj_cli.cpp:304`, `:337`
- `src/ffw_ik_solver_test.cpp:219-220`

### c) Already out of date: assume the old `d_safe` of 0.155 m (now 0.10)

- `src/ffw_ik_solver_teleop.cpp:156`: the viewer only draws contact spheres with
  `dist <= 0.155`, hardcoded and ignoring the current `d_safe` and `collision_scale`
- `src/ffw_ik_solver_teleop.cpp:1389` comment ("0.155")
- `scripts/survey_peg_hole_region.py:19` docstring ("15.5 cm")
- `src/proxsuite_example.cpp:159` (0.155, overwritten to 0.10 at line 664)

### d) Fixed thresholds below 0.30 (fine while the margin stays at or above them)

- `src/ffw_ik_solver_teleop.cpp:2472`: `kRailContactTol = -0.002` (rail corrects only on real overlap)
- `src/ffw_workspace_explorer.cpp:147`: `dist < 0.02`
- `scripts/play_trajectory_sequence.py`: `CONTACT_FAR_M = 0.2` (contact marker fade)

## 4. Changing the margin

1. Edit `ffw_bg2.xml`, and update the hardcoded `"0.30"` strings in
   `generate_no_gripper_joint.py` and `generate_zero_margin_peg_hole.py`.
2. Regenerate in order: `generate_no_gripper_joint.py` → `generate_no_finger.py` →
   `generate_zero_margin_peg_hole.py`.
3. Replace the hardcoded 0.30 values in 3b, ideally with the model's `m->geom_margin`.
4. Keep `d_safe` × `collision_scale` (3a) well below the new margin.
5. Rebuild (`--symlink-install`) so the share copies of the XMLs update.
