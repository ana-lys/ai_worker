# Plan: gravity-baseline verification tool (C++, standalone from IKSolver)

Status: **deferred — recorded for later, not being implemented now.** This document exists so a
future session (or a future me) doesn't have to re-derive the reasoning from scratch.

---

## Context

Gravity-compensation / identification work for the ffw_sg2 arms is tracked in the companion
`PLAN.md` (rev 2, arms-only, currently at ~/Downloads/PLAN.md — not yet copied into this repo).
That plan's **Step 1 ("Baseline verification")** needs, per static arm pose: predicted holding
current from the model (`qfrc_bias(q, q̇=0) / K` per joint) compared against real present-current
feedback. K priors, gear ratios and the estimated rotor-inertia/armature (`Ia0`) for the three arm
actuator types (YM080-230-R099-RH, YM070-210-R099-RH, PH42-020-S300-R) already live in
`config/actuator_profiles.{yaml,csv,xml}` and `include/actuator_profiles.hpp`.

Explicit constraint carried over from that discussion: **`ffw_ik_solver.cpp` /
`ffw_ik_solver_teleop.cpp` stay single-purpose (IK solving only) — nothing here should be folded
into them.** This package already separates concerns into independent executables sharing
`ffw_ik_solver_lib` / the MuJoCo model (see `ffw_workspace_explorer.cpp`,
`excitation_trajectory_search.cpp` in `CMakeLists.txt`), so a gravity-baseline tool is just another
target in that same pattern, not a change to the solver.

Also explicitly out of scope for this tool and everything downstream of it right now: any
control-loop change (PD gain lowering, compliance/backdrivability tuning, an actual current/effort
feedforward reaching hardware). This tool only *verifies* the existing rough gravity model against
current feedback — it does not command anything.

## Decision (2026-09-24): calibrate against the IK scene's bg2 large-margin model

This robot runs the **non-SMTM** profile: the right gripper is an RH-P12-RN at ID 8, the
same as the left (ID 38). `ffw_sg2_smtm.xml` models the SMTM variant's right gripper instead
(XM430-W350 build, `gripper_r_base` + `gripper_r_finger`, 0.486 kg beyond J7 vs 0.564 kg on the
left), so every right-arm gravity/K fit done against it carried a wrong end mass. That
explains a large part of the "right arm reads 5-45% low" result from the first gravity checks.

- Gravity/K calibration uses the **same model the IK scene already uses**:
  `scene_inverse_kinematic.xml` -> `ffw_bg2_large_margin_no_gripper_joint.xml` (RH-P12-RN +
  wrist camera on both arms, 0.636 kg beyond J7 each side). The same model also drives the IK
  teleop (non-SMTM), radio IK, excitation search and the recorder's safety checks, so
  calibration and control share one model. (Its arm links differ from smtm's by up to 0.28 kg
  / 3.9 cm COM per link; the data below favours it.)
- Evidence (full 0.25x run, all-data fit, K in N·m/A, right/left ratio smtm -> IK-scene
  model): J1 0.92 -> 0.94, J3 0.91 -> 0.93, J4 0.94 -> 1.00, J5 0.88 -> 1.02, J6 0.85 -> 1.00,
  J7 0.63 -> 0.91. The earlier "right end +0.1-0.3 kg heavier" result was mostly the smtm
  model's XM430 right gripper. Left-arm K with the IK-scene model: J1 5.37, J2 5.78, J3 4.46,
  J4 2.80, J7 4.28 (chart 5.33 / 5.33 / 5.33 / 3.42 / 4.60). J2 stays about 18% lower on the
  right (0.82) with either model, so that one is specific to the shoulder, not the gripper.
- Do not calibrate against `ffw_sg2_smtm.xml` any more.
- `ffw_sg2_smtm.xml` and `scene_inverse_kinematic_smtm.xml` were **deleted** (2026-09-24, user
  decision: MuJoCo always simulates the physical sg2 with the bg2 large-margin model). The
  teleop IK solver no longer switches scene on `robot_model == "smtm"`; it always loads
  `scene_inverse_kinematic.xml`.
- Collision checking for excitation runs is unaffected: the recorder/generator use
  `scene_inverse_kinematic.xml` (bg2, RH-P12-RN both sides), and all current sequences also
  pass on the smtm model (min clearance 0.128 m either way).

## Options considered

**Option A — Standalone offline CLI tool** *(recommended starting point when this is picked up)*
New `src/gravity_baseline_check.cpp` + `add_executable`. Loads `ffw_bg2_large_margin_no_gripper_joint.xml` (via `scene_inverse_kinematic.xml`) once via plain
`mujoco.h` (no `rclcpp`, no ROS dependency at all). Takes a CSV of `(pose, per-joint measured
current)` rows — hand-recorded from a few static poses, or exported from `/joint_states`. For each
row: `mj_forward` at that `qpos` with `qvel=qacc=0`, read `d->qfrc_bias`, divide by `K` from
`actuator_profiles.hpp`, print `(joint, predicted, measured, error)`.
- Pros: zero risk, zero coupling to any live process, simplest to write and to trust.
- Cons: manual — readings have to be exported/pasted into a file each time.

**Option B — Small reusable library, CLI tool on top**
Pull the "load model, compute predicted current from qpos" logic into `include/gravity_model.hpp` +
`src/gravity_model.cpp` (e.g. `GravityModel::predictedCurrentA(const Eigen::VectorXd& qpos)`), then
Option A's CLI just calls it.
- Pros: same simplicity as A today; reusable later by a live node (Option C) or by Step 2/3 tooling
  without duplicating the `mj_forward`/`qfrc_bias`/`K` logic.
- Cons: one extra file split for no immediate benefit if this stays a one-off check.

**Option C — Separate live ROS2 diagnostic node**
New `add_executable(gravity_baseline_node ...)`, a small `rclcpp` node subscribing to
`/joint_states`, computing predicted-vs-measured continuously and logging/printing it (or writing
to CSV) while the arm is moved through poses by hand or via `scripts/record_calibration_run.py`.
Still a fully separate process from the IK solver.
- Pros: no manual copy-pasting of readings; watch the error live while positioning the arm.
- Cons: more moving parts — needs the `/joint_states` current/effort field confirmed first (open
  question: is it actually amps, or a load %/torque estimate needing conversion? not yet checked).
  More code than a quick pass/fail gate really needs.

## Recommendation for when this is picked back up

Start with **A**, structured internally like **B** (split the compute logic out even though only
the CLI uses it at first), so nothing is thrown away if Option C or PLAN.md Step 2/3 later want the
same `GravityModel` computation. Do not touch `ffw_ik_solver.cpp` / `ffw_ik_solver_teleop.cpp`.

## Prerequisites before implementing (unresolved as of writing this)

- A handful of static arm poses to hold and read current at (Step 1 of PLAN.md) — not yet chosen.
- Confirm what `/joint_states.effort` (or whatever the real current-readback source is) actually
  reports in units — needed for Option C, and useful to confirm even for A/B's manually-exported
  CSV.
