# Marker-frame teleop + standardized override (plan, grilled 2026-10-13)

## Goal

1. A second launch for teleop with EE goals defined in `marker_frame` (the
   AprilTag board frame from the marker EKF). Moving the base keeps the EEs
   fixed in `marker_frame`; the SpaceMouse moves them in `marker_frame` axes.
   `spacemouse_unified_teleop.launch.py` stays the base_link teleop with
   unchanged behaviour.
2. One standardized way for any source (SpaceMouse, Logitech, scripts, the
   HIL-SERL gateway) to command arms, grippers, base, lift and head, with
   explicit ownership. Replaces the "fake Quest" override line.
3. SpaceMouse and Logitech usable jointly; SpaceMouse is always the default and
   needs nothing else to be present.

## Current architecture (as found)

- `joy_hand` (one node per arm, ffw_spacemouse/src/joy_hand.cpp, ~1550 lines):
  SpaceMouse -> absolute EE goal in `ee_goal_frame` (base_link) at 100 Hz on
  `/spacemouse/<arm>/ee_target_pose`; the solver consumes these as DELTAS
  (accum/rebase). Also hosts the Quest state machine, local + global limit
  boxes, EE RPY soft locks, external_hold.
- Override / script path ("fake Quest"): `/spacemouse/<arm>/external_hold`
  (joy_hand goes silent, 1 s keep-alive), `/quest/<arm>/ee_target_pose`
  (ABSOLUTE goals), `/quest/<arm>/state` (CTRL/APPROACH/TRACK, which also sets
  the solver leash 1.5 / 6 cm), `/quest/<arm>/trigger` (gripper, TRACK only).
- Solver side channels: `/teleop_goal_source` (ee/rail/rail_free), `/qpos_rail`,
  `/teleop_locks`, `/teleop_mode` (ARM/BASE), BASE-mode lift via fake `/left/joy`
  z pulses (also used by the Logitech).
- Base: `joy_base` / `logitech_base_teleop` publish `/cmd_vel` directly; the only
  arbitration is `/logitech/base_active` (Logitech take-over by a 2 s hold).
- Marker: ffw_odom marker EKF -> TF base_link -> marker_frame, `/marker_ekf_odom`.
- Users of the override line (to migrate): ffw_collision_checker scripts
  ee_goal_override, ee_handover_episodes, ee_pair_episodes, ee_shadow_move,
  contact_force_episodes, orientation_sweep_check, peg_hole_{autotune, random,
  safe_setup, stroke}; ffw_zmqinterface gateway_node (HIL-SERL);
  ffw_depthai head_cam_calib_capture (base claim); quest_to_ros2.py (deleted).

## Findings from this session that the design must respect

- **IK teleop owns the lift.** `ffw_ik_solver_teleop` streams its solved lift
  position every cycle (`/leader/joystick_controller_right/joint_trajectory`,
  ffw_ik_solver_teleop.cpp:1109); `lift_controller` action goals are silently
  overridden (they even report success). Lift commands (D7) must go through the
  solver: EE-goal z shift, or its qpos rail (`/teleop_goal_source rail` +
  `/qpos_rail`, as ik_solver_cli and head_cam_calib_capture do).
- **joy_base streams zero /cmd_vel** at ~65 Hz from idle SpaceMice (joy_node
  autorepeat on `/right/joy`, `/left/joy`). Any second base source fights it.
  Today the only switch is `/logitech/base_active` (a latch: true silences
  joy_base until false). teleop_core must own `/cmd_vel` (0b/0c).
- **Logitech decode** (logitech_base_teleop.py, `/joy_logitech`, autorepeat
  100 Hz, index = printed number - 1): axes 0/1 stick X/Y, 2 twist, 3 throttle
  (declared, unused), 4/5 hat X/Y; btn 0+1 held 2 s = base take-over; btn 5/6 =
  lift -10/+15 cm as fake `/left/joy` z pulses; free: btn 2-4, 7-11. Bugs: head
  position starts at (0,0) instead of /joint_states (first hat press jumps the
  head); lift "goals" are offsets that accumulate per press. use_logitech is
  off by default and skipped when no Extreme 3D is detected.
- **Swerve alignment gate.** ffw_swerve_drive_controller zeroes ALL wheels while
  any module's steering is off target (> 0.57 deg when slow, > 1 rad moving).
  Scaling a twist by ONE common factor keeps the wheel steering targets fixed;
  scaling translation and rotation separately makes them swing and stall.
  The D5 clamp must scale the whole twist uniformly (swerve_step_sim.py).
- **Head servos lag.** Head moves at ~28 deg/s vs 46 commanded, stops 0.5-1 deg
  short (tilt, gravity side) and creeps in over 1-2 s. Head commands should use
  durations the servo can track (~0.4 rad/s).
- **Marker accuracy.** Mount re-calibrated 2026-10-12 (0.77 px); per-pose head
  tilt play ~1 deg remains (~2 cm at 1.2 m). marker_pose_corrector already
  inflates the measurement covariance by the head gyro rate, so the EKF itself
  down-weights motion-smeared detections (basis for "trust the EKF", D4).
- **joy_hand has uncommitted work** (+96 lines: external_hold, live
  GoalConstraints for ffw_ik_shadow_solver) and `scripts/quest_pose_watchdog.py`
  is untracked. The class split (0a) must start from the working tree, and
  that work must be committed by its owner first (or kept as its own commit).

## Measured marker health (2026-10-13, 30 s, base still, board in view)

| Signal | Value |
|---|---|
| Board detections | 10.6 Hz, max gap 0.37 s |
| EKF `/marker_ekf_odom` | 29 Hz; its std 4.8 cm xy (max 9.6), 3.8 deg yaw (max 6.4) -- noise model, not truth |
| `marker_frame` on `/tf` | 26 Hz, 15 ms latency (max 31), max gap 0.05 s |

## Decisions

### D1. Arbiter node (phase 1), solver untouched until phase 5
- New `teleop_arbiter` (C++, 100 Hz). The ONLY node that talks to the solver
  and to `/cmd_vel`; translates to today's solver topics in phases 1-4 (keeps
  the solver's accum/leash invariant intact).
- Resources, each with its own lease: `arm_l`, `arm_r`, `gripper_l`,
  `gripper_r`, `base`, `lift`, `head`.
- Default owner of every resource: the SpaceMouse teleop classes. Other sources
  acquire a lease (priority + timeout), command, and release; on release or
  timeout the resource returns to the default owner with no jump (the owner
  re-syncs to the achieved pose).
- Commands from a non-owner are dropped (and counted / reported).
- Merge policies are configurable per resource and per mode (YAML), because
  different commands need different conditions (see D6).

### D2. Messages (new msgs package, e.g. `ffw_teleop_msgs`)
- `EeCommand`: stamp, source, arm, native `frame_id` + pose in it, and the
  base_link pose + `T_base<-native` the SENDER saw (dual-frame; logging and a
  stale/disagreement check only, never used for control).
- `GripperCommand` (absolute 0..1), `BaseCommand` (twist + kind), `LiftCommand`
  (dz: EEs ride the lift), `HeadCommand` (positions).
- Lease: `Acquire` / `Release` services + a latched `/teleop/owners` state topic.
- One goal semantics: absolute goal in its native frame. (Phases 1-4 the arbiter
  maps them onto today's solver topics; phase 5 gives the solver one absolute
  interface.)

### D3. Single TF lookup per tick, in the arbiter
- The arbiter looks up `T_base<-marker` ONCE per tick and uses that same
  transform for both arms, the base clamp and the health check.
- A goal whose native frame is `marker_frame` is stored in `marker_frame` and
  re-expressed in base_link every tick, so it stays put while the base moves,
  whoever sent it. A script can send one marker goal and stop; it stays anchored.

### D4. Health gate (trust the EKF; halt only when something is really wrong)
- HALT if: no board detection for > 2 s, OR `marker_frame` TF older than 0.3 s
  (EKF dead), OR a single EKF correction jump > 5 cm / 3 deg.
- WARN only: detections < 6.4 Hz over 2 s (60 % of 10.6) or a gap > 0.6 s.
- EKF std is logged, not gated.
- HALT = freeze all: base twist forced to zero AND every goal frozen at its
  current base_link pose (arms still). This is in addition to the existing
  joint-state suspend.
- Auto-resume once healthy for 1 s: frozen goals are re-expressed in
  `marker_frame` at their CURRENT pose (no jump).

### D5. Base clamp (predict + react), in the arbiter
- Predictive: before passing a base twist, check that every anchored goal,
  re-expressed in base_link after the step, stays inside that arm's reach box
  and local limit profile; scale the twist down to the boundary.
- Reactive backstop: if either arm's achieved EE is > 2 cm or 3 deg from its
  goal while the base moves, cut the base twist to zero (only error-reducing
  twists pass) until both are back under 1 cm / 1.5 deg.
- Speed cap while marker-frame goals are anchored: 0.10 m/s, 0.20 rad/s.

### D6. Device roles and base merge
- SpaceMouse is the default for everything, with or without the Logitech (same
  ARM/BASE double-click modes as the unified launch).
- Base merge (anchored-move mode): SpaceMouse base command has priority; the
  Logitech's base command passes only while the SpaceMouse base input is
  below 5 % of full scale (its existing deadband) for 0.3 s. The D5
  clamp + cap filter sits on top of the merged command.
- Other commands (to be listed) may need different merge conditions; hence
  per-resource / per-mode policies (D1).

### D7. Lift in the marker launch
- EEs ride the lift: a lift command shifts both EE goals in z (in
  `marker_frame`); the solver realises it with the lift, arm posture unchanged.

### D8. Grippers
- Each gripper is its own lease; SpaceMouse buttons by default; a script can
  take only the gripper (or arm + gripper) and hand it back. Absolute 0..1
  command, no TRACK-only rule.

### D9. joy_hand class split (inheritance)
- `EeTeleopBase` (abstract): SpaceMouse input integration, precision mode, EE
  RPY soft locks, limit boxes, gripper buttons, emits `EeCommand`.
  Virtual: native frame, delta axes frame, health hooks.
- `BaseLinkTeleop`: today's behaviour (frame base_link), regression-tested.
- `MarkerFrameTeleop`: native frame `marker_frame`, deltas in marker axes.
- The Quest state machine is DELETED (Quest no longer used).

### D10. Launches
- `spacemouse_unified_teleop.launch.py`: BaseLinkTeleop x2 + arbiter + joy_base
  (+ Logitech if present). Same behaviour as today.
- `marker_frame_teleop.launch.py` (new): MarkerFrameTeleop x2 + arbiter with
  marker health/clamp enabled + joy_base (+ Logitech). Starts SUSPENDED until
  marker health is OK.

### D11. Logitech
- Becomes a normal source: base (stick + twist), lift, head (hat; head position
  synced from /joint_states so the first press does not jump), demo buttons
  (edge-triggered `/logitech/demo_cmd` for recording scripts), throttle = speed
  scale of programmed moves. The 2 s take-over hold and fake `/left/joy` pulses go.

## Phases (each testable on its own; sim first: hardware_mode:=false on an
## isolated ROS domain, then the robot supervised)

0. FIRST (2026-10-13 decision): CONTROL ONLY. Recording-script integrations
   (Logitech buttons in episode scripts, throttle speed scale) and the external
   override / leases come later.
   0a. joy_hand class split: EeTeleopBase -> BaseLinkTeleop (today's behaviour,
       regression-checked in sim against current joy_hand) + MarkerFrameTeleop
       (deltas in marker axes). Quest code deleted. Both emit native-frame goals.
   0b. `teleop_core` node = the arbiter minus leases: the only publisher to the
       solver EE topics (today's delta topic) and /cmd_vel; one T_base<-marker
       lookup per tick (D3), health gate (D4), base merge SpaceMouse-first /
       Logitech < 5 % (D6), speed cap + predictive/reactive clamp (D5).
   0c. joy_base + Logitech send base/lift/head commands to teleop_core (no 2 s
       take-over, no fake /left/joy pulses; Logitech head synced from
       /joint_states).
   0d. Launches: unified (BaseLinkTeleop + teleop_core, behaviour unchanged) and
       new marker_frame_teleop (MarkerFrameTeleop + teleop_core with health +
       clamp, starts SUSPENDED until healthy).
   Order: 0a -> 0b -> 0c -> 0d, each in sim first, then the robot supervised.
1. Arbiter + messages + leases. Move scripts, gateway, Logitech and joy_base
   onto it; delete Quest. Unified launch behaviour unchanged (regression).
2. joy_hand class split (EeTeleopBase / BaseLinkTeleop), regression-tested
   against phase 1.
3. MarkerFrameTeleop + health gate + `marker_frame_teleop.launch.py`.
4. Base clamp (predictive + reactive) + speed cap.
5. Solver: one absolute goal interface (retire delta/quest topic pair, leash by
   source instead of quest state).

## Status

- 2026-10-13 0a DONE (commits 255e4419 pre-existing WIP, cdcb7b02 Quest
  removal, 6da011f5 class split, 98d87dc5 joy_hand_marker). EeTeleopBase in
  include/ffw_spacemouse/ee_teleop_base.hpp; joy_hand = BaseLinkTeleop
  (regression identical to the pre-split binary), joy_hand_marker =
  MarkerFrameTeleop (holds on TF missing / > 0.3 s old, re-anchors at the
  achieved pose on recovery). Tested only in isolation (scripted TF), not
  with the solver or on the robot. No launch for it yet (0d).
- Notes for 0b: the solver frame is the MJCF base, 25.4 mm +x of TF
  base_link; the marker transform is applied as-is (anchor error ~ base yaw
  x 25 mm). The local limit box and GoalConstraints stay in the native frame
  (marker_frame for joy_hand_marker), so the shadow solver mirrors marker
  goals only approximately.
- 2026-10-13 0b DONE (ca8db800 EE relay, 5adb78ef /cmd_vel merge + cap,
  87c4469b health gate, 5a3ce1f1 base clamp). src/teleop_core.cpp:
  joy_hand use_teleop_core:=true sends native goals on
  /teleop_core/<arm>/ee_goal; base_link goals relayed on arrival, marker
  goals re-expressed every tick (BASE mode too); base inputs on
  /teleop_core/base/{spacemouse,logitech} (joy_base cmd_vel_topic param);
  marker_health:=true enables D4 (+ latched /teleop_core/halted, joy_hand
  holds); D5 clamp on anchored goals. All defaults keep current launches
  unchanged. Tested only in isolation with scripted TF / inputs.
- Choices made in 0b: HALT also blocks base driving while nothing is
  anchored (per D4; marker launch cannot drive without the board in view);
  the EKF jump check only runs while goals are anchored (uncapped fast
  base motion would false-trip it); reach_box_{left,right} defaults are
  rough guesses, tune on the robot; the reactive clamp trips whenever a
  base twist is requested while an arm lags (2 cm), which may need tuning
  against real solver lag at 0.1 m/s.
- 2026-10-13 0c DONE (a210b2ec lift ramp + head relay, ed458143 lift
  rate/target split, 78926c1b joy_base + solver joy_lift, 2e3539eb
  Logitech). Lift goes through teleop_core (BASE mode, <= 0.1 m/s ramp,
  vertical in the base frame, anchored goals kept in their box z); the
  solver's own /left/joy lift is off (joy_lift:=false) when teleop_core is
  used. SpaceMouse lift = rate (no backlog), Logitech -0.10/+0.15 = queued
  targets. FINDING: the legacy Logitech elevation pulses never worked (no
  buttons -> dropped by the solver), so on teleop_core those buttons will
  move the lift 10/15 cm for the first time.
- 2026-10-13 0d DONE (be4a7d8c). Unified launch: use_teleop_core (default
  FALSE until a supervised robot test, then flip), teleop_frame;
  marker_frame_teleop.launch.py. Sim end to end with the real solver: a 5 cm
  base move shifts the goal -50.0 mm and both EEs -48.5 mm (solver tracks
  1.5 mm behind, steady).
- Tests: ffw_spacemouse/test/provisional/run.sh all (10 node-level tests,
  isolated domain 87) + e2e_marker / e2e_unified (open the MuJoCo viewer).
- NEXT: supervised robot test of phase 0 (unified with use_teleop_core:=true
  first, then marker_frame_teleop); tune reach_box_*, reactive trip,
  lift speed; then flip the unified default. The phase list below predates
  phase 0: phases 2-4 are covered by 0a-0d; what remains is phase 1 (msgs,
  leases, scripts/gateway/recording integration, external override) and
  phase 5 (solver absolute goal interface).

## Open questions

- Which other base/lift/head commands need their own merge conditions (D6)?
- (decided) Phase 1 solver mapping: keep today's -- SpaceMouse-class goals via
  the delta topic, script goals via the absolute topic, until phase 5.
- Local limit boxes for marker goals: applied by the arbiter on the base_link
  pose each tick (needed for D5 anyway); joy_hand keeps them only for base_link
  goals?
- SpaceMouse intervention vs a lease holder (script / HIL-SERL gateway):
  deferred until the external override is stitched in (after phase 0).

## Risks

- Solver accum/leash invariant (clip_target must never rebase accum_*): the
  arbiter must not change what the solver sees in phases 1-4.
- Never bring the EEs together with no_finger / collision_scale < 1
  (2026-10-09 gripper collision); marker anchoring makes the arms move without
  the operator moving them.
- An anchored goal + base motion moves the arms by themselves: speed cap +
  clamp + health halt are safety-critical; test in sim first.
