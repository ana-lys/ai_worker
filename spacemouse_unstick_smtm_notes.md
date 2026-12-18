# SpaceMouse teleop: auto-unstick, real-robot launchers, SMTM connector mode

Work log and reference, 2026-12-04 .. 2026-12-18 (branch `radio_teleop_moveit`).
Section 2 was committed as `c16fa0d`; sections 3 and 7 (everything since, through 2026-12-18) are committed together
in the commit that adds section 7.  The SMTM executor and the re-grasp executor that drive the IK node through these
interfaces live outside this repo, in `~/judo/scripts/smtm_real/` and `~/judo/scripts/regrasp/`.

---

## 1. Quick start

Two commands (aliases in `~/.bashrc`; the scripts live in `ffw_spacemouse/scripts/`). Both take extra launch
arguments, e.g. `ffw_smtm_controller unstick:=false`.

| Command | What it is |
|---|---|
| `ffw_spacemouse_controller` | Normal control on the real robot. |
| `ffw_smtm_controller` | Same control and settings, plus the SMTM connector display: live detected parts, the measured right jaw, aiming rods, split female views. Needs the detector publishing `/detection/live/*`. |

Common settings (in `ffw_spacemouse_controller.sh`; `ffw_smtm_controller.sh` calls it):

- `ROS_DOMAIN_ID` 30 unless set; `FFW_RECORD=1` records the teleop topics to `~/ffw_bags/`.
- `hardware_mode:=true lock_lift:=true unstick:=true ik_tolerance:=0.0001 fine_step:=0.8 accel_limit:=15
  block_sideways:=true unstick_max_vel:=1.15 unstick_max_acc:=2.65 unstick_line_speed:=0.0575`

Only run **one** teleop stack per robot. A launch whose viewer was closed can leave its `joy_node` / `joy_hand` /
`joy_base` running; Ctrl-C that terminal before starting another (two `joy_base` nodes both drive base/head/lift).

### Viewer keys (SMTM mode)

| Key | Bottom view |
|---|---|
| 1 .. 6 | 3-way split on female F1 .. F6 (left = view A, middle = view B, right = A mirrored; adjustable — see 3.5) |
| 0 | the normal free camera (mouse orbit / zoom) |
| S | save the two bottom-view cameras (same as the **Save views** button) |
| Backspace | reset the free cameras and the bottom views to the model defaults |

Bottom halves: left drag = orbit, right drag = pan, wheel = zoom, shift+wheel = field of view (relative to the
selected female).

---

## 2. Auto-unstick (committed in c16fa0d)

When an arm cannot follow the SpaceMouse, a planner finds a way round and plays it.

**Trigger** (`include/auto_unstick.hpp`, one detector per arm): precision mode off, cap pushed to the max in one
direction, gripper not moving along it (< 2 cm/s over 0.5 s).

- stuck 1.0 s: the joint pose + push direction go to the planner (background threads)
- stuck 2.0 s: the plan plays as soon as it is there, while you keep pushing; the other arm holds still
- let go / push elsewhere: **cancel**, the arm stops where it is (0.15 s ease-out) and teleop holds that pose
- done: back to teleop, re-anchored on the achieved pose, SpaceMouse gain eased in over 2 s

**Planner** (`include/unstick_planner.hpp`, `src/unstick_planner.cpp`, C++ in the teleop process; the former
Python/judo planner is gone):

1. in parallel: the push line from the current pose + 32 fold samples (same gripper pose, other IK branches)
2. the line from the 6 nearest other folds, orientation soft, tilting only where needed
   (orientation weights 1, .5, .25, .1, .05, .02, 0)
3. pick: current pose if it goes the whole way without tilt, else the nearest fold that does, else the one that
   goes furthest with the least tilt
4. one smooth detour to that fold (projected L-BFGS, 40 control points, collision penalty if needed)
5. one timed trajectory (detour + line, clamped cubic spline, near-time-optimal under joint speed / acceleration
   limits, Gaussian smoothed), clamped 1 mrad inside the joint limits

The line is up to 15 cm long (the earlier "session box" limit was removed: it blocked valid pulls). Budget 4 s;
with the Release build typical plans take 0.1–0.75 s. 8 worker threads at nice 10.

Offline: `unstick_planner_cli scene.xml pose.txt l|r dx,dy,dz [vmax amax [gripper_speed]]`.

**Release detection** is on the raw stick deflection (`raw = cbrt(|push|)`, the push is cubed by the mapper),
with hysteresis so a relaxing hand is not read as a let-go:

| | deflection | direction (cos to the push) |
|---|---|---|
| arm (start the stall timer) | ≥ 0.983 | within 0.95 |
| hold while stuck / searching | ≥ 0.78 | ≥ 0.76 |
| keep playing | ≥ 0.53 | ≥ 0.56 |

(20 % less sensitive than before.)

**Plan timing** (launch args): `unstick_max_vel` (rad/s, default 2.0), `unstick_max_acc` (rad/s², 6.0),
`unstick_line_speed` (m/s along the push, 0.10). The real-robot launchers use 1.15 / 2.65 / 0.0575
(about 15 % faster than the first robot trial). Joints are rated 4.8 rad/s, the teleop IK caps at 3.1.

There is **no MPC fallback** in this planner; when nothing is found the status reads "no fix found (let go to
re-arm)".

**Other changes in c16fa0d**

- Viewer no longer waits for vsync; the loop runs on a fixed 100 Hz clock (`sleep_until`, re-anchors after a
  50 ms overrun). Before, the monitor's 60 Hz paced it, which made the robot side feel less smooth than judo.
  Seeded A/B runs against judo afterwards: latency within 10 ms.
- Collision dots coloured by clearance to each pair's d_safe: solid red only near the hard block, faint beyond.
- smtm IK scene is the default model; lift locked by default (`lock_lift:=true`).
- `SolverConfig::debug_prints` silences `[IK DEBUG]` in the background planner; package builds Release by default.
- `scripts/unstick/`: `fake_robot.py`, `sim_unstick.sh`, `teleport.sh` and recorded stall poses for isolated sim
  tests.

---

## 3. Changes 2026-12-04 .. 2026-12-07 (after c16fa0d)

### 3.1 Teleop fixes

- **Right SpaceMouse "dead" at start**: `/teleop_mode` was published once, 500 ms after start, on a volatile topic;
  a mapper that started later stayed in BASE mode. `joy_base` now republishes the current mode every 1 s.
- Session box removed (above); release thresholds and faster timing (above); launch args
  `unstick_max_vel / unstick_max_acc / unstick_line_speed`.
- `ffw_spacemouse_controller.sh` / alias (the old "spacemouse controller" command was cancelled).
- EE axes: 6 cm long (was 15), 1 mm thick, goal 10 % / achieved 20 % opaque.

### 3.2 SMTM wrist calibration (from `~/share/smmt_live_bundle.zip`)

The bundle's 2026-11-27 real-footage calibration is now in the model generators in
`ffw_collision_checker/3rd_party/robotis_ffw/` (previously the model was the "pre-final" CAD version):

- `assets/ffw_bg2/camera_r_final_v3.json` (D405 colour + depth camera in `arm_r_link7`, jaw map, limits) and
  `assets/ffw_bg2/jaw_boot.json` added; `generate_smtm.py` reads them.
- `camera_r_link` pose from `rgb_cam_in_link7`; `wrist_cam_r` fovy 62.886 (real K, 640x480).
- Top-jaw visual mesh shifted −1.308 mm along the hinge axis.
- Jaw range opened to −0.75 .. 0.16598 rad. Real → model jaw: `model = 0.7858 * real − 0.7602`.
- Regenerate: `python3 generate_smtm.py && python3 generate_smtm_ik.py` (CMake also runs them).

Check: the model's `wrist_cam_r` matches the bundle snapshot's `camera_fk` exactly (0.000 mm, 0.000°). The IK
solver's collision geometry and joints are unchanged.

### 3.3 Live detected parts in the viewer

**Inputs** (either or both; `include/smtm_parts_live.hpp`):

- ROS: `/detection/live/<key>/pose` (PoseStamped, frame `camera_r_color_optical_frame`) and
  `/detection/live/mujoco/<key>/pose` (world), ~15 Hz; keys `male`, `female/F<i>`, `latch/F<i>`.
  `/detection/live/gripper_r/jaw` (Float64, model rad) for the jaw.
- Shared memory on the same PC: `/dev/shm/<name>_out`, the bundle's `shm_io.OutWriter` format (header f64
  [seq, odd while writing; length] + JSON with `cam` / `mujoco` dicts of `[x, y, z, qx, qy, qz, qw]`).

Launch args (off by default; `ffw_smtm_controller` turns them on):

| Arg | Default | SMTM controller |
|---|---|---|
| `smtm_parts_topic` | `off` | `/detection/live` |
| `smtm_parts_shm` | `off` | `smmt_live_cam0` |
| `smtm_parts_frame` | `cam` | `cam` (or `mujoco` = the detector's own world poses) |
| node param `smtm_parts_timeout` | 1.0 s | a part with no pose for that long is hidden |

**Placement** (`cam` frame):

```
world_body = T_world_cam (FK of wrist_cam_r, MuJoCo camera axes -> OpenCV: diag(1,-1,-1))
           * T_cam_part (detection) * T_offset (detection origin -> MuJoCo body origin) * R_cad_part
```

Offsets (from the bundle's own output, rotation 0): female (0, −9.0075, +0.0888) mm, male (0, −14.15, −4.45) mm,
latch 0. They are `<numeric smtm_live_offset_*>` in the model.

Accuracy vs the detector's world poses: 0.41 mm / 0.001° on the bundle example, 0.53 mm / 0.00° live. The
residual is the detector's EKF camera correction (`status.cam_offset_mm`), which the viewer does not apply.

**Part frame.** The CAD (FreeCAD export, also the detector's frame) has x across the width, y up, z back toward
the pins. The viewer's bodies use **x forward (insertion direction, CAD −z), y left (CAD −x), z up (CAD +y)**, the
same for male and female (they mate in one frame). On the current rail this is about the world axes. Meshes keep
CAD vertices; each geom carries the rotation. All offsets below are in this frame.

**Model.** `generate_smtm_parts.py` → `smtm_parts_live.xml`, included by `scene_inverse_kinematic_smtm.xml`:

- `live_male`, `live_F<i>_base`, `live_F<i>_latch` (i = 1..6): **mocap bodies, visual-only geoms**
  (contype = conaffinity = 0, group 2). The IK solver's nv, collision pairs and the planner are unchanged; the
  parts are not obstacles. Undetected slots are parked at z = −10 m.
- Part meshes: 5 male meshes added to `assets/smtm/`; source part model in `parts/smtm_base_connector.xml`,
  detection CAD in `parts/detection_cad/`.
- Edit constants at the top of the generator (`N_FEMALE`, `VIEW_A/B`, `SLOT_HALF`, `GUIDE_*`, `HIT_R`), then
  `python3 generate_smtm_parts.py && python3 generate_smtm_ik.py`.

### 3.4 SMTM viewer mode (`ffw_smtm_controller` only)

- **Right jaw follows reality.** The IK model has no jaw joint, and the viewer never swung the jaw, so it was frozen
  at the CAD angle. Also, `/joint_states` always reports `gripper_r_joint1 = 0.0` on this robot. The viewer now
  swings `gripper_r_top_smtm` about `gripper_r_hinge_site` using `/detection/live/gripper_r/jaw` (fresh < 0.5 s),
  else the gripper command through the real → model map; clamped to the jaw range. Verified identical to the full
  model's hinge joint (0 µm, 0.000°). (This runs in both modes; without the detector it uses the command.)
- Right link7 mesh (carries the D405 mount) at 5 % opacity; shadows off.
- Marker spheres on both wrists / grippers hidden (TCP, connector origin, peg, hinge, link7 sites).
- **Aiming rods**: two orange capsules on the male along +x at y = ±17.5 mm, housing mid height (z 14.5 mm), from the
  male's back face to 10 cm past its front face, 50 % opaque. ±17.5 mm = the female's 35.0 mm front opening
  (measured by ray-scanning the female mesh: open at heights 13–16 mm).
- **Red balls** (r 1.2 mm): where each rod, cast from the male's front face, hits a female / latch within 10 cm.
- **Green line**: 41 rays across the plane of the two rods; consecutive hits < 4 mm apart are joined, so the line
  shows where that plane cuts the female and breaks across the opening.
- **Split bottom view** on the chosen female, cameras fixed in its frame, image up = +z, fovy 45:
  left at (−0.2, 0.2, 0.2), right at (−0.025, −0.05, 0.1) m. If that female is not detected the bottom view shows
  the free camera with a "not detected" label.

### 3.5 SMTM simulation + adjustable bottom views (2026-12-07)

**`smtm_sim:=true`** (launch arg) runs the connector display with no detector: the viewer feeds the parts itself.
Six females stand in a row in front of the robot (part frame ≈ world: x forward, openings toward the robot) and the
male connector is clamped in the right gripper at the model's `right_conn_origin_site` (the project's connector
origin, `CONN_SITES` in `generate_smtm.py`), so it follows the arm and the orange rods / red balls / green line work
exactly as with live parts. Everything else is the normal path (placement, jaw, split view); the parts stay
visual-only and are not obstacles. The row layout (`SIM_RACK_X/Y0/DY/Z`, default x 0.48, y −0.315..0.21 step 0.105,
z 0.67) is a block of constants at the top of the parts setup in `ffw_ik_solver_teleop.cpp` main.
`scripts/smtm_parts/smtm_sim.sh [pose]` starts the whole teleop stack on `fake_robot.py` with this mode
(domain 78 + localhost; `SIM_DOMAIN=78 teleport.sh N` moves the fake robot). The script also passes
`wait_for_stable_joint_states:=false`, so the model snaps to the first `/joint_states` instead of waiting for the
real-robot startup gate (see 3.6).

The latch is a hinged child of the base (`parts/smtm_base_connector.xml`, hinge on the base pivot holes 13 mm behind
and 9.65 mm above the base origin, fully-open pose aligned with the base), but the generated `live_F<i>_latch` body
carries only its mesh. The generator therefore emits `<numeric smtm_live_latch_in_female>` and the simulation places
latch = female · that offset — which is where the detector's `latch/F<i>` pose also sits (1.6 mm in the bundle). Live
mode uses the detected pose directly, so it was never affected.

Viewer colours are set in `generate_smtm_parts.py` (`MAT_RGBA`, display only): the CAD materials are near-white and
glossy, so next to the white gripper the male read as a ghostly white blob — now a neutral grey (horn 0.42, brace
0.34, specular 0.10). The latch is 0.15, a little lighter than the black base (0.05) so it stays visible on it.
The male's parallel pin array (`mat_pins_silver` + `mat_pins_coord`) is green (0.15 0.70 0.30) at 50 % alpha, like
the real harness, with its glow (`emission`) removed.

In SMTM mode (live detector or `smtm_sim`) the right top jaw (`gripper_r_top_smtm`, the mesh that covers the
connector while inserting) is drawn 50 % transparent, like the 5 % `arm_r_link7` shell, so the male/female stay
visible under it.

**Bottom views are adjustable** (live and simulation): the bottom is split into three, all cameras relative to the
*selected* female's body frame (x forward, y left, z up), so one configuration serves all six and stays attached to
the part when it moves:

  left = view A, middle = view B, right = view A mirrored across the female's y = 0 plane (the other side; it
  follows A and is not draggable). Only A and B are adjustable: left drag = orbit, right drag = pan, wheel = zoom,
  shift+wheel = field of view. Each third's header shows az / el / dist / fov, so the values can be read off while
  tuning. Backspace resets the free cameras and the bottom views to the loaded configuration (or the model's
  generated `live_F<i>_view_a/b`, VIEW_A/VIEW_B, when nothing was saved).

**Save views** (button next to the IK menu, or `S`) writes the **top view and the bottom views** to
`~/.config/ffw/smtm_split_cams.json` (`smtm_view_config:=<path>` overrides) and shows a green "Saved!" on the button
plus a confirmation line under the buttons; the file is loaded at the next start. JSON: `top_view` (free camera:
world `lookat`, `azimuth_deg`, `elevation_deg`, `distance_m`) and `view_a`/`view_b` (female frame `lookat`, plus
`azimuth_deg`, `elevation_deg`, `distance_m`, `fovy_deg`); the right third is derived from A. The cameras are written
into the model's fixed cameras every frame (generate_smtm_parts.py emits `live_F<i>_view_a/b/c`), so with no saved
file the views are exactly the generated ones.

### 3.6 Startup: the "stable /joint_states" gate

In hardware mode the node waits for a steady `/joint_states` stream before snapping the model to the robot: a 1 s
window at ≥ 95 Hz, up to 30 s. On a cold start most of the delay is not the gate: ~0.5 s loading the scene, then
~2 s with no messages at all (DDS discovery between the new subscriber and the already-running fake robot / robot),
then the 1 s window — and a 100 Hz stream measured 94 Hz in the first window (just under the gate), so a second
window was needed, ~4.5 s total before the sync. `wait_for_stable_joint_states:=false` (launch arg;
`scripts/smtm_parts/smtm_sim.sh` sets it) skips the gate and snaps to the first arriving `/joint_states` (still
bounded by 30 s), ~2.5–3 s from launch. The real-robot launchers keep the gate.

---

## 7. Changes 2026-12-08 .. 2026-12-18: IK node for the SMTM executor and the two-arm re-grasp

Everything here is in `ffw_collision_checker` unless noted.  All of it is inactive until something uses it: a
parameter, a topic message or a service call.  Normal SpaceMouse teleop behaves as before, except for 7.3 (limit room),
which is on by default.

### 7.1 Shadow IK solver (`src/ffw_ik_shadow_solver.cpp`, `srv/SolveEePose.srv`)
- A passive second solver (`/ik_shadow/solve_ee_pose`) with the same scene and collision scale as the live node; the
  SMTM executor asks it at lock whether the approach and path are reachable, so lock checks agree with the IK that
  actually drives the arm.  It never commands the robot.  Started by `ffw_smtm_controller.sh`.
- `SolveEePose.srv` gained `seed` (sensor_msgs/JointState): joints named there replace the live seed, so a path check
  can chain samples and offline checks need no `/joint_states`.
- The shadow solver has the same limit-room term as the live node (7.3).

### 7.2 Fold / path-follow service `/ik_solver/fold` (`srv/FoldPlan.srv`, `src/unstick_planner.cpp`)
- plan / query / play / status / cancel on the unstick planner's threads (needs `unstick:=true`).  `planFold` tries
  the current arm configuration first (`followPoses` along the given hand path), then sampled configurations + a
  detour; playback runs in the 100 Hz loop like an unstick plan.
- `held_valid` / `held`: the male part held in the gripper (part frame in the gripper-site frame) is checked against
  the live females / latches with `mj_geomDistance` (a separate collision-model copy in the planner; the live IK
  solve still ignores the parts).
- `start_q`: plan from a predicted posture instead of the live arm.
- Used by the executor today only as a read-only "can the current configuration follow this path" question
  (check_only); the configuration switch was removed from the executor on 2026-12-17 because this planner's
  solver config lacks the live node's limit-room / posture terms and predicted 10-70x less joint room than the real
  arm got.
- Debug: env `FFW_FOLD_DEBUG=<dir>` writes every `followPoses` call as `<dir>/follow_NNNN.jsonl` (per solver step:
  target, reached pose, joints, position / angle miss, clearances; last line the verdict).  Off when unset.

### 7.3 Joint-limit room and the posture guard (`include/posture_guard.hpp`, `include/teleop_solver_config.hpp`)
- Solver term `limit_room_weight` / `limit_room_band` / `limit_room_step` (0.2 / 0.35 rad / 0.003 rad): an arm joint
  near its limit is pushed away through the hand's null space (the hand does not move).  **On by default.**
- `/ik_solver/posture_target` (JointState, any joints, both arms; `posture_weight` 0.2, `posture_timeout_s` 0.5):
  a joint-space target pulled toward in the null space, while messages keep coming.
- Posture guard (`posture_guard`, `posture_guard_preempt`, `posture_guard_tight`, `posture_guard_idle_s`,
  `posture_guard_free_swing`): SpaceMouse ARM teleop only; detects a blocked push at a joint limit (or, preempt, a
  second joint margin < 0.2 rad) and switches the arm configuration (null-space swivel first).  Needs `unstick:=true`.
- `joint_range_override` (`include/joint_range_override.hpp`), e.g. `"arm_r_joint5=-2.0:2.0"`, applied before any
  copy of the model.  j5 ±2.0 is also the generated model's default now (`generate_smtm.py`, joint + actuator range).

### 7.4 Keep-out zones (`include/smtm_zones.hpp`, param `smtm_zones`, `SolverLiveState.zone_boxes`)
- Two boxes from the live female row: under the whole row, and under the female closest to the gripper (its top
  10 mm below her bottom).  They stand for real fixture hardware.  Zone contacts use `zone_margin` 0.01 m (absolute);
  everything else keeps the global margin.  The live females themselves are not in the IK collision model.

### 7.5 SMTM executor hand-off (`/smtm_mpc/cmd`, `/smtm_mpc/status`)
- The node relays panel / SpaceMouse commands to the executor and follows its status: SpaceMouse mapper goals are
  held while the executor drives the right arm and re-based when it hands the arm back.  The executor sends absolute
  right-site targets on `/quest/right/ee_target_pose`.

### 7.6 Two-arm re-grasp support (2026-12-17)
- `/smtm/gripper_cmd` (sensor_msgs/JointState, names `gripper_l_joint1` / `gripper_r_joint1`, absolute positions):
  wins over buttons / quest for the hands it names, **in every mode** (hardware mode starts in BASE, where grippers
  otherwise never move); held until the next message; a message with neither name gives the grippers back.
- `/smtm/handover` (std_msgs/Bool): while true, each gripper may come as close to the OTHER arm's wrist
  (`arm_*_link7`, the camera holder) as the two grippers already may (the gripper_l_/gripper_r_ pair margin,
  5 mm at collision_scale 0.5).  Without it the global margin (50 mm) kept the left fingers off the bite.  The
  re-grasp executor sets it at the start and clears it at the end (re-sent every 0.5 s).
- The left arm is driven like the right: absolute targets on `/quest/left/ee_target_pose`, joint-space moves through
  `/ik_solver/posture_target`.

### 7.7 Launch, launchers, build
- `ffw_spacemouse/scripts/ffw_smtm_controller.sh`: shadow IK + SMTM executor (`safe_insert.py --live --mode step`,
  speed defaults from the executor: 1.25 / contact 1.5) + `ffw_spacemouse_controller.sh` with the live parts.
  `FFW_MPC=0` = no executor, `FFW_MPC_DRY=1` = executor without commands.
- `spacemouse_unified_teleop.launch.py`: args `unstick_max_vel/acc`, `unstick_line_speed`, `smtm_parts_*`,
  `smtm_sim`, `smtm_view_config`, `wait_for_stable_joint_states`; closing the IK viewer shuts the launch down.
- Headless IK node for sims: env `FFW_IK_HEADLESS=1`.
- `ffw_spacemouse/src/joy_base.cpp`: re-sends `/teleop_mode` every second (a mapper that subscribed late stayed in
  BASE mode for good).
- Build fixes: `ffw_depthai/install_depthai.sh` (`-DDEPTHAI_ENABLE_DEVICE_RVC4_FW=OFF`), `ffw_stream/package.xml`
  (`libzstd-dev` instead of `zstd`).

### 7.8 Tests (offline, never the robot's domain)
- `~/judo/scripts/smtm_real/regress.sh`: self-test, 11 recorded-run replays, ROS sims (sequence + 3 cases) and 6
  recorded robot situations replayed through this IK node.  PASS after the 7.6 changes (2026-12-17).
- `~/judo/scripts/regrasp/rg_regress.sh`: re-grasp through this IK node + a fake two-arm robot: 3 off grasps end at
  the nominal grasp, a left miss is refused before the right opens.  `rg_gallery.py`: 8 start poses from robot
  recordings, 8/8 at speed 1x and 3x.

### 7.9 Open items
- Re-grasp: the gripper "holds" thresholds (left stops at 0.93 on the male, right at 1.10) are sim guesses; measure
  them on the robot before a live run.  Hand-over pose and the left's bite offset come from the offline search.
- The fold planner (7.2) still uses the plain teleop solver config (no limit room / posture), so its answers stay
  pessimistic; only the read-only check uses it.
- `play2perfect` URDFs still carry the old CAD camera (see 3.2).

---

## 4. Testing without the robot

Always isolate: `ROS_DOMAIN_ID=77` (or 78) and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.

- `scripts/unstick/sim_unstick.sh [pose]` — the real teleop stack on `fake_robot.py` (follows commands, teleport
  with `teleport.sh N`).
- `scripts/smtm_parts/smtm_sim.sh [pose]` — the same stack with the simulated SMTM rack (`smtm_sim:=true`: 6
  females + the male in the right gripper), for tuning the bottom views and the aiming rods without a detector
  (domain 78; `SIM_DOMAIN=78 teleport.sh N`).
- `scripts/smtm_parts/fake_detections.py` — dummy detector writing the shm format:
  `fake_detections.py snapshot.json` (replay a bundle snapshot), `--synthetic`, `--wobble`, `--drop F2`,
  `--male-back 0.05` (pull the male out of the female to test rods / red balls / green line),
  `--name <shm name>`. Point the controller at it with `smtm_parts_shm:=<name>`.
- Watching the real detector read-only: subscribe on domain 30 and republish on 77 (two processes joined by a pipe),
  so nothing is ever published on the robot's domain.
- The bundle's Python tools need MuJoCo 4.0.1 / OpenCV / SciPy: `~/.venvs/smmt`.

---

## 5. Open items

- **Robot**: `/joint_states` does not carry the real right jaw (`gripper_r_joint1` stays 0); it also dropped to
  40–52 Hz every 15–25 s on 2026-12-05 (teleop pauses ~2.5 s and re-syncs each time).
- The viewer places parts with the current solver pose, not the joint state at the frame's capture time; a fast
  arm makes them lag slightly.
- The detector renumbers females between runs (F1 was not always the same part).
- Not done: tilt cap (~20°) for unstick plans (tilts up to 35–65° seen without the box); MPC fallback.
- `play2perfect` URDFs (`assets/urdf/ffw_sg2_smtm/`) still have the old CAD camera (not even the 11-27 fix).
- Section 7 open items: see 7.9.

## 6. Files

| Path (in `ai_worker`) | |
|---|---|
| `ffw_collision_checker/include/auto_unstick.hpp` | stall detector, playback, release thresholds |
| `ffw_collision_checker/include/unstick_planner.hpp`, `src/unstick_planner.cpp`, `src/unstick_planner_cli.cpp` | native planner + CLI |
| `ffw_collision_checker/include/smtm_parts_live.hpp` | detection input (ROS / shm), placement, rays |
| `ffw_collision_checker/src/ffw_ik_solver_teleop.cpp` | node: loop, viewer, jaw, SMTM mode, keys |
| `ffw_collision_checker/3rd_party/robotis_ffw/generate_smtm.py` | calibrated SMTM model |
| `ffw_collision_checker/3rd_party/robotis_ffw/generate_smtm_ik.py` | IK model + scene (includes the parts) |
| `ffw_collision_checker/3rd_party/robotis_ffw/generate_smtm_parts.py` → `smtm_parts_live.xml` | live parts, rods, cameras (a/b/c), display colours |
| `ffw_collision_checker/3rd_party/robotis_ffw/parts/`, `assets/smtm/`, `assets/ffw_bg2/*.json` | bundle data |
| `ffw_collision_checker/scripts/unstick/`, `scripts/smtm_parts/fake_detections.py` | sim / test tools |
| `ffw_collision_checker/scripts/smtm_parts/smtm_sim.sh` | `smtm_sim:=true` on the fake robot (simulated rack) |
| `ffw_spacemouse/src/joy_base.cpp` | `/teleop_mode` republish |
| `ffw_spacemouse/launch/spacemouse_unified_teleop.launch.py` | new launch args |
| `ffw_spacemouse/scripts/ffw_spacemouse_controller.sh`, `ffw_smtm_controller.sh` | real-robot launchers |
| `ffw_collision_checker/src/ffw_ik_shadow_solver.cpp`, `srv/SolveEePose.srv` | shadow IK for the executor (7.1) |
| `ffw_collision_checker/srv/FoldPlan.srv` | `/ik_solver/fold` (7.2) |
| `ffw_collision_checker/include/posture_guard.hpp`, `joint_range_override.hpp` | posture guard, joint ranges (7.3) |
| `ffw_collision_checker/include/smtm_zones.hpp` | keep-out boxes (7.4) |
| `ffw_collision_checker/src/ffw_ik_solver.cpp`, `include/ffw_ik_solver.h` | limit-room term, zone / pair margins |
