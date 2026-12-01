# Load-cell contact pipeline: collecting known end-effector forces for gravity / torque verification

Status (2026-09-28): **collection done, post-processing done, fit and evaluation not started.**
There are 698 valid presses: right 390, left 308.

## What this is for, and how it is judged

The robot presses a 4 cm ball on its end effector into single-axis load cells. The load
cells are fixed in the rig. At every instant the recording pairs a **known external force
and its contact point** (from the rig) with the **real robot state** (from `/joint_states`:
all joints' position, velocity and effort, at 100 Hz). That data is used to check and fit
the arm model:

    effort  ~  ( gravity(q)  +  J_c(q)^T * F_ext ) / K        (per joint)

**Final end-to-end evaluation: the force at the end effector.** From the recorded joint
efforts and the calibrated model, estimate the external force at the contact point.
Compare that estimate with the measured force output of this pipeline: `Fx Fy Fz` at
`cp_x cp_y cp_z` in `recordings_processed/`.

- Evaluate per static load level, per arm and per push direction.
- Evaluate on **held-out base poses and orientations**.
- Report the error in newtons: magnitude error, and direction error in degrees.
- The per-joint current fit is only a means to this. The model is good when it predicts
  the force the robot actually applies at its end effector.
- The `_full` and `_axis` force columns bracket the pad-bend model's uncertainty. Run the
  evaluation against them as well, to see how much the result depends on it.

## Hardware, frames and fixed facts

| Item | Value |
|---|---|
| Tool | 4 cm ball. Its centre **is** the IK `*_gripper_site`, moved +0.045 m along the site's local x in `3rd_party/robotis_ffw/ffw_bg2.xml` (z −0.190 → −0.235, both arms). The solver, shadow solver and scripts all target the ball centre. |
| Load cells | `/loadcell/force` (`Float32MultiArray [f0, f1]`, N, ~10.8 Hz, 10 kg cells), published by the `loadcell_ros` node on the PC. Zero it with `ros2 topic pub --once /loadcell/calibrate std_msgs/msg/String "{data: 'tare'}"`, with nothing touching. |
| sensor 0 | **X cell**: 15 cm bending bar, **root up (+Z)**, so it runs down to the pad |
| sensor 1 | **Y cell** (was the **Z cell** for the Z runs): 15 cm bar, **root towards −X**, so it runs along +X to the pad. It throws single-sample **bit-error spikes** at multiples of 51.37 N (loose or noisy wiring); a 2-sample filter in the rig and a median filter in post-processing handle them. |
| Rig frame | `marker_frame` (AprilTag board, ENU). TF `base_link → marker_frame` comes from the 2D marker EKF (`ffw_odom/launch/marker_ekf.launch.py`). |
| Camera | Head-camera static calibration re-solved for the new 3D-printed mount (`ffw_bringup/launch/ffw_sg2_follower_ai_stream.launch.py`, `oakd_cam_static_tf`, rpy −0.011448 −0.001424 −0.001780), from 26 hand-centred pad snapshots over 13 base poses. The pad position now repeats to ~4 mm across base poses (it was ~10 mm). |
| Commanding the EE | The script sends absolute ball-centre goals on the solver's absolute-pose input `/quest/<arm>/ee_target_pose`, and keeps joy_hand silent with `/spacemouse/<arm>/external_hold` (a Bool re-sent at 5 Hz; joy_hand releases after 1 s without it and re-bases on the achieved pose). This is the only C++ change (`ffw_spacemouse/src/joy_hand.cpp`). |
| IK checks | `/ik_shadow/solve_ee_pose` (passive shadow solver). The rig starts a pool of 8 more for the orientation search; they read a **locally relayed** `/joint_states`, ignore TF and discover localhost only. Otherwise 16 extra network readers throttled `/joint_states` to 35–70 Hz, which tripped joy_base's 80 Hz gate and froze base and head teleop. The pool dies with the script (PDEATHSIG). |

Measured rig and arm behaviour:

- **Pad compliance seen by the arm (upper bound):**
  - X and Z pads ≈ 0.26 mm/N;
  - Y pad ≈ 0.55–0.59 mm/N, about 40 mm at 70 N.
  - This includes the arm's own give: the same X pad reads 0.19 mm/N with the right arm
    and 0.27 with the left.
- **Force limits:** +Z pushing from below trips the wrist stall protection at ~45 N
  (right) and ~35 N (left). ±Y tops out at ~70 N (the arm saturates).
- **Left/right FK disagree on the same pad:** 3.6 mm (X), 5.7 mm (Z), ~10.5 mm (Y). Use a
  per-arm offset in the analysis.
- **Joint limits touched:** J2 sits at 0° on both arms. J3 reaches ±90°. The right arm's
  J3 limit makes −X (reaching behind the pad) unreachable.
- **J7 effort** is on a different raw scale from the other joints.

## Pipeline

All tools are in `scripts/`. Run them with `.venv/bin/python <tool>` after
`source /opt/ros/jazzy/setup.bash && source ~/robotis_ws/install/setup.bash`.

### 0. Prerequisites (every session)

- Robot bringup (with the camera calibration) and the marker EKF running.
- Teleop running (IK solver + joy_hand) in **ARM** mode.
- `ros2 run ffw_collision_checker ffw_ik_shadow_solver`.
- Load cells zeroed.
- Check: `contact_force_episodes.py monitor` (read-only) shows the force, the marker TF,
  and the ball in both frames.

### 1. Camera calibration (only when the camera mount changes)

1. `camera_calib_snapshots.py`: 1 s of raw camera, board and joint data per Enter, while
   you move the head and base.
2. `camera_calib_solve.py <snapshots.jsonl>`: 6-DOF / rotation-only fit, with a moving
   base and optional table tilt.
3. `marker_ee_snapshot.py --out <file>` with the ball hand-centred on a pad at many base
   poses, then `camera_calib_padfit.py`. This fit is the one used: it makes the pad agree
   across base poses.
4. Put the rpy in the launch file, then rebuild and relaunch.

### 2. Store each pad (per arm and push direction)

`contact_force_episodes.py probe --arm <right|left> --dir=<-Z|+Z|+X|+Y|-Y> --allow-motion`

1. Park the ball centred a few cm in front of the pad face.
2. The probe settles on the ball, then creeps along the push direction at 2 mm/s until the
   pad reads ~0.5 N.
3. It stores the contact in `config/loadcell_rig_contacts.json`: marker frame, the parked
   height and sideways position, the touch depth, and the orientation. For ±Y it detects
   which cell answers.
4. It parks 20 mm back and records a diagnostic in `recordings/.../probe_*`.
5. Probes repeat to 0.1–0.8 mm along the push axis. The soft Y pad can settle a few mm
   between runs, so re-probe Y before each Y run.
6. `goto --arm .. --dir=.. [--gap-mm N]` returns to the stored start from any base pose.

### 3. Collect

- `session`: you move the base, then Enter.
- `auto`: the script drives the base itself: random poses within ±10 cm / ±30° of where
  it stands, pre-checked for reach and camera view, then an AprilTag check on arrival.

At each pose:

1. Go to the start and settle on the real ball.
2. Search 63 candidate orientations in parallel with the shadow pool (pitch, roll and
   sideways filters where set).
3. Press the 5 most varied, back to back.
4. Each press: settle, zero, approach (the overrun is judged on the real ball), then a
   staircase with static holds until the stop force, a saturation stop or a plateau stop,
   then straight back to the start.

A continuous drift correction keeps the real ball on the commanded line throughout.

Per-direction defaults (set automatically from `--dir` / `--arm`):

| dir | stop force | loading | clearance before base moves | other |
|---|---|---|---|---|
| −Z | 73.6 N | 12 N levels, ≤3 mm @ 4 mm/s, 1.2 s hold | 8 cm back from the pad | |
| +Z | 45 N right / **35 N left** | as −Z | 8 cm below the pad | EE pitch ≤ 0°; min 3 tags, 8 s marker averaging |
| +X | 73.6 N | as −Z | 8 cm back (towards the robot) | Z cell ignored |
| ±Y | 65 N | ≤12 mm @ 20 mm/s, 0.6 s hold, stiffness floor 2.5 N/mm | 15 cm **up** (right) / 10 cm **down** (left) | 60 mm travel/depth limits |
| −X | n/a | n/a | around-the-pad path | **not reachable** (right J3 limit); session only |

**Guards**, all directions:

- abort = stop + 11.4 N;
- saturation (a level's stiffness < 50% of the press median) and plateau (2 levels
  < +1 N) end loading early;
- slip (force −30% while loading);
- ball travel past contact;
- blocked (goal 15 mm ahead of the ball with no force);
- the off-axis cell;
- stale force or joints;
- all force limits need 2 consecutive samples (spike-proof);
- Space / q abort, s stop.

### 4. Clean

Delete any episode that isn't `ok`, is incomplete, is more than 8 mm off the pad centre, or
has a real zero-drift flag. The 13 drift flags in `s195906` are a known artefact of an old
zeroing bug and are kept.

### 5. Post-process: `process_contact_episodes.py`

`process_contact_episodes.py --cell 0:L=0.15:beam=0,0,-1 --cell 1:L=0.15:beam=1,0,0 [--bend-scale 0.5]`

Output: `recordings_processed/<episode>.csv`, one file per press. The raw data isn't modified.

- **Trimmed** from 5 load-cell frames before the first touch to the first frame after the
  force drops off.
- **Force** is taken against each press's own zero, 3-sample median (spike-proof).
- **Pad-bend model:** each bar is an end-loaded cantilever. Its face tilts by
  θ = 1.5·δ/L (δ = ball travel past first touch along the push axis, L = 0.15 m) about
  (bar × push), so the push-back force leans towards the bar's free end. It is pure-axis
  at the touch. The encoder-seen δ includes the arm's own give, so the main estimate uses
  **50% of θ**.
- **Columns:**

  | columns | meaning |
  |---|---|
  | `t js_stamp phase level static` | timing and segment labels (`static` = the settled part of each hold) |
  | `F`, `defl_mm` | load-cell magnitude (N) and ball travel past the touch |
  | `Fx Fy Fz`, `cp_x cp_y cp_z` | **main estimate (50% bend)**: force on the robot, and where it acts on the ball (ball centre − R·u) |
  | `Fx_full…`, `cp_full_…` | 100% bend (upper bound) |
  | `Fx_axis…`, `cp_axis_…` | no bend (pure push axis) |
  | `q_* qd_* eff_*` | the pressing arm's joints |

  Everything is in `base_link`.
- **Main-estimate tilt at peak:** ±Y 9–13°, −Z / X 4–7°, +Z 3–4°.

### 6. Fit and evaluate (next step)

1. **One key frame per hold.** Fit on key frames, not on 100 Hz rows. The "static"
   holds are not truly static: the drift correction keeps running, and |qd| reaches
   ~0.02 rad/s. The force also arrives at only ~10.8 Hz, which is ~13 fresh samples in a
   1.2 s hold and ~6 in a 0.6 s ±Y hold. For each hold, take its settled tail (drop the
   first part after the step) and average over that window:
   - the force and contact point, over fresh load-cell samples only (after the median);
   - `q`, `qd` and effort, over the same time window.
   Keep the sample count and the standard deviation of each as a quality weight. The
   press's own pre-touch rows (`approach` / `post_tare`, F ≈ 0) give its zero-force key
   frame. Averaging over the window also makes the load cell's latency against
   `/joint_states` irrelevant.
2. Per arm: fit the per-joint torque constant on the **change from each press's
   zero-force key frame**, so gravity cancels and CAD mass errors can't bias K:

       ΔI_j = eff_j(hold) − eff_j(pre-touch) ≈ ( J_c(q)^T F_ext + Δg(q) )_j / K_j

   `J_c` is the MuJoCo Jacobian at `cp`. `Δg` is the model's small gravity change over
   the pad travel (a few mm); it is barely sensitive to mass errors. Use the IK-scene
   model (`scene_inverse_kinematic.xml`). Include the per-arm FK offset, and give J7 its
   own scale. Undo the driver scaling first: ×1/13 and ×1/25, then 0.01 A per YM count
   and 1 mA per PH42 count.
   - **This K is a drive-direction K (≈ K·η).** Every press is a loading staircase with a
     straight retract, so there are no unloading holds. Load-dependent friction therefore
     looks exactly like a smaller K and can't be separated from it. That is the right K
     for estimating the force the arm applies. **Do not reuse it** in the gravity fit,
     where joints are often backdriven.
   - **Do not fit friction terms** (F_c, F_v, F_L) here: the holds can't identify them.
     Only a per-joint constant offset is allowed (per press, if the fit structure uses
     one).
   - A clean K and η would need an extra batch with a mirrored **unloading** staircase
     (the same levels on the way back, holding at each). Not collected; optional.
3. **End-to-end:** invert the fitted model to estimate `F_ext` at `cp` from the efforts,
   and compare with the measured `Fx Fy Fz` (see the top of this document).
   - **Weighted solve.** `F̂ = argmin Σ_j ((K_j·I_j − g_j(q) − (J_c^T F)_j) / σ_j)²`, where
     σ_j is joint j's torque noise: the hold's current spread plus a friction band,
     times K_j. Without the weights, J5–J7 (short levers, mostly friction and 0.01 A
     resolution) count as much as J2/J4.
   - **Two gravity sources**, reported side by side:
     - *model gravity* `g(q)`: the real deployment number (a robot in use has no
       pre-touch zero);
     - *baseline gravity* (the press's pre-touch current): only the K and Jacobian error.

     The gap between them shows whether the mass model or K limits accuracy.
   - **Per-direction report.** At each pose, take the SVD of the weighted `J_c^T`. Report
     the error along the best- and worst-observed force directions as well as the
     magnitude and direction errors. Flag poses where the worst direction is nearly
     blind (small singular value) rather than averaging them in.
   - **Hold-out: leave one base pose out.** Group presses by (session, pose) and use about
     5 group folds. All 5 orientations and every level of a pose stay together, so twins
     never land on both sides. Never split by press or by row.
   - **Not covered** (say so in the report): left +Y (7 presses, 2 poses) and −X on both
     arms.

**Tool:** `scripts/fit_contact_model.py` (key frames → K fit → leave-pose-out evaluation;
`--force main|full|axis`). Output goes to `scripts/fit_contact_out/`.

**First results (2026-09-28, main force, 4921 holds):**

- **One K per joint does not fit.** Current per unit torque depends on whether the joint
  is **driving** the load or being **backdriven** by it (gear efficiency). Driving
  holds on J2–J5 give a consistent K on both arms (J2 3.9/3.9, J4 2.4/2.4, R² up to
  0.95). Backdriven holds read 1.5–4× less current, so the apparent K is 1.5–4× higher.
  √(K_drive/K_back) gives η ≈ 0.5–0.8 on J2–J5. The script labels each joint in each
  hold as driving or backdriven from the measured current change × motion since the
  baseline, so a deployed estimator can do the same. It then uses a separate K per label.
- **J6/J7** give the opposite ratio with poor R²: stiction and small torques dominate.
  J7 (PH42, **1 mA per count**: e-manual Present Current unit; rated 1.5 A, hardware
  limit 4.5 A) is **clipped at 1.500 A** by the driver's current limit. It is pinned in 15%
  of holds above 60 N; while pinned the joint yields. Pinned holds are excluded from the
  fit. Its backdriven K is 18.7 on both arms, 4× the chart's 4.6 (unexplained).
- **Camera mass can't explain the K gap.** The press K is fitted on current changes, so
  it is mass-free: its gap to the chart is efficiency. Fitting the camera mass/COM from
  the press baselines (`scripts/fit_camera_mass.py`) gives nonsense (0.8–0.9 kg, or a
  negative mass with J5–J7 only) and ≤0.05 A held-out gain. The camera's signal
  (0.1–0.4 N·m) is below this data's gravity noise (0.6–1.8 A RMS). The model has a
  stock D405 (72 g, from the upstream URDF) with **no housing**, and the right housing is
  heavier and further out. Enter the housings as **measured** values (scale + CAD COM),
  not fitted.
- **Residual ≈ 1–3 A per joint** even within a label. This is the stiction band of a
  loading-only press, and it limits everything below.
- **End to end:** along each pose's best-observed direction the error is only 2–10 N.
  Along the worst-observed direction it is 25–60 N (σ ≈ 40–70 N), and the magnitude is
  overestimated by 10–50 N. Along the known push axis alone, the median |error| is:

  | push | right | left |
  |---|---|---|
  | ±Y | 5 N (13%) | 7–11 N (21–31%) |
  | −Z | 21 N (~45%) | 21 N (~45%) |
  | +X | 22 N (~50%) | 32 N (~85%) |
  | +Z | 29 N (~100%) | 20 N (~75%) |

- **Joint model (`fit_joint_model()`, the main K estimate).** One least-squares fit
  over all presses and directions:

      I = offset[press, joint] + x / K[joint, state]

  - `state` is driving, backdriven or stuck, from the joint's motion between the zero
    and the top hold.
  - Driving K agrees across the arms: J2 3.7/3.7, J3 3.6/2.7, J4 2.0/2.1, J5 2.5/2.5.
  - For J2, √(K_drv·K_back) = 5.3/5.6, which matches the chart's 5.33.
  - J6 comes out inverted (K_drv 11–13 > K_back 7.5–9). It is unresolved.
  - For inversion, the typical offset (the current jump when a joint sticks, signed by the
    load direction) is subtracted. Each joint is labelled from a first force estimate,
    then the force is solved again.
- **Stiction limits force accuracy, not the K model.** Median over all holds with the
  baseline zero, single K vs joint model:
  - |error|: 40.2 vs 40.3 N;
  - push-axis error: 19.2 vs 17.9 N.

  With model gravity the joint model is slightly better (48 → 45 N). The friction scatter
  (1–2 A per joint, σ ≈ 45–70 N along the worst direction) dominates either way. The next
  gains need less scatter in the data: the unloading staircase (`--unload-steps`), dither
  during holds, and orientations that load J5.
- **Rig changes for the next batch** (`contact_force_episodes.py`, not yet run on the
  robot):
  - **Overload guard.** A per-joint leaky heat integral of (I/I_ref)² − 1 (τ = 30 s).
    I_ref is rated current (10.7 A on YM080, 11.0 A on YM070) or 1.3 A on J7. Loading
    stops at 60%, and the press aborts at 100%, of the most any good press survived:
    13.4 / 11.6 / 5.5. The old full unload staircase doubled the time above rated and
    tripped the protection.
  - **`--unload-steps` is now a zig-zag.** After each loading hold, the arm backs off
    to a force where every joint is predicted at ≤ 90% of I_ref (at least one level
    down), holds there, and continues up. Back-off holds are recorded as phase
    `backoff`, level 100 + k.
  - **`--dither-mm`** (default off) oscillates the goal along the push axis during
    holds, with 2 periods per static tail.
  - `fit_contact_model.py` skips back-off holds for now. They need their own labels:
    motion reversed.
- **Model gravity is worse than the press's own zero** by 0–25 N along the push axis,
  so the gravity map (a·g/K + c from the baselines) also needs work.

Known unmodelled error: **ball-on-pad friction.** A single-axis cell reads only the normal
load. Any sideways force carried by friction between the ball and the pad appears in the
joint currents but not in `Fx Fy Fz`. The `_full` / `_axis` bracket covers pad tilt, not
this. It is expected to be largest on the soft ±Y pads. Check it in the evaluation:
per push direction, look for a direction error that is biased and grows with `defl_mm`.
## Data collected (valid presses, with the number of base poses)

| arm | −Z | +Z | +X | +Y | −Y | total |
|---|---|---|---|---|---|---|
| right | 96 (20) | 58 (14) | 88 (21) | 89 (20) | 59 (17) | 390 |
| left | 92 (19) | 67 (23) | 74 (16) | 7 (2) | 68 (16) | 308 |

- Raw: `scripts/recordings/contact_<date>/<arm>_<dir>_s<session>_p<pose>_o<n>_<time>/`
  holds `samples.csv` (100 Hz: every `/joint_states` message, the latest force, and the
  contact point) and `episode.json` (zeros, levels, contacts, orientation, marker pose,
  result).
- Processed: `scripts/recordings_processed/`.

## Tools

| script | purpose |
|---|---|
| `contact_force_episodes.py` | the rig: `monitor`, `calibrate`, `probe`, `goto`, `episode`, `session`, `auto` |
| `process_contact_episodes.py` | trim, force vector with pad-bend model, contact point |
| `orientation_sweep_check.py` | right-arm orientation sweep about a fixed ball centre (kinematics / IK check) |
| `marker_ee_snapshot.py` | marker transform + EE poses per Enter |
| `camera_calib_snapshots.py`, `camera_calib_solve.py`, `camera_calib_padfit.py` | head-camera calibration |
