# SpaceMouse "dead zone" debug (2026-12-05)

## Symptom

When you wiggle the SpaceMouse a little, the robot does not react. Past some
small distance it then suddenly moves. Possible causes: motor backlash, the
control signal reverting, or a threshold in the software chain.

## Status

- Not measured on the robot yet. The scripted test was set up but not run: the
  robot was switched off because the test was judged unsafe to run as
  prepared, and the IK solver is about to change anyway.
- The strongest suspect from reading the code is the IK solver's convergence
  tolerance (below).

## The chain and its thresholds

| Stage | Where | Threshold | Dead zone? |
|---|---|---|---|
| SpaceMouse driver | `spacemouse_mapper.launch.py` (joy_node) | `deadzone 0.0` | no |
| Mapper (joy_hand) | `include/ffw_spacemouse/ee_teleop_base.hpp` | cubic curve `pos_step*rate*(1.5*a)^3`; `max_goal_lead_m 0.05` / `max_goal_lead_rad 0.35` | no: soft start, no step. The lead limit only clamps a goal that has run far ahead |
| Solver leash (clip_target) | `ffw_collision_checker/src/ffw_ik_solver_teleop.cpp:729` | `clip_leash_max_dist_m 0.01`, `clip_leash_max_angle_rad 0.1` | no: it limits how far the target is from the arm, it does not hold small moves back |
| **IK convergence** | `ffw_collision_checker/include/teleop_solver_config.hpp:15`, `src/ffw_ik_solver.cpp:368` | **`tolerance 2.5e-3`** | **yes, likely** |
| IK stall stop | same, sliding window | `ee_improvement_rate 1e-5`, `ee_window 15` | possible extra hold |
| Joint publish | `ffw_ik_solver_teleop.cpp:1351` | skips changes < `1e-4` rad (0.006°) | negligible |
| Motors | Dynamixel | backlash / stiction | unknown, needs data |

### Why the IK tolerance is the main suspect

```cpp
// ffw_ik_solver.cpp ~368, solveStep()
result.error = (task_weight.asDiagonal() * err_).norm();   // position + weighted orientation
if (result.error < cfg.tolerance) {   // 2.5e-3
    result.converged = true;
    return result;                    // no Jacobian, no step
}
```

- Below 2.5 mm of weighted error (position + `ori_weight 0.5` × orientation),
  the solver takes **no step at all**. The arm stays where it is while the goal
  drifts away. This matches "I can wiggle without a reaction".
- Once the error passes 2.5 mm, the solver steps at `step_size 0.15` per tick.
  So the arm catches up all at once, and then stops again as soon as it is
  within 2.5 mm. This matches "then it suddenly moves". It also means the
  steady-state error can be up to 2.5 mm.
- On a direction reversal, up to about 2 × 2.5 mm of hand travel can pass with
  no motion. The arm is parked up to 2.5 mm short on one side, and the goal has
  to cross to 2.5 mm past it on the other side.

**2.5 mm is too high for SpaceMouse fine work.** Options for the IK update:

1. Lower `cfg.tolerance` for teleop to about 0.3–0.5 mm. This is the simplest
   change, but check CPU load and idle jitter.
2. In the teleop path, do not return early. Keep stepping while the target is
   moving, and keep the tolerance only to decide when to idle or sleep.
3. Make the convergence test hysteretic: stop below a small value (about
   0.3 mm), and only start again above a slightly larger one. This avoids
   chatter without a 2.5 mm band.

Also check the sliding-window stall stop. With a small, slowly growing error,
`rate < 1e-5` over 15 ticks could also freeze the solver.

`tolerance` is a static config, not a ROS param. A change needs a rebuild,
which is not possible on a running robot.

## Tools (`test/teleop_chain_debug/`)

- `record.sh [name]`: records only the chain topics to
  `~/ffw_recordings/teleop_debug_<date>_<name>`. These are /<arm>/joy,
  spacemouse ee_target_pose/delta, teleop_core ee_goal, ik_solver
  target/achieved/real_ee_error/debug, the leader joint_trajectory and
  /joint_states. It never records all topics, because that starves
  /joint_states.
- `wiggle_override.py --arm right --axis x [--levels 0.5 1 2 3 5 8]`: runs a
  scripted, exactly repeatable wiggle.
  - It freezes that arm's joy_node with SIGSTOP, so it does not fight the real
    SpaceMouse, and publishes `/<arm>/joy` itself.
  - The input is a square wave: 3 cycles per level, 1 s each way.
  - The axis value is inverted from the mapper's cubic curve, so the goal moves
    exactly D mm.
  - The joy_node is always resumed (SIGCONT) on exit. Levels above 15 mm are
    refused.
  - Before running, it asks you to type `yes`. The robot must be in ARM mode,
    with someone at the E-stop.
- `analyze.py <bag> --arm right`: computes the reversal dead band for each hop:
  goal → leashed target → IK achieved (mm), then command → measured for each
  joint (deg). It also writes `chain_<arm>.png`. On a synthetic bag it read a
  0.6° backlash as 0.69°; the floor for a healthy hop is about 0.25 mm / 50 ms.

### How to read the result

- A band of about 2.5 mm (up to 5 mm on reversal) on **leashed target → IK
  achieved**, with `command → measured` near 0, means the IK tolerance.
- **IK achieved** follows, but **command → measured** shows a band of a few
  tenths of a degree: motor backlash or stiction.
- A band on **goal → leashed target**: the leash or lead logic, which is not
  expected.

Run the test again after the IK update. If the 0.5–2 mm levels move the arm,
the IK dead zone is gone.
