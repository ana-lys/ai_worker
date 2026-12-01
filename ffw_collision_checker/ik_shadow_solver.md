# ffw_ik_shadow_solver — secondary IK solver

A passive second solver that runs beside `ffw_ik_solver_teleop` (the primary).
It answers one-shot "solve to these EE poses" queries starting from the live
robot state. It **publishes nothing and never commands the robot**: its only
output is the service response. It has no viewer.

```bash
ros2 run ffw_collision_checker ffw_ik_shadow_solver
```

## Service: `/ik_shadow/solve_ee_pose` (`srv/SolveEePose.srv`)

**Request**
- `solve_left` / `left_target`, `solve_right` / `right_target`: poses in
  `base_link`, the same frame as the teleop EE goals.
- An arm that isn't requested keeps its current pose as its goal. It is not
  frozen, so it still compensates for shared-lift motion, like the primary.
- `skip_goal_constraints`: solve the raw targets without the mapper's EE locks
  or limit boxes.
- `max_iterations`: `0` uses the node param.

**Response**
- `success`: converged within the solver tolerance (2.5 mm).
- `solution`: every model joint after the solve (`JointState`).
- `*_goal` / `*_clamped`: the goal actually solved for, and whether the
  constraints changed it.
- `*_achieved`, `*_dist_to_goal` (m), `*_rot_to_goal` (rad).
- `*_ee_trajectory`: EE path of both hands from the seed pose to the final pose.
  - Paths longer than `trajectory_samples` (default 20) are resampled to that
    many poses, evenly spaced by cumulative `|dp_left| + |dp_right|`, with
    position lerp and orientation slerp.
  - Shorter paths are returned as-is.
- `min_collision_dist`, `iterations`, `stalled`, `live_state_received`.
- `message`: explains anything not applied, e.g. primary missing, mapper
  missing, or the global-box TF unavailable.

## Mirroring the primary's live settings

| Setting | Source |
|---|---|
| Solver / collision tuning | `include/teleop_solver_config.hpp`, compiled into both solvers |
| Frozen joints: head, group toggles, `/teleop_locks`, `hard_locked_joints` | `/ik_solver/live_state` (`SolverLiveState`), from the primary |
| Per-arm weight: 0 while the arm group is disabled | same topic |
| EE roll/pitch/yaw locks, local and global limit boxes | `/spacemouse/<arm>/goal_constraints` (`GoalConstraints`), from each `joy_hand` |
| Dynamic obstacle | `/dynamic_obstacle_pose` |
| Seed | latest `/joint_states`; the request is refused if it is older than `joint_state_timeout_s` |

- Both state topics are **latched** (transient_local) and republished only when
  they change, so a shadow started later still gets the current state.
- Goal clamping is done in `include/goal_constraints.hpp`. It is a copy of the
  math in `joy_hand.cpp`'s `apply_ee_locks` / `apply_limit_profile` /
  `apply_global_limit_profile`: **keep the two in sync.**
- Any new live setting added to the primary or the mapper must also be added to
  these state messages, or the shadow will silently diverge.

## Behaviour notes
- Each query uses a fresh `IKSolver`, so results are deterministic and don't
  depend on earlier queries.
- The solve stops only on `converged`, not on early-convergence. The primary
  keeps stepping every tick (`disable_idle_sleep=true`), so stopping on
  early-convergence would give a coarser answer than the primary reaches.
- A steady-state offset of a few mm is normal. Arms tend to settle about
  4–5 mm from the goal, so `success=false` with a small `*_dist_to_goal` is
  usually fine.
- Typical cost: about 4 ms when it converges, about 45 ms for a full
  500-iteration solve.

## Params
`max_iterations` (500), `trajectory_samples` (20), `joint_state_timeout_s` (1.0).
