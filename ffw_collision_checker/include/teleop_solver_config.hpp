#pragma once

// Static solver/collision tuning of ffw_ik_solver_teleop, shared with
// ffw_ik_shadow_solver so a parallel solve runs with identical settings.
// Live settings (frozen joints, arm weights) travel on /ik_solver/live_state.

#include "ffw_ik_solver.h"

namespace ffw_ik {

inline SolverConfig teleopSolverConfig() {
  SolverConfig cfg;
  cfg.damping = 2e-3;
  cfg.step_size = 0.15;
  cfg.tolerance = 2.5e-3; // 0.25cm
  cfg.track_orientation = true;

  // Loosen stall conditions to prevent giving up during slow teleop
  cfg.ee_improvement_rate = 1e-5;
  cfg.ee_window = 15;

  // Increase orientation weight significantly so it doesn't get suppressed by
  // damping
  cfg.ori_weight = 0.5;

  // Revert back to the default nullspace behavior (Type 0) to prevent the
  // Manipulability solver from violently jerking the arm backwards (which feels like a teleport).
  cfg.nullspace_type = 3;
  cfg.nullspace_amplitude = 0.1;

  // Secondary terms (arm fold, manipulability) act only in the EE null space,
  // so they never hold the gripper off target. Unprojected, the linear arm
  // fold left a steady ~4.5 mm EE error above tolerance, the solver never
  // settled and the elbow crept up ~9 cm (bag elbow_up_20261201_155648).
  cfg.project_secondary = true;
  return cfg;
}

inline CollisionCostConfig teleopCollisionConfig() {
  CollisionCostConfig col;
  col.collision_margin = 0.10;
  // Left fingers may come much closer to right fingers than the global
  // d_safe allows (bimanual hand-overs / close grasps).
  col.pair_margins = {{"gripper_l_", "gripper_r_", 0.01}};
  col.weight_scale = 0.025;
  // Arm fold as an exponential barrier: ~0 in normal poses (UA<->UB d of
  // 0.08-0.13 m), 0.005 at d = 0.20 m, x2.7 every 2 cm beyond. Its
  // gripper-moving part leaks in smoothly from ~0.20 m (half at 0.24 m), so
  // only extreme folds may pull the gripper off target.
  col.arm_dist_weight = 0.005;
  col.arm_fold_barrier_dist = 0.20;
  col.arm_fold_barrier_scale = 0.02;
  col.arm_fold_leak_dist = 0.24;
  col.arm_fold_leak_scale = 0.01;
  return col;
}

}  // namespace ffw_ik
