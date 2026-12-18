#pragma once

#include <deque>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <mujoco/mujoco.h>
#include <proxsuite/proxqp/dense/dense.hpp>

// ---------------------------------------------------------------------------
// FFW IK Solver
// Damped-least-squares QP-based inverse kinematics for the FFW dual-arm robot.
//
// Usage:
//   IKSolver solver(model);
//   auto traj = solver.solve(data, target_left, target_right, cfg, col_cfg);
//   // traj[i] is the joint position vector (nq) at step i
// ---------------------------------------------------------------------------

namespace ffw_ik {

// ============================================================
// Configuration
// ============================================================

struct SolverConfig {
  double damping = 4e-3;
  double step_size = 0.2;
  double tolerance = 5e-3;
  double joint_vel_limit = 3.1;
  int max_steps = 100;
  int topk_contacts = 5;
  bool qp_verbose = false;
  bool debug_prints = true;  // [IK DEBUG] QP failure / huge-jump / CBF prints (off in background planners)
  bool track_orientation =
      true; // If true, tracks 6D pose. If false, tracks only 3D position.

  // Task-space weights
  double pos_weight = 1.0; // Weight for translational error (meters)
  double ori_weight =
      0.075; // Weight for rotational error (radians). Increased by 50%.
  double left_weight_scale = 1.0;
  double right_weight_scale = 1.0;

  // Dynamic Orientation Weights ("Reach then Align")
  double dynamic_ori_far_thresh =
      0.3; // Distance (m) beyond which ori_weight is heavily discounted
  double dynamic_ori_close_thresh =
      0.1; // Distance (m) under which ori_weight is applied 100%
  double dynamic_ori_far_discount =
      0.20; // Scale factor applied to ori_weight when far away (80% discount)

  // Adaptive Damping
  double adaptive_damping_drop_thresh =
      0.10; // Error under which damping scales down proportionally
  double adaptive_damping_min_scale =
      0.01; // Minimum damping scale to avoid numerical instability

  // Mass-weighted H: λ * M added to J^T J before damping.
  // Heavier DOFs (torso) become proportionally more expensive to move,
  // so the solver naturally reaches targets via lighter distal joints first.
  // Tune in the range [1e-4, 1e-2]; set to 0.0 to disable.
  double inertia_weight = 5e-3;

  // Sliding-window early-stop: end-effector improvement
  int ee_window = 5;
  double ee_improvement_rate = 0.02;

  // Sliding-window early-stop: minimum contact distance stability
  int dist_window = 5;
  double dist_stability_thresh = 0.002;
  double dist_safe_ratio = 0.98;

  // Minimum objective to accept an early-stop as "converged"
  double early_convergence_obj = 0.87;

  // Dynamic Null-Space Injection
  double nullspace_weight = 1e-2;   // Priority of the null-space cost
  double nullspace_amplitude = 0.5; // Max velocity amplitude (rad/s)
  double nullspace_frequency = 0.2; // Frequency of the sine wave (Hz)
  int nullspace_type = 0;           // 0 = Sinusoidal, 1 = Joint Centering

  // Joints to freeze during IK (e.g. head, neck)
  std::vector<std::string> frozen_joints = {"head"};

  // ---- Effort / motion costs (all off by default = previous behaviour) ----
  // Gravity effort: effort_weight * 1/2 sum_i (tau_g,i(q+dq) / tau_rated,i)^2
  // over the 14 arm joints (actuator_profiles.hpp rated torques), linearised
  // with dtau_g/dq by finite differences. Pulls toward low holding-torque
  // postures.
  double effort_weight = 0.0;
  // inertia_weight * M uses the MJCF armature (a 0.5 placeholder on every
  // joint); true swaps it for the actuators' reflected rotor inertia
  // (gear^2 * J_rotor: 1.69 / 0.85 / 1.25 kg m^2 for joints 1-3 / 4-6 / 7).
  bool inertia_actuator_armature = false;
  // Joint change: joint_change_weight * sum_i (dq_i / (range_i / 2))^2 —
  // per-step joint motion normalised by each joint's half range (unlimited
  // joints use pi).
  double joint_change_weight = 0.0;
  // Joint posture target: posture_weight * 1/2 sum_i (q_i + dq_i - posture_target_i)^2 over the DOFs with a
  // finite target (per DOF, nv long; NaN = none). Its gradient is a secondary term (projected into the EE null
  // space with project_secondary), so it moves the elbow / wrist posture, not the hand. Off by default; the IK node
  // sets it from /ik_solver/posture_target (the SMTM remove follows the insert's own joint path).
  double posture_weight = 0.0;
  std::vector<double> posture_target;
  // Joint-limit room (2026-12-15): an arm joint within limit_room_band (rad) of a limit is pushed away from it by up
  // to limit_room_step rad per solve, through the EE null space (project_secondary) -> the elbow swivel / wrist
  // arrangement drifts toward room while the hand tracks, instead of the arm settling into whichever posture is
  // nearest (and then a dead end).  Weight 0 = off.  Arm joints only (name contains "arm_").
  double limit_room_weight = 0.0;
  double limit_room_band = 0.35;
  double limit_room_step = 0.003;
  // Project the secondary gradients (arm-fold attractor, gravity effort,
  // manipulability null space) through N = I - J^+ J of the EE task over the
  // unfrozen DOFs, so they can only move the arm in ways that leave the EE
  // pose unchanged and never leave a steady-state EE error.
  bool project_secondary = false;
  // Damping (lambda^2) of the projector's pseudo-inverse. Larger = smoother
  // through singularities (straight elbow), slightly less exact elsewhere.
  double projection_damping = 1e-4;
};

// d_safe override for contacts between two specific body groups, matched by
// body-name prefix in either order (e.g. left gripper <-> right gripper).
struct PairMargin {
  std::string body_prefix_a;
  std::string body_prefix_b;
  double margin;
};

struct CollisionCostConfig {
  double collision_margin = 0.155; // Used as d_safe
  // Per-pair d_safe overrides; the first matching entry wins, every other
  // contact uses collision_margin.
  std::vector<PairMargin> pair_margins;
  // d_safe for contacts with a keep-out zone box (geom name zone_*; smtm_zones.hpp). Absolute: collision_scale does
  // not touch it. < 0 = collision_margin. The boxes stand for real fixtures, so the arm only needs real clearance.
  double zone_margin = -1.0;
  double cbf_alpha = 0.5; // How aggressively to enforce the safe margin
  double slack_penalty =
      1e6; // Massive penalty for getting too close (infeasibility fallback)

  // Legacy soft repulsion params (kept for backwards compatibility if needed)
  double weight_scale = 0.01;
  double epsilon = 1e-1;

  double arm_dist_weight = 0.025;
  // Arm-fold barrier (0 = off: classic quadratic 1/2 w d^2 on the UA<->UB
  // distance d). > 0: exponential barrier w s exp((d - d0) / s) with
  // d0 = arm_fold_barrier_dist, s = arm_fold_barrier_scale -- ~zero force in
  // the natural range (d well below d0), w at d = d0, growing e-fold every s.
  double arm_fold_barrier_dist = 0.0;
  double arm_fold_barrier_scale = 0.02;
  // Smooth projection leak for the arm-fold term (used with
  // SolverConfig::project_secondary). The fold gradient is split into its
  // EE-null-space part (always kept) and its EE-moving part, which is let
  // through with alpha(d) = sigmoid((d - leak_dist) / leak_scale): ~0 in
  // normal poses (gripper exact), ramping in only for extreme folds so the
  // barrier may then pull the gripper to protect the arm. 0 = never leak.
  double arm_fold_leak_dist = 0.0;
  double arm_fold_leak_scale = 0.01;
};

// ============================================================
// Internal data types (exposed for inspection / logging)
// ============================================================

struct ContactInfo {
  int contact_index = -1;
  double dist = std::numeric_limits<double>::infinity();
  double margin = 0.0; // d_safe for this pair (0 when queried without a config)
  int geom1 = -1, geom2 = -1;
  int body1 = -1, body2 = -1;
  Eigen::Vector3d normal = Eigen::Vector3d::Zero();
  Eigen::Vector3d p1 = Eigen::Vector3d::Zero();
  Eigen::Vector3d p2 = Eigen::Vector3d::Zero();
  std::vector<mjtNum> Jdist_row;

  // Signed distance past this pair's d_safe; < 0 means inside the margin.
  double clearance() const { return dist - margin; }
};

struct ContactResult {
  int total_contacts = 0;
  std::vector<ContactInfo> closest;
};

struct StepResult {
  double error = std::numeric_limits<double>::infinity();
  double objective_ee = 0.0;
  double objective_collision = 0.0;
  double objective_total = 0.0;
  double min_dist = std::numeric_limits<double>::quiet_NaN();
  double min_clearance = std::numeric_limits<double>::quiet_NaN();
  bool converged = false;
  bool early_converged = false;
  bool stalled = false;
  ContactResult contacts;
};

// ============================================================
// IKSolver
// ============================================================

class IKSolver {
public:
  explicit IKSolver(mjModel *model);

  // ----------------------------------------------------------
  // High-level API
  //
  // Runs IK from the current d->qpos toward (target_l, target_r).
  // Returns a variable-length trajectory: one qpos snapshot per step,
  // including the final (converged or stopped) pose.
  //
  // d->qpos is mutated in-place; callers should save/restore if needed.
  // ----------------------------------------------------------
  // ----------------------------------------------------------
  // High-level API (Pose Target)
  // ----------------------------------------------------------
  std::vector<Eigen::VectorXd>
  solve(mjData *d, const Eigen::Isometry3d &target_l,
        const Eigen::Isometry3d &target_r,
        const SolverConfig &cfg = SolverConfig{},
        const CollisionCostConfig &col = CollisionCostConfig{});

  // ----------------------------------------------------------
  // High-level API (Position Target)
  // ----------------------------------------------------------
  std::vector<Eigen::VectorXd>
  solve(mjData *d, const Eigen::Vector3d &target_l,
        const Eigen::Vector3d &target_r,
        const SolverConfig &cfg = SolverConfig{},
        const CollisionCostConfig &col = CollisionCostConfig{});

  // ----------------------------------------------------------
  // Low-level API — single optimisation step.
  // ----------------------------------------------------------
  StepResult solveStep(mjData *d, const Eigen::Isometry3d &target_l,
                       const Eigen::Isometry3d &target_r,
                       const SolverConfig &cfg, const CollisionCostConfig &col,
                       std::deque<double> &error_history,
                       std::deque<double> &dist_history);

  // Scalar objective functions (exposed for external logging)
  static double eeObjective(double error);
  static double collisionObjective(double min_dist);

  // Contact query. With col, each contact gets its pair's d_safe in
  // ContactInfo::margin and results are ascending by clearance (most
  // violating first); without col, margin = 0 and results are ascending by
  // raw dist.
  void computeContacts(mjData *d, int topk, ContactResult &out,
                       const CollisionCostConfig *col = nullptr);

  // Pretty-print one step to stdout
  void printStep(int step, const StepResult &r) const;

  // Kinematic queries (baked into core class)
  std::string getKinematicTree(mjData *d) const;
  std::vector<std::string> getJointNames() const;

  // ----------------------------------------------------------
  // f1 — dual-arm EE-velocity -> joint-velocity diagnostic map.
  // Pure DLS map: does NOT mutate d->qpos (no write, no mj_fwdPosition —
  // d must already be kinematically consistent).
  //   ee_twist: 12D world-frame [v_l(3); w_l(3); v_r(3); w_r(3)] — the
  //             same stacked task-row shape solveStep builds for the
  //             two EE sites. Query a single arm by passing zeros for
  //             the other arm's six rows.
  // Returns the full nv_ dq; joints not ancestral to the driven
  // site(s) come out ~0, so ranking |dq_i| shows which motor
  // contributes most.
  // ----------------------------------------------------------
  Eigen::VectorXd mapEeTwistToDq(mjData *d, const Eigen::VectorXd &ee_twist,
                                 const SolverConfig &cfg = SolverConfig{}) const;

  // Pure math core (testable without MuJoCo):
  //   dq = (J^T W J + damping^2 I)^-1 J^T W v
  static Eigen::VectorXd dlsMap(const Eigen::MatrixXd &J,
                                const Eigen::VectorXd &v, double damping,
                                const Eigen::VectorXd &weights);

  // ----------------------------------------------------------
  // f2 — bounded push-out to the nearest collision-safe pose
  // ("goal-from-correction" solve, function B). From the current
  // d->qpos, iteratively integrates a push-out least-norm QP (no EE
  // task, no nullspace, no arm-fold attractor) driving every contact
  // to >= its pair's d_safe (collision_margin or a pair_margins
  // override), and STOPS as soon as every clearance >= -tol, or a step-to-step improvement plateau
  // is detected, or max_steps is hit — it never chases equilibrium.
  // Mutates d->qpos (mj_fwdPosition + mj_integratePos) regardless of the
  // return value: a false return still leaves d at whatever partial
  // progress was made, for the caller to use (e.g. an interpolation
  // fallback against a known-safe pose).
  // Returns true iff a safe pose (every clearance >= -tol) was
  // reached; *final_min_dist = dist of the most-violating contact of the
  // pose it leaves d in.
  // ----------------------------------------------------------
  bool clearToMargin(mjData *d, const SolverConfig &cfg,
                     const CollisionCostConfig &col, int max_steps = 50,
                     double *final_min_dist = nullptr);

private:
  mjModel *m_;
  int nv_;
  int id_l_;   // site id: left_gripper_site
  int id_r_;   // site id: right_gripper_site
  int id_lUA_; // site id: left_UA_site
  int id_lUB_; // site id: left_UB_site
  int id_rUA_; // site id: right_UA_site
  int id_rUB_; // site id: right_UB_site

  // Reusable Eigen workspace
  Eigen::MatrixXd J_;       // (6, nv)
  Eigen::MatrixXd H_;       // (nv, nv)
  Eigen::MatrixXd C_;       // identity (nv, nv) — QP inequality lhs
  Eigen::MatrixXd M_;       // (nv, nv) — dense inertia matrix
  Eigen::VectorXd g_;       // (nv)
  Eigen::VectorXd err_;     // (6)
  Eigen::VectorXd lb_, ub_; // (nv)

  // Collision gradient workspace
  Eigen::MatrixXd Jdist_all_; // (max_contacts, nv)
  Eigen::VectorXd dist_all_;
  Eigen::VectorXd w_all_;

  // MuJoCo Jacobian scratch buffers (row-major, mjtNum)
  std::vector<mjtNum> jacp_l_, jacp_r_, jacp_c1_, jacp_c2_;
  std::vector<mjtNum> jacr_l_, jacr_r_;
  std::vector<mjtNum> jacp_lUA_, jacp_lUB_, jacp_rUA_, jacp_rUB_;
  // Contact index scratch (avoids per-step allocation in computeContacts)
  std::vector<int> scratch_;
  std::vector<double> margin_scratch_; // per-contact d_safe, indexed like d->contact

  // Expanded Eigen workspace for Slack variables (nv + topk_contacts)
  Eigen::MatrixXd H_ext_;
  Eigen::VectorXd g_ext_;
  Eigen::MatrixXd C_ext_;
  Eigen::VectorXd lb_ext_;
  Eigen::VectorXd ub_ext_;

  // Cached QP — warm-started across steps
  // Using pointer to allow lazy initialization based on cfg.topk_contacts
  std::unique_ptr<proxsuite::proxqp::dense::QP<double>> qp_;
  int qp_topk_ = -1; // track the allocated size
  bool qp_initialized_ = false;

  void buildJacobian(mjData *d);
  void buildCollisionGradient(const ContactResult &contacts,
                              const CollisionCostConfig &col,
                              int &n_within_out);
  void buildJointBounds(mjData *d, const SolverConfig &cfg);
  void solveQP(const SolverConfig &cfg);

  // f2 support: builds and solves a function-local (never the warm-started
  // member qp_) least-norm push-out QP for one clearToMargin step.
  // contacts must be ALL contacts (ascending by clearance), not just top-k.
  bool buildClearQP(mjData *d, const SolverConfig &cfg,
                    const CollisionCostConfig &col,
                    const ContactResult &contacts, double band,
                    double h, Eigen::VectorXd &dq_out);

  // Dynamic Null-Space Injection State
  std::vector<char> room_dof_;  // limit_room: arm DOFs (built on first use)
  double nullspace_time_ = 0.0;
  std::vector<double> nullspace_phase_offsets_;
  std::vector<double> nullspace_frequencies_;
  double last_active_nullspace_weight_ = 0.0;

  // Interleaved Manipulability Gradient State
  Eigen::VectorXd manipulability_grad_;
  int manipulability_idx_ = 0;

  // Effort / motion cost data (per DOF; 0 rated torque = not an arm joint)
  Eigen::VectorXd tau_rated_;   // actuator rated torque (N m)
  Eigen::VectorXd ia0_;         // reflected rotor inertia (kg m^2)
  Eigen::VectorXd last_dq_;     // last QP joint velocity (for /ik_solver/debug)
  Eigen::VectorXd g_sec_;       // secondary-objective gradient
  Eigen::VectorXd g_fold_;      // arm-fold gradient (projected with leak)
  double last_fold_leak_ = 0.0; // max alpha(d) over both arms, last step
public:
  double getLastFoldLeak() const { return last_fold_leak_; }
  const Eigen::VectorXd &getLastDq() const { return last_dq_; }
private:
  Eigen::MatrixXd N_;           // EE-task null-space projector (nv x nv)
  bool have_N_ = false;
  std::vector<mjtNum> qfrc_scratch_;
  Eigen::VectorXd gravityTorque(mjData *d);  // qfrc_bias at qvel = 0

public:
  // Gravity effort cost 1/2 sum (tau_g / tau_rated)^2 at d's current pose.
  double effortCost(mjData *d);

public:
  double getLastActiveNullSpaceWeight() const {
    return last_active_nullspace_weight_;
  }
};

// ============================================================
// MultiIKSolver
// ============================================================

class MultiIKSolver {
public:
  explicit MultiIKSolver(mjModel *m);
  ~MultiIKSolver();

  // Evaluates 3 solvers concurrently from the same initial `d` state.
  // Overwrites `d` with the winning solver's next state based on EE error.
  StepResult solveStepMulti(mjData *d, const Eigen::Isometry3d &target_l,
                            const Eigen::Isometry3d &target_r, 
                            const SolverConfig &cfg, 
                            const CollisionCostConfig &col_cfg,
                            std::deque<double> &err_hist,
                            std::deque<double> &dist_hist);

private:
  mjModel *m_;
  std::unique_ptr<IKSolver> solver0_, solver1_, solver2_;
  mjData *d0_, *d1_, *d2_;
  int current_best_idx_;
};

} // namespace ffw_ik