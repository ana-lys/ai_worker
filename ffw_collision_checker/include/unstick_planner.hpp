#pragma once
// Native (C++) stall planner for the auto-unstick: the same algorithm as the former python planner
// (scripts/unstick: recover.py, tilt_line.py, bg_plan.py, fast_time.py), on the robot's own IK solver, run on
// background threads inside ffw_ik_solver_teleop. One arm moves, the other arm, the lift and the head hold.
//
//   1. in parallel: the line from the current pose + fold sampling (same gripper pose, random seeds)
//   2. in parallel: the line (orientation soft, tilt only where needed) from the K nearest other folds
//   3. pick: the current pose if it goes the whole way without tilting; else the nearest fold that does; else the
//      one that goes furthest with the least tilt
//   4. one smooth detour to that fold (minimal gripper excursion, analytic gradients; a collision-penalty re-solve
//      if it clips something)
//   5. one timed trajectory: detour + line as one clamped spline, near-time-optimal timing under joint speed /
//      acceleration limits and a 5 cm/s gripper speed on the line, Gaussian-smoothed (bounded jerk)
// The line is up to 15 cm long; it ends where the arm cannot follow it safely.

#include "auto_unstick.hpp"
#include "ffw_ik_solver.h"

#include <mujoco/mujoco.h>

#include <Eigen/Dense>
#include <condition_variable>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

namespace ffw_unstick {

using Vec7 = Eigen::Matrix<double, 7, 1>;
using Vec14 = Eigen::Matrix<double, 14, 1>;

struct Options {
  int threads = 8;
  int K = 6;            // other folds whose line is tried
  int seeds = 32;       // fold samples
  int sweep_slices = 48;  // redundancy sweep: pinned values per swept joint (j1, j3, j7)
  double budget = 4.0;  // s, whole plan (detour optimiser stops at it; no new candidate after it)
  double gripper_speed = 0.10;  // m/s on the line
};

struct Request {
  int id = 0;
  int arm = 0;               // 0 = left, 1 = right
  std::vector<double> qpos;  // full solver qpos (head etc. as they are now)
  Vec14 q14 = Vec14::Zero();  // arms (left 7, right 7)
  double lift = 0;            // lift_joint (held)
  Eigen::Vector3d dir = Eigen::Vector3d::Zero();
  double vmax = 2.0, amax = 6.0;
};

// ── Fold (arm configuration) switch for a coming task (the SMTM MPC asks it at lock) ──
// "Which IK fold should the arm be in for these hand poses?"  The candidates are the current configuration and other
// folds holding the current gripper pose (fold sampling, as the unstick).  Each is followed along the given gripper
// poses with the IK node's own local solve (as the IK node will track them), scoring the joints' distance to their
// limits.  The live SMTM parts (females + latches, placed from the detections) are obstacles for the arm links here,
// and for the whole arm + hand during the switch: a separate collision copy of the model, the IK itself is unchanged
// (the IK node does not see the parts either).  If the current fold is tight and another is clearly better: one
// smooth joint-space detour to it that keeps the gripper (and the male in it) where it is, timed at 100 Hz.
struct FoldRequest {
  int id = 0;
  int arm = 1;                                 // 0 = left, 1 = right
  std::vector<double> qpos, mocap_pos, mocap_quat;  // filled from the last base (setBaseQpos / setBaseMocap)
  std::vector<double> start_q;                 // this arm's 7 joints to plan from instead of the live ones
  std::vector<Eigen::Isometry3d> poses;        // gripper-site targets (world), in order; 5 mm / 3 deg steps between
  double tight = 0.08;   // rad: the second-closest joint to its limit, anywhere on the poses, that is fine as it is
  double gain = 0.03;    // rad: what another fold must gain on that to be worth a switch
  double vmax = 0.6, amax = 1.5;  // switch timing (joint rad/s, rad/s^2)
  double budget = 10.0;  // s
  int exclude_female = -1;  // 0-based female index that is the target (its parts are not obstacles)
  std::vector<double> zones;  // keep-out boxes (filled from the planner's last setZones)
  bool held_valid = false;  // the male in the hand (live_male meshes) moves with the gripper site in the parts checks
  Eigen::Isometry3d held = Eigen::Isometry3d::Identity();  // its part-frame pose in the gripper-site frame
  // posture guard (blocked push): the poses run toward a goal that may lie past the reach of every arrangement ->
  // the best arrangement is the one that follows them furthest (>= partial_gain poses beyond the current one), not
  // only one that follows them all
  bool partial = false;
  int partial_gain = 2;
  // posture guard: candidates on the elbow swivel first (null-space walk, the gripper stays exactly where it is);
  // other arrangements only if their switch moves the gripper <= max_excursion (m; <= 0 = no limit)
  bool swivel = false;
  double max_excursion = 0.0;
  double max_excursion_free = 0.0;  // m: cap when the arm and held male are > 10 cm from every part (0 = same)
};

struct FoldResult {
  int id = 0;
  std::string kind;  // current_ok | switch | none
  double margin_cur = -1, margin_new = -1;  // second-closest joint to a limit on the poses (rad); -1 = cannot follow
  int reach_cur = 0, reach_new = 0;         // poses followed (partial requests)
  double min_cur = -1, min_new = -1;        // closest joint to a limit
  double solve_s = 0, duration_s = 0, excursion_mm = 0, parts_clear_mm = 0;
  int n_folds = 0;
  std::string why, trace;
  std::vector<Vec7> X;  // switch only: the arm's joints, 100 Hz
  Vec7 q_end = Vec7::Zero();
};

class Ctx;  // per-thread solver context (own model copy, data, solvers)

class Planner : public ffw_teleop::PlannerIface {
 public:
  // m: the solver's model (copied per thread); col: collision config (d_safe) the plans must respect
  Planner(const mjModel *m, const ffw_ik::CollisionCostConfig &col, Options opt = Options());
  ~Planner() override;

  // PlannerIface (async, used by AutoUnstick)
  bool ready() const override { return true; }
  bool alive() const override { return true; }
  int request(char side, double lift, const Eigen::Matrix<double, 14, 1> &q14, const Eigen::Vector3d &dir) override;
  bool take(int id, ffw_teleop::UnstickPlan &out) override;
  void setLimits(double vmax, double amax) override { vmax_ = vmax; amax_ = amax; }
  // full qpos used as the base of the next request (head etc.); call each tick or before request()
  void setBaseQpos(const double *qpos) {
    std::lock_guard<std::mutex> lk(mu_);
    base_qpos_.assign(qpos, qpos + nq_);
  }
  // live part poses (mocap bodies) for the fold planner's obstacles; call each tick after the parts update
  // keep-out zones (smtm_zones.hpp boxes) applied to every planning context at the next request
  void setZones(const std::vector<double> &boxes) {
    std::lock_guard<std::mutex> lk(mu_);
    zones_ = boxes;
  }
  void setBaseMocap(const double *pos, const double *quat) {
    std::lock_guard<std::mutex> lk(mu_);
    base_mpos_.assign(pos, pos + 3 * nmocap_);
    base_mquat_.assign(quat, quat + 4 * nmocap_);
  }
  // fold switch (async): request -> id; take(id) once planned
  int requestFold(FoldRequest r);
  bool takeFold(int id, FoldResult &out);
  FoldResult planFold(const FoldRequest &r);  // synchronous

  // synchronous plan (also used by the CLI); trace = timing breakdown
  ffw_teleop::UnstickPlan plan(const Request &r, std::string *trace = nullptr);

 private:
  template <class F>
  auto submit(F f) -> std::future<decltype(f(std::declval<Ctx &>()))>;
  void workerLoop(int i);
  void managerLoop();

  int nq_ = 0;
  std::vector<std::unique_ptr<Ctx>> ctx_;  // [0] = manager's own, [1..] = pool
  std::vector<std::thread> workers_;
  std::queue<std::function<void(Ctx &)>> jobs_;
  std::mutex jm_;
  std::condition_variable jcv_;
  bool stop_ = false;

  std::thread manager_;
  std::mutex mu_;
  std::condition_variable mcv_;
  std::queue<Request> pending_;
  std::map<int, ffw_teleop::UnstickPlan> done_;
  std::queue<FoldRequest> pending_fold_;
  std::map<int, FoldResult> done_fold_;
  std::vector<double> base_qpos_, base_mpos_, base_mquat_, zones_;
  int nmocap_ = 0;
  int next_id_ = 0;
  double vmax_ = 2.0, amax_ = 6.0;
  Options opt_;
};

}  // namespace ffw_unstick
