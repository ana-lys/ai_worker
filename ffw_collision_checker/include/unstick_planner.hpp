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
// The line length is min(15 cm, room left in that arm's session box along the push).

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
  double budget = 4.0;  // s, whole plan (detour optimiser stops at it; no new candidate after it)
  double gripper_speed = 0.05;  // m/s on the line
};

struct Request {
  int id = 0;
  int arm = 0;               // 0 = left, 1 = right
  std::vector<double> qpos;  // full solver qpos (head etc. as they are now)
  Vec14 q14 = Vec14::Zero();  // arms (left 7, right 7)
  double lift = 0;            // lift_joint (held)
  Eigen::Vector3d dir = Eigen::Vector3d::Zero();
  double vmax = 1.0, amax = 2.0;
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
  std::vector<double> base_qpos_;
  int next_id_ = 0;
  double vmax_ = 1.0, amax_ = 2.0;
  Options opt_;
};

}  // namespace ffw_unstick
