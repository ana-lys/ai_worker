#pragma once
// Posture guard (2026-12-15): the IK node keeps the arm out of dead ends by itself, for SpaceMouse teleop.
//
// Two triggers, both cheap per tick (joint margins + two poses), the search itself runs on the fold planner's
// background threads (unstick_planner.cpp planFold: the current arrangement first, then other arrangements holding
// the same gripper pose, collision-checked against the live parts and the held male, plus a smooth switch):
//
//   BLOCKED (on demand): the operator's goal runs away from the hand (raw goal - achieved > blocked_gap /
//     blocked_ang), the hand makes no progress toward it, and an arm joint sits on its limit.  The solver itself
//     never says so: the leash hands it a goal 1 cm away, it settles there and reads "converged".  Detected within
//     blocked_s; the search follows a short line from the hand toward the goal (blocked_line m / blocked_rot rad
//     beyond the hand) and the switch plays right away while the operator keeps pushing.
//   PREEMPT: the second-closest joint to a limit < tight -> check whether the current arrangement can still move
//     +-probe_pos / +-probe_ang in every direction (a star of out-and-back lines); another arrangement that can,
//     with gain to spare, is switched to once the operator rests (idle_s without input) — never while moving.
//     Checked again only after the hand moved recheck_pos / recheck_ang since the last check (on demand, no timer).
//
// A truly unreachable goal (out of the arm's workspace in every arrangement) gets one search, then is remembered as
// a dead end for that hand pose + push direction: no search spam, the arm just stays at the edge.

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <deque>
#include <string>
#include <vector>

namespace ffw_teleop {

struct PostureGuardCfg {
  bool enabled = true;
  bool preempt = true;           // preemptive switches (blocked ones always run when enabled)
  double tight = 0.20;           // rad: preemptive check below this second-closest joint margin
  double on_limit = 0.03;        // rad: "a joint sits on its limit"
  double blocked_gap = 0.012;    // m: raw goal - achieved (leash is 1 cm)
  double blocked_ang = 0.12;     // rad (leash is 0.1 rad)
  double blocked_s = 0.15;       // s of no progress
  double progress_v = 0.01;      // m/s toward the goal (0.1 rad/s for rotation) counts as progress
  double blocked_line = 0.01;    // m past the goal along the push
  double blocked_rot = 0.05;     // rad past the goal along a rotational push
  double dead_radius = 0.03;     // m: a dead end found here covers this much of the same push
  double dead_ang = 0.35;        // rad: ... and this much hand rotation
  double probe_pos = 0.03, probe_ang = 0.17;
  double recheck_pos = 0.01, recheck_ang = 0.08;
  double idle_s = 0.4;
  double step_pos = 0.005, step_ang = 0.05;  // pose spacing for the planner (it follows them in order)
};

class PostureGuard {
 public:
  enum Mode { NONE = 0, PREEMPT = 1, BLOCKED = 2 };
  using Vec7 = Eigen::Matrix<double, 7, 1>;
  using Iso = Eigen::Isometry3d;

  explicit PostureGuard(PostureGuardCfg c = PostureGuardCfg()) : c_(c) {}
  PostureGuardCfg &cfg() { return c_; }
  const std::string &status() const { return status_; }

  static void margins(const Vec7 &q, const Vec7 &lo, const Vec7 &hi, double &m1, double &m2, int &j1) {
    Vec7 m = (q - lo).cwiseMin(hi - q);
    j1 = 0;
    m1 = m2 = 1e9;
    for (int i = 0; i < 7; ++i) {
      if (m[i] < m1) {
        m2 = m1;
        m1 = m[i];
        j1 = i;
      } else if (m[i] < m2) {
        m2 = m[i];
      }
    }
  }

  // One tick.  busy = a search or a switch of ours / anyone's is in flight.  Returns the mode of a new search to
  // send now (poses filled), or NONE.
  Mode tick(double now, const Vec7 &q, const Vec7 &lo, const Vec7 &hi, const Iso &ach, const Iso &goal, bool busy,
            std::vector<Iso> &poses) {
    poses.clear();
    hist_.push_back({now, ach});
    while (hist_.size() > 2 && now - hist_.front().t > std::max(0.3, c_.blocked_s + 0.1)) hist_.pop_front();
    if (!c_.enabled) return NONE;
    double m1, m2;
    int j1;
    margins(q, lo, hi, m1, m2, j1);
    m2_ = m2;

    // goal gap (translation, rotation) and progress toward it over the history window
    const Eigen::Vector3d dp = goal.translation() - ach.translation();
    const Eigen::AngleAxisd dr(goal.linear() * ach.linear().transpose());
    const double gp = dp.norm(), gr = std::abs(dr.angle());
    bool blocked_now = false;
    if ((gp > c_.blocked_gap || gr > c_.blocked_ang) && m1 < c_.on_limit && hist_.size() > 2) {
      const auto &h0 = hist_.front();
      const double dt = std::max(1e-3, now - h0.t);
      double v = 0, w = 0;
      if (gp > 1e-6) v = (ach.translation() - h0.T.translation()).dot(dp / gp) / dt;
      if (gr > 1e-6) {
        const Eigen::AngleAxisd mv(ach.linear() * h0.T.linear().transpose());
        w = (mv.axis() * mv.angle()).dot(dr.axis() * (dr.angle() >= 0 ? 1.0 : -1.0)) / dt;
      }
      const bool slow_p = gp <= c_.blocked_gap || v < c_.progress_v;
      const bool slow_r = gr <= c_.blocked_ang || w < 10 * c_.progress_v;
      blocked_now = slow_p && slow_r && dt >= c_.blocked_s;
    }
    if (blocked_now) {
      if (blocked_t0_ < 0) blocked_t0_ = now;
    } else {
      blocked_t0_ = -1;
    }
    if (busy) return NONE;

    if (blocked_t0_ >= 0) {
      // one search per (pose, push direction): a dead end is remembered
      const Eigen::Vector3d dir = gp > 1e-6 ? Eigen::Vector3d(dp / gp) : Eigen::Vector3d::Zero();
      const Eigen::Vector3d rax = gr > 1e-6 ? Eigen::Vector3d(dr.axis() * (dr.angle() >= 0 ? 1.0 : -1.0))
                                            : Eigen::Vector3d::Zero();
      // a part of the push that is not being asked for (no position gap / no rotation gap) matches anything
      auto same = [](const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
        return a.squaredNorm() < 0.25 || b.squaredNorm() < 0.25 || a.dot(b) > 0.9;
      };
      for (const auto &de : dead_)
        if ((de.T.translation() - ach.translation()).norm() < c_.dead_radius &&
            std::abs(Eigen::AngleAxisd(ach.linear() * de.T.linear().transpose()).angle()) < c_.dead_ang &&
            same(de.dir, dir) && same(de.rax, rax)) {
          status_ = "at the edge of reach (no arrangement goes further here)";
          return NONE;
        }
      // toward the goal, at most 5 cm / 0.3 rad (the mapper's goal runs far ahead while the stick is held)
      const Eigen::Vector3d lv = gp > c_.blocked_gap ? Eigen::Vector3d(dir * std::min(gp + c_.blocked_line, 0.05)) : Eigen::Vector3d::Zero();
      const Eigen::Vector3d lr = gr > c_.blocked_ang ? Eigen::Vector3d(rax * std::min(gr + c_.blocked_rot, 0.3)) : Eigen::Vector3d::Zero();
      lineTo(ach, lv, lr, poses);
      last_req_ = {now, ach, dir, rax};
      status_ = "blocked: searching another arm arrangement";
      return BLOCKED;
    }
    if (c_.preempt && m2 < c_.tight) {
      // after "no roomier arrangement here" the next check waits for a 3x larger hand move
      const double f = tight_quiet_ ? 3.0 : 1.0;
      const bool moved = !have_check_ || (ach.translation() - check_T_.translation()).norm() > f * c_.recheck_pos ||
                         std::abs(Eigen::AngleAxisd(ach.linear() * check_T_.linear().transpose()).angle()) >
                             f * c_.recheck_ang;
      if (moved) {
        star(ach, poses);
        have_check_ = true;
        check_T_ = ach;
        last_req_ = {now, ach, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
        status_ = "tight: checking room around the hand";
        return PREEMPT;
      }
    }
    return NONE;
  }

  // the planner answered the last BLOCKED search with no switch: remember the dead end
  void markDead() {
    dead_.push_back(last_req_);
    if (dead_.size() > 32) dead_.erase(dead_.begin());
  }
  void clearDead() { dead_.clear(); tight_quiet_ = false; }
  // the planner answered the last tight check with no switch / a switch
  void markTightNone() { tight_quiet_ = true; }
  void setStatus(const std::string &s) { status_ = s; }
  double margin2() const { return m2_; }

 private:
  struct Rec {
    double t;
    Iso T;
  };
  struct Req {
    double t = 0;
    Iso T = Iso::Identity();
    Eigen::Vector3d dir = Eigen::Vector3d::Zero(), rax = Eigen::Vector3d::Zero();
  };

  // poses from A along translation v (world) and rotation r (world axis * angle), planner spacing
  void lineTo(const Iso &A, const Eigen::Vector3d &v, const Eigen::Vector3d &r, std::vector<Iso> &out) const {
    const int n = std::max(1, static_cast<int>(std::ceil(std::max(v.norm() / c_.step_pos, r.norm() / c_.step_ang))));
    for (int k = 0; k <= n; ++k) {
      const double u = static_cast<double>(k) / n;
      Iso T = A;
      T.translation() += u * v;
      if (r.norm() > 1e-9) T.linear() = Eigen::AngleAxisd(u * r.norm(), r.normalized()).toRotationMatrix() * A.linear();
      out.push_back(T);
    }
  }
  // out-and-back lines along +-x, +-y, +-z and rotations about the gripper's three axes
  void star(const Iso &A, std::vector<Iso> &out) const {
    out.push_back(A);
    for (int ax = 0; ax < 3; ++ax)
      for (int sg = -1; sg <= 1; sg += 2) {
        Eigen::Vector3d v = Eigen::Vector3d::Zero();
        v[ax] = sg * c_.probe_pos;
        std::vector<Iso> l;
        lineTo(A, v, Eigen::Vector3d::Zero(), l);
        out.insert(out.end(), l.begin() + 1, l.end());
        out.insert(out.end(), l.rbegin() + 1, l.rend());
      }
    for (int ax = 0; ax < 3; ++ax)
      for (int sg = -1; sg <= 1; sg += 2) {
        const Eigen::Vector3d r = A.linear().col(ax) * (sg * c_.probe_ang);
        std::vector<Iso> l;
        lineTo(A, Eigen::Vector3d::Zero(), r, l);
        out.insert(out.end(), l.begin() + 1, l.end());
        out.insert(out.end(), l.rbegin() + 1, l.rend());
      }
  }

  PostureGuardCfg c_;
  std::deque<Rec> hist_;
  double blocked_t0_ = -1, m2_ = 1e9;
  bool have_check_ = false, tight_quiet_ = false;
  Iso check_T_ = Iso::Identity();
  Req last_req_;
  std::vector<Req> dead_;
  std::string status_ = "ok";
};

}  // namespace ffw_teleop
