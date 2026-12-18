#pragma once
// Auto-unstick for the SpaceMouse teleop: one AutoUnstick per arm (side 'l' / 'r'), one shared planner process.
//
// Rule: precision mode off, the cap pushed to the max in one direction, and the gripper not moving along it
// (< 2 cm/s over the last 0.5 s):
//   stuck 1.0 s -> send the joint pose + push direction to the planner (background threads, unstick_planner.hpp)
//   stuck 2.0 s -> if the plan is back, play it; if not, play it as soon as it arrives (while still pushing)
//   playing     -> keep pushing = keep going; let go / push elsewhere = CANCEL: stop where it is (0.15 s, so the
//                  joints do not jerk), plan cleared, teleop holds that pose. Pushing again needs a new 2 s stall.
//   done        -> back to teleop, re-anchored on the achieved pose, SpaceMouse gain eased in (min-jerk 0 -> 1)
//                  over --unstick_ramp seconds (default 2.0), so the gripper speeds up slowly, not at full throttle.
// The plan starts from the pose of the 1.0 s snapshot; the arm keeps creeping until 2.0 s, so playback starts with
// a 0.5 s blend that matches both the current joint pose and joint velocity.
// While a plan plays, the solver is not stepped and the OTHER arm holds still (the plan assumes it does); the other
// arm's detector is paused (pause()) until the handback.

#include <Eigen/Dense>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <deque>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>


namespace ffw_teleop {

inline double minJerk(double u) {
  u = std::clamp(u, 0.0, 1.0);
  return u * u * u * (10 - 15 * u + 6 * u * u);
}

using Vec7 = Eigen::Matrix<double, 7, 1>;

struct UnstickPlan {
  int id = 0;
  std::string kind;  // direct | detour | tilt | detour+tilt | none
  int nj = 0;
  double solve_s = 0, reach = 0, tilt_deg = 0, dist = 0;
  std::vector<Vec7> X;  // the requesting arm, 100 Hz
};

// The stall planner as AutoUnstick sees it (asynchronous): ffw_unstick::Planner (unstick_planner.hpp) is the
// native implementation, run on background threads.
class PlannerIface {
 public:
  virtual ~PlannerIface() = default;
  virtual bool ready() const = 0;
  virtual bool alive() const = 0;
  // q14 = (left 7, right 7) always; side = the arm to move ('l' / 'r'); returns the request id
  virtual int request(char side, double lift, const Eigen::Matrix<double, 14, 1> &q14, const Eigen::Vector3d &dir) = 0;
  // the reply for id, if it has arrived (older replies are dropped)
  virtual bool take(int id, UnstickPlan &out) = 0;
  // joint speed (rad/s) / acceleration (rad/s^2) limits of the timed plans
  virtual void setLimits(double vmax, double amax) = 0;
};

class AutoUnstick {
 public:
  static constexpr double kHz = 100, kSearch = 1.0, kExec = 2.0, kVStuck = 0.02;
  // Push thresholds on the RAW stick deflection (the push signal is cubed: raw = cbrt(|push|)), with hysteresis so a
  // relaxing hand is not read as a let-go: arm at 98 % (as before); once stuck / searching, keep it while >= 78 % and
  // within ~40 deg of the push; while playing, keep going while >= 53 % and within ~56 deg (20 % looser than the
  // former 98 % / 67 % / 45 deg).
  static constexpr double kArmRaw = 0.983, kHoldRaw = 0.78, kPlayRaw = 0.53;
  static constexpr double kHoldCos = 0.76, kPlayCos = 0.56;
  static constexpr int kWin = 50;  // 0.5 s
  enum State { TELEOP, PLAYING };

  AutoUnstick(PlannerIface *pc, char side) : pc_(pc), side_(side) {}
  char side() const { return side_; }

  State state() const { return state_; }
  double stuckTime() const { return timer_; }
  const std::string &status() const { return status_; }
  // the plan to draw (pending or playing; empty if none) and a counter that changes when it changes
  const std::vector<Vec7> &shownPlan() const { return state_ == PLAYING ? X_ : (have_plan_ ? plan_.X : empty_); }
  int version() const { return version_ * 1000 + (have_plan_ ? 1 : 0) + (state_ == PLAYING ? 2 : 0); }
  double progress() const { return X_.size() > 1 ? tau_ / (X_.size() - 1) : 0.0; }
  // SpaceMouse gain for the mapper (eased back in after a handback)
  double gain(double now) const { return now < gain_t0_ ? 0.0 : minJerk((now - gain_t0_) / ramp_s_); }
  void setRamp(double s) { ramp_s_ = std::max(0.05, s); }

  // Teleop tick (after the solver step). inp = shaped translation of this arm's mouse (world frame, |inp| <= 1,
  // precision scale NOT applied), p = achieved gripper position of this arm, q14 = (left 7, right 7), lift = lift joint.
  // Returns true when a plan must start playing this tick (then call startPlayback).
  bool tick(double now, const Eigen::Vector3d &inp, bool precision, const Eigen::Vector3d &p,
            const Eigen::Matrix<double, 14, 1> &q14, double lift) {
    hist_.push_back(p);
    if (hist_.size() > kWin + 1) hist_.pop_front();
    const double n = inp.norm(), raw = std::cbrt(n);
    const bool engaged = timer_ > 0 || req_id_ > 0 || blocked_;  // stuck timer running / searching / no-fix hold
    const bool maxed = !precision && raw >= (engaged ? kHoldRaw : kArmRaw);
    if (!maxed) blocked_ = false;
    const Eigen::Vector3d d = n > 1e-9 ? Eigen::Vector3d(inp / n) : Eigen::Vector3d::Zero();
    if (maxed && (!has_ref_ || d.dot(ref_) < (engaged ? kHoldCos : 0.95))) {
      ref_ = d;
      has_ref_ = true;
      clearPending();
    }
    const bool stuck =
        maxed && static_cast<int>(hist_.size()) > kWin && (p - hist_.front()).dot(d) / (kWin / kHz) < kVStuck;
    if (!stuck) {
      if (timer_ > 0 && req_id_ > 0) status_ = maxed ? "moving again: plan dropped" : "let go: search cancelled";
      else if (timer_ > 0) status_ = "armed";
      clearPending();
      timer_ = 0;
      if (!maxed) has_ref_ = false;
      return false;
    }
    if (blocked_) return false;
    timer_ += 1.0 / kHz;
    if (req_id_ == 0) status_ = "stuck: hold the push...";
    if (timer_ >= kSearch && req_id_ == 0 && pc_ && pc_->alive() && !pc_->ready()) status_ = "stuck: planner still starting";
    if (timer_ >= kSearch && req_id_ == 0 && pc_ && pc_->alive() && pc_->ready()) {
      req_id_ = pc_->request(side_, lift, q14, ref_);
      req_t_ = now;
      status_ = "stuck: searching";
      std::printf("[unstick %c] stuck 1.0 s pushing (%+.2f %+.2f %+.2f): search sent\n", side_, ref_.x(), ref_.y(), ref_.z());
    }
    if (req_id_ > 0 && !have_plan_ && pc_->take(req_id_, plan_)) {
      have_plan_ = true;
      std::printf("[unstick %c] plan %s in %.2f s (line %.1f cm, max tilt %.1f deg, %zu ticks)\n", side_, plan_.kind.c_str(),
                  now - req_t_, plan_.dist * 100, plan_.tilt_deg, plan_.X.size());
      if (plan_.X.size() < 2) {
        status_ = "no fix found (let go to re-arm)";
        blocked_ = true;
        clearPending();
        return false;
      }
      status_ = "stuck: plan ready (" + plan_.kind + ")";
    }
    return have_plan_ && timer_ >= kExec;
  }

  // q7 / q7_prev = this arm now and one tick ago
  void startPlayback(const Vec7 &q7, const Vec7 &q7_prev) {
    X_ = std::move(plan_.X);
    off_ = q7 - X_[0];
    voff_ = (q7 - q7_prev) - (X_[1] - X_[0]);
    tau_ = 0;
    u_ = 1;
    cancel_ = false;
    released_ = false;
    state_ = PLAYING;
    timer_ = 0;
    status_ = "AUTO: " + plan_.kind;
    std::printf("[unstick %c] executing %s (start offset %.3f rad)\n", side_, plan_.kind.c_str(), off_.cwiseAbs().maxCoeff());
    clearPending();
  }

  // Playback tick: returns this arm's command. Sets done=true on the last tick (then call handback).
  Vec7 play(const Eigen::Vector3d &inp, bool &done) {
    const double n = inp.norm();
    const bool same = std::cbrt(n) > kPlayRaw && inp.dot(ref_) / n > kPlayCos;
    if (!same && !cancel_) {
      cancel_ = true;
      status_ = "let go: cancelling";
      std::printf("[unstick %c] let go: cancel, stopping here\n", side_);
    }
    u_ = cancel_ ? std::max(0.0, u_ - 1.0 / (0.15 * kHz)) : 1.0;
    const double last = static_cast<double>(X_.size() - 1);
    tau_ = std::min(tau_ + minJerk(u_), last);
    const int i0 = static_cast<int>(tau_);
    const double a = tau_ - i0;
    Vec7 x = (i0 + 1 >= static_cast<int>(X_.size())) ? X_[i0] : Vec7((1 - a) * X_[i0] + a * X_[i0 + 1]);
    const double w = 1 - minJerk(tau_ / 50.0);
    x += (off_ + voff_ * tau_) * w;
    done = tau_ >= last || u_ <= 0.0;
    if (done) released_ = cancel_ && tau_ < last;
    return x;
  }

  void handback(double now) {
    state_ = TELEOP;
    gain_t0_ = now;
    timer_ = 0;
    has_ref_ = false;
    hist_.clear();
    status_ = released_ ? "cancelled (let go): holding here" : "sequence done, teleop";
    X_.clear();
    clearPending();
    blocked_ = false;
    ++version_;
    std::printf("[unstick %c] %s\n", side_, status_.c_str());
  }

  // stop a playing plan right now (mode switch, homing, rail...): hold where it is; call handback next
  void abort(const char *why) {
    if (state_ != PLAYING) return;
    released_ = true;
    std::printf("[unstick %c] aborted (%s)\n", side_, why);
  }

  // the other arm is playing a plan: this arm holds, detector reset (a stall must start over afterwards)
  void pause() {
    if (timer_ > 0 || req_id_ || have_plan_) status_ = "on hold (other arm auto)";
    timer_ = 0;
    has_ref_ = false;
    hist_.clear();
    clearPending();
  }

 private:
  void clearPending() {
    if (req_id_ || have_plan_) ++version_;
    req_id_ = 0;
    have_plan_ = false;
  }
  PlannerIface *pc_;
  char side_ = 'l';
  State state_ = TELEOP;
  std::deque<Eigen::Vector3d> hist_;
  Eigen::Vector3d ref_ = Eigen::Vector3d::Zero();
  bool has_ref_ = false, blocked_ = false, have_plan_ = false, released_ = false;
  double timer_ = 0, req_t_ = 0, gain_t0_ = -1e9, ramp_s_ = 2.0;
  int req_id_ = 0;
  UnstickPlan plan_;
  std::vector<Vec7> X_;
  Vec7 off_ = Vec7::Zero(), voff_ = Vec7::Zero();
  double tau_ = 0, u_ = 1;
  std::string status_ = "armed";
  bool cancel_ = false;
  int version_ = 0;
  std::vector<Vec7> empty_;
};

}  // namespace ffw_teleop
