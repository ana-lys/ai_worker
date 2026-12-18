// Native stall planner for the auto-unstick (see unstick_planner.hpp). A port of the python planner
// (scripts/unstick: recover.py / tilt_line.py / bg_plan.py / fast_time.py) onto the robot's own IK solver.

#include "unstick_planner.hpp"
#include "smtm_zones.hpp"
#include "teleop_solver_config.hpp"

#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numeric>
#include <atomic>
#include <cstdlib>
#include <random>
#include <sstream>

namespace ffw_unstick {

namespace {

using Clock = std::chrono::steady_clock;
double secSince(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

// The line: up to 15 cm along the push, in 5 mm steps; it ends where the arm cannot follow it safely (joint
// limits, collision clearance, off the line, joint jump).
constexpr double kLineMax = 0.15, kStep = 0.005;
constexpr double kHeldRoom = 0.03;  // m: the held male this far from every other part before a switch is tried here
constexpr double kScales[] = {1.0, 0.5, 0.25, 0.1, 0.05, 0.02, 0.0};  // orientation weights tried per waypoint

double angleOf(const Eigen::Matrix3d &R) {
  return std::acos(std::clamp((R.trace() - 1.0) / 2.0, -1.0, 1.0));
}

// Clamped cubic spline (zero end slopes) through 7-d points at increasing knots, with derivatives.
class Spline7 {
 public:
  Spline7(std::vector<double> x, const std::vector<Vec7> &y) : x_(std::move(x)), y_(y) {
    const int n = static_cast<int>(x_.size());
    M_.assign(n, Vec7::Zero());
    if (n < 2) return;
    std::vector<double> h(n - 1);
    for (int i = 0; i + 1 < n; ++i) h[i] = x_[i + 1] - x_[i];
    // tridiagonal system for the second derivatives (Thomas algorithm), clamped ends
    std::vector<double> a(n, 0), b(n, 0), c(n, 0);
    std::vector<Vec7> r(n, Vec7::Zero());
    b[0] = 2 * h[0];
    c[0] = h[0];
    r[0] = 6 * ((y_[1] - y_[0]) / h[0]);
    for (int i = 1; i + 1 < n; ++i) {
      a[i] = h[i - 1];
      b[i] = 2 * (h[i - 1] + h[i]);
      c[i] = h[i];
      r[i] = 6 * ((y_[i + 1] - y_[i]) / h[i] - (y_[i] - y_[i - 1]) / h[i - 1]);
    }
    a[n - 1] = h[n - 2];
    b[n - 1] = 2 * h[n - 2];
    r[n - 1] = -6 * ((y_[n - 1] - y_[n - 2]) / h[n - 2]);
    for (int i = 1; i < n; ++i) {
      const double w = a[i] / b[i - 1];
      b[i] -= w * c[i - 1];
      r[i] -= w * r[i - 1];
    }
    M_[n - 1] = r[n - 1] / b[n - 1];
    for (int i = n - 2; i >= 0; --i) M_[i] = (r[i] - c[i] * M_[i + 1]) / b[i];
  }
  // der = 0, 1, 2
  Vec7 operator()(double x, int der = 0) const {
    const int n = static_cast<int>(x_.size());
    if (n == 1) return der ? Vec7::Zero() : y_[0];
    x = std::clamp(x, x_.front(), x_.back());
    int j = static_cast<int>(std::upper_bound(x_.begin(), x_.end(), x) - x_.begin()) - 1;
    j = std::clamp(j, 0, n - 2);
    const double h = x_[j + 1] - x_[j], A = x_[j + 1] - x, B = x - x_[j];
    const Vec7 cA = y_[j] / h - M_[j] * h / 6, cB = y_[j + 1] / h - M_[j + 1] * h / 6;
    if (der == 0) return M_[j] * (A * A * A) / (6 * h) + M_[j + 1] * (B * B * B) / (6 * h) + cA * A + cB * B;
    if (der == 1) return -M_[j] * (A * A) / (2 * h) + M_[j + 1] * (B * B) / (2 * h) - cA + cB;
    return M_[j] * A / h + M_[j + 1] * B / h;
  }

 private:
  std::vector<double> x_;
  std::vector<Vec7> y_, M_;
};

std::vector<double> linspace(double a, double b, int n) {
  std::vector<double> v(n);
  for (int i = 0; i < n; ++i) v[i] = n == 1 ? a : a + (b - a) * i / (n - 1);
  return v;
}

// np.interp
double interp(double x, const std::vector<double> &xp, const std::vector<double> &fp) {
  if (x <= xp.front()) return fp.front();
  if (x >= xp.back()) return fp.back();
  const size_t j = std::upper_bound(xp.begin(), xp.end(), x) - xp.begin() - 1;
  const double u = (x - xp[j]) / (xp[j + 1] - xp[j]);
  return fp[j] + u * (fp[j + 1] - fp[j]);
}

// scipy.ndimage.gaussian_filter1d(mode="nearest", truncate=4)
std::vector<double> gaussian1d(const std::vector<double> &v, double sigma) {
  const int R = static_cast<int>(4 * sigma + 0.5), n = static_cast<int>(v.size());
  std::vector<double> w(2 * R + 1);
  double sum = 0;
  for (int k = -R; k <= R; ++k) sum += w[k + R] = std::exp(-0.5 * (k / sigma) * (k / sigma));
  for (auto &x : w) x /= sum;
  std::vector<double> out(n, 0.0);
  for (int i = 0; i < n; ++i)
    for (int k = -R; k <= R; ++k) out[i] += w[k + R] * v[std::clamp(i + k, 0, n - 1)];
  return out;
}

// Smooth near-time-optimal timing of the spline q(s), s in [0,1]: TOPP forward/backward pass under per-joint
// |qd| <= V, |qdd| <= A (+ an optional sdot ceiling per grid point), Gaussian-smoothed s(t), time stretched until
// the limits hold. Returns s at 100 Hz.
std::vector<double> smoothTopp(const Spline7 &sp, double V, double A, const std::vector<double> &cap, double hz = 100,
                               double sigma = 0.12, int N = 4000) {
  const std::vector<double> s = linspace(0, 1, N);
  const double ds = s[1] - s[0];
  std::vector<Vec7> q1(N), q2(N);
  for (int i = 0; i < N; ++i) {
    q1[i] = sp(s[i], 1);
    q2[i] = sp(s[i], 2);
  }
  std::vector<double> x(N);
  for (int i = 0; i < N; ++i) {
    double vl = V / std::max(q1[i].cwiseAbs().maxCoeff(), 1e-9);
    if (!cap.empty()) vl = std::min(vl, cap[i]);
    vl = std::min(vl, 1e9);
    x[i] = vl * vl;  // sdot^2
  }
  auto amax = [&](int i, double xi, int sign) {
    double lo = -std::numeric_limits<double>::infinity(), hi = std::numeric_limits<double>::infinity();
    for (int j = 0; j < 7; ++j) {
      const double a = q1[i][j], b = q2[i][j] * xi;
      if (std::abs(a) < 1e-9) continue;
      double l = (-A - b) / a, h = (A - b) / a;
      if (l > h) std::swap(l, h);
      lo = std::max(lo, l);
      hi = std::min(hi, h);
    }
    return sign > 0 ? hi : lo;
  };
  std::vector<double> F(N), Bk(N);
  F[0] = 0;
  for (int i = 0; i + 1 < N; ++i) F[i + 1] = std::min(x[i + 1], std::max(0.0, F[i] + 2 * ds * amax(i, F[i], +1)));
  Bk[N - 1] = 0;
  for (int i = N - 1; i > 0; --i) Bk[i - 1] = std::min(x[i - 1], std::max(0.0, Bk[i] - 2 * ds * amax(i, Bk[i], -1)));
  std::vector<double> sd(N), t(N, 0.0);
  for (int i = 0; i < N; ++i) sd[i] = std::max(std::sqrt(std::min(F[i], Bk[i])), 1e-4);
  for (int i = 1; i < N; ++i) t[i] = t[i - 1] + 2 * ds / (sd[i] + sd[i - 1]);

  std::vector<double> su;
  const int pad = static_cast<int>(4 * sigma * hz);
  for (int k = 0; k < 100; ++k) {
    const double stretch = 1.0 + 0.02 * k;
    std::vector<double> ts(N);
    for (int i = 0; i < N; ++i) ts[i] = t[i] * stretch;
    std::vector<double> u(pad, 0.0);
    for (double tt = 0; tt <= t.back() * stretch + 1e-9; tt += 1.0 / hz) u.push_back(interp(tt, ts, s));
    u.insert(u.end(), pad, 1.0);
    su = gaussian1d(u, sigma * hz);
    for (auto &v : su) v = std::clamp(v, 0.0, 1.0);
    double vmax = 0, amx = 0;
    Vec7 prev = sp(su[0]), pv = Vec7::Zero();
    for (size_t i = 1; i < su.size(); ++i) {
      const Vec7 q = sp(su[i]), v = (q - prev) * hz;
      vmax = std::max(vmax, v.cwiseAbs().maxCoeff());
      if (i > 1) amx = std::max(amx, ((v - pv) * hz).cwiseAbs().maxCoeff());
      prev = q;
      pv = v;
    }
    if (vmax <= V && amx <= A) break;
  }
  // trim the still padding
  int first = -1, last = -1;
  for (size_t i = 0; i + 1 < su.size(); ++i)
    if (std::abs(su[i + 1] - su[i]) > 1e-7) {
      if (first < 0) first = static_cast<int>(i);
      last = static_cast<int>(i);
    }
  if (first < 0) return su;
  return std::vector<double>(su.begin() + std::max(0, first - 1), su.begin() + std::min<int>(su.size(), last + 2));
}

}  // namespace

// ───────────────────────── per-thread context ─────────────────────────

class Ctx {
 public:
  Ctx(const mjModel *src, const ffw_ik::CollisionCostConfig &col) : col_(col) {
    m_ = mj_copyModel(nullptr, src);
    d_ = mj_makeData(m_);
    gd_ = mj_makeData(m_);
    kd_ = mj_makeData(m_);
    solver_ = std::make_unique<ffw_ik::IKSolver>(m_);
    goal_solver_ = std::make_unique<ffw_ik::IKSolver>(m_);
    cfg_ = ffw_ik::teleopSolverConfig();
    cfg_.frozen_joints = {"head", "lift_joint"};
    cfg_.debug_prints = false;
    for (int i = 0; i < 14; ++i) {
      const std::string n = std::string("arm_") + (i < 7 ? "l" : "r") + "_joint" + std::to_string(i % 7 + 1);
      const int j = mj_name2id(m_, mjOBJ_JOINT, n.c_str());
      adr_[i] = m_->jnt_qposadr[j];
      dof_[i] = m_->jnt_dofadr[j];
      lo_[i] = m_->jnt_range[2 * j];
      hi_[i] = m_->jnt_range[2 * j + 1];
    }
    site_[0] = mj_name2id(m_, mjOBJ_SITE, "left_gripper_site");
    site_[1] = mj_name2id(m_, mjOBJ_SITE, "right_gripper_site");
    const int lj = mj_name2id(m_, mjOBJ_JOINT, "lift_joint");
    lift_adr_ = lj >= 0 ? m_->jnt_qposadr[lj] : -1;
    for (const char *n : {"lift_joint", "head_joint1", "head_joint2"}) {
      const int j = mj_name2id(m_, mjOBJ_JOINT, n);
      if (j >= 0) pinned_.push_back(m_->jnt_qposadr[j]);
    }
    jp_.resize(3 * m_->nv);
    jr_.resize(3 * m_->nv);
    // Parts collision copy (fold planner): the live females + latches (mocap mesh geoms, visual only in the IK model)
    // collide with every robot geom that has a contype; robot-robot and part-part contacts are off here (the robot's
    // own clearance comes from the IK model as before).
    mp_ = mj_copyModel(nullptr, src);
    pd_ = mj_makeData(mp_);
    is_part_.assign(mp_->ngeom, false);
    is_held_.assign(mp_->ngeom, false);
    zg_m_ = smtm_zones::zoneGeoms(m_);
    zg_p_ = smtm_zones::zoneGeoms(mp_);
    part_fem_.assign(mp_->ngeom, -1);
    for (int g = 0; g < mp_->ngeom; ++g) {
      const char *bn = mj_id2name(mp_, mjOBJ_BODY, mp_->geom_bodyid[g]);
      const std::string b = bn ? bn : "";
      int fi = -1;
      if (b.rfind("live_F", 0) == 0 && mp_->geom_type[g] == mjGEOM_MESH) {
        const size_t us = b.find('_', 6);
        if (us != std::string::npos) fi = std::atoi(b.substr(6, us - 6).c_str()) - 1;
      }
      if (fi >= 0) {
        is_part_[g] = true;
        part_fem_[g] = fi;
        mp_->geom_contype[g] = 0;
        mp_->geom_conaffinity[g] = kPartAffinity;
        mp_->geom_margin[g] = 0.05;  // contacts reported within 5 cm
        mp_->geom_gap[g] = 0;
        n_part_geoms_++;
      } else if (b == "live_male" && mp_->geom_type[g] == mjGEOM_MESH) {
        // the male in the hand, placed at site(q) * held per check. It and the parts are all jointless mocap
        // bodies (welded to the world for MuJoCo), so mj_collision never pairs them: partsClearance measures
        // them with mj_geomDistance instead.
        is_held_[g] = true;
        const char *gn = mj_id2name(mp_, mjOBJ_GEOM, g);
        const std::string gs = gn ? gn : "";
        // the housing (horn + brace) bounds the male; the pins are inside it
        if (gs.find("horn") != std::string::npos || gs.find("brace") != std::string::npos) held_geoms_.push_back(g);
        mp_->geom_contype[g] = 0;
        mp_->geom_conaffinity[g] = 0;
        const int mid = mp_->body_mocapid[mp_->geom_bodyid[g]];
        if (mid >= 0) held_mocap_ = mid;
      } else {
        mp_->geom_conaffinity[g] = 0;
      }
    }
    // live_male body frame = part frame * R(cad_to_part) (the mesh geoms keep the CAD axes; generate_smtm_parts.py)
    const int cq = mj_name2id(mp_, mjOBJ_NUMERIC, "smtm_live_cad_to_part_quat");
    if (cq >= 0 && mp_->numeric_size[cq] >= 4) {
      const double *v = mp_->numeric_data + mp_->numeric_adr[cq];
      held_cad_ = Eigen::Quaterniond(v[0], v[1], v[2], v[3]).normalized().toRotationMatrix();
    }
    hand_body_.assign(mp_->nbody, false);
    for (const char *ln : {"arm_l_link7", "arm_r_link7"}) {
      const int l7 = mj_name2id(mp_, mjOBJ_BODY, ln);
      if (l7 < 0) continue;
      for (int b = 1; b < mp_->nbody; ++b)
        for (int x = b; x > 0; x = mp_->body_parentid[x])
          if (x == l7) {
            hand_body_[b] = true;
            break;
          }
    }
  }
  ~Ctx() {
    solver_.reset();
    goal_solver_.reset();
    mj_deleteData(d_);
    mj_deleteData(gd_);
    mj_deleteData(kd_);
    mj_deleteData(pd_);
    mj_deleteModel(mp_);
    mj_deleteModel(m_);
  }

  // live part poses + the target female (not an obstacle) for the next parts checks
  void setParts(const std::vector<double> &mpos, const std::vector<double> &mquat, int exclude_female) {
    mpos_ = mpos;
    mquat_ = mquat;
    for (int g = 0; g < mp_->ngeom; ++g)
      if (is_part_[g]) mp_->geom_conaffinity[g] = part_fem_[g] == exclude_female ? 0 : kPartAffinity;
  }
  void setUseParts(bool on) { use_parts_ = on; }
  // the male in the hand (part-frame pose in the arm's gripper-site frame); off = parked, not checked
  void setHeld(bool on, const Eigen::Isometry3d &held) {
    held_on_ = on && held_mocap_ >= 0;
    held_ = held;
  }
  bool heldChecked() const { return held_on_; }
  // keep-out zones: the arm keeps its collision margin from them (IK model, like a wall); the male is measured too
  void setZones(const std::vector<double> &boxes) {
    smtm_zones::applyZones(m_, zg_m_, boxes);
    smtm_zones::applyZones(mp_, zg_p_, boxes);
    n_zones_ = static_cast<int>(boxes.size() / 6);
  }
  int nPartGeoms() const { return n_part_geoms_; }

  // smallest (distance - kPartDsafe) between robot geoms and the live parts at q; hand = include the gripper side
  // (link7 and everything below it); 0.30 when nothing is near
  double partsClearance(const Vec14 &q, bool hand) {
    if (!n_part_geoms_ || mpos_.size() != static_cast<size_t>(3 * mp_->nmocap)) return 0.30;
    std::copy(base_.begin(), base_.end(), pd_->qpos);
    for (int i = 0; i < 14; ++i) pd_->qpos[adr_[i]] = q[i];
    std::copy(mpos_.begin(), mpos_.end(), pd_->mocap_pos);
    std::copy(mquat_.begin(), mquat_.end(), pd_->mocap_quat);
    mj_kinematics(mp_, pd_);
    if (held_mocap_ >= 0) {
      double *hp = pd_->mocap_pos + 3 * held_mocap_, *hq = pd_->mocap_quat + 4 * held_mocap_;
      if (held_on_ && site_[arm_] >= 0) {
        Eigen::Isometry3d M = sitePose(pd_, site_[arm_]) * held_;
        M.linear() = M.linear() * held_cad_;
        const Eigen::Quaterniond qm(M.linear());
        for (int k = 0; k < 3; ++k) hp[k] = M.translation()[k];
        hq[0] = qm.w(), hq[1] = qm.x(), hq[2] = qm.y(), hq[3] = qm.z();
      } else {
        hp[0] = hp[1] = 0;
        hp[2] = -10;
        hq[0] = 1;
        hq[1] = hq[2] = hq[3] = 0;
      }
      mj_kinematics(mp_, pd_);
    }
    mj_comPos(mp_, pd_);
    mj_collision(mp_, pd_);
    double best = 0.30;
    for (int i = 0; i < pd_->ncon; ++i) {
      const mjContact &c = pd_->contact[i];
      const bool p1 = is_part_[c.geom1], p2 = is_part_[c.geom2];
      if (p1 == p2) continue;
      const int rg = p1 ? c.geom2 : c.geom1;
      if (!hand && (hand_body_[mp_->geom_bodyid[rg]] || is_held_[rg])) continue;
      best = std::min(best, static_cast<double>(c.dist) - kPartDsafe);
    }
    if (held_on_ && hand) best = std::min(best, heldDist() - kPartDsafe);
    return best;
  }

  // the held male to the nearest obstacle part (m, up to 5 cm) at the pose partsClearance last placed it
  double heldDist() const {
    constexpr double kMax = 0.05;  // same reach as the parts' contact margin
    double best = kMax;
    for (int hg : held_geoms_)
      for (int pg = 0; pg < mp_->ngeom; ++pg) {
        if (!is_part_[pg] || !mp_->geom_conaffinity[pg]) continue;  // the target female is not an obstacle
        const double cd = Eigen::Vector3d(pd_->geom_xpos[3 * hg] - pd_->geom_xpos[3 * pg],
                                          pd_->geom_xpos[3 * hg + 1] - pd_->geom_xpos[3 * pg + 1],
                                          pd_->geom_xpos[3 * hg + 2] - pd_->geom_xpos[3 * pg + 2]).norm();
        if (cd - mp_->geom_rbound[hg] - mp_->geom_rbound[pg] > kMax) continue;
        best = std::min(best, static_cast<double>(mj_geomDistance(mp_, pd_, hg, pg, kMax, nullptr)));
      }
    for (int hg : held_geoms_)
      for (int k = 0; k < n_zones_ && k < static_cast<int>(zg_p_.size()); ++k)
        best = std::min(best, static_cast<double>(mj_geomDistance(mp_, pd_, hg, zg_p_[k], kMax, nullptr)));
    return best;
  }
  // the held male's distance to the parts with the arm at q (5 cm = nothing near; 1 when no male is held)
  double heldDistAt(const Vec14 &q) {
    if (!held_on_) return 1.0;
    partsClearance(q, false);  // places the parts and the male
    return heldDist();
  }

  void armIntoQpos(int arm, const std::vector<double> &q7, std::vector<double> &qpos) const {
    for (int i = 0; i < 7; ++i) qpos[adr_[7 * arm + i]] = q7[i];
  }
  Vec14 q14FromQpos(const std::vector<double> &qpos) const {
    Vec14 q;
    for (int i = 0; i < 14; ++i) q[i] = qpos[adr_[i]];
    return q;
  }
  double liftFromQpos(const std::vector<double> &qpos) const { return lift_adr_ >= 0 ? qpos[lift_adr_] : 0.0; }

  // base qpos of a request: its full qpos with the lift and arms of the request; this arm = rq.arm
  void setBaseFromRequest(const std::vector<double> &qpos, const Request &rq) {
    base_ = qpos;
    if (lift_adr_ >= 0) base_[lift_adr_] = rq.lift;
    for (int i = 0; i < 14; ++i) base_[adr_[i]] = rq.q14[i];
    arm_ = rq.arm;
  }
  int arm() const { return arm_; }
  double lo(int j) const { return lo_[7 * arm_ + j]; }
  double hi(int j) const { return hi_[7 * arm_ + j]; }

  // q14 in canonical (left, right) order
  Vec14 q14Of(const mjData *d) const {
    Vec14 q;
    for (int i = 0; i < 14; ++i) q[i] = d->qpos[adr_[i]];
    return q;
  }
  void put(mjData *d, const Vec14 &q) const {
    std::copy(base_.begin(), base_.end(), d->qpos);
    for (int i = 0; i < 14; ++i) d->qpos[adr_[i]] = q[i];
  }
  Vec7 mine(const Vec14 &q) const { return q.segment<7>(7 * arm_); }
  Vec14 with(const Vec14 &q, const Vec7 &mine) const {
    Vec14 r = q;
    r.segment<7>(7 * arm_) = mine;
    return r;
  }

  // gripper poses (this arm, other arm)
  void fk(const Vec14 &q, Eigen::Isometry3d &me, Eigen::Isometry3d &other) {
    put(kd_, q);
    mj_kinematics(m_, kd_);
    me = sitePose(kd_, site_[arm_]);
    other = sitePose(kd_, site_[1 - arm_]);
  }

  // min clearance (dist - d_safe) over all pairs at q
  double clearance(const Vec14 &q) {
    put(kd_, q);
    mj_fwdPosition(m_, kd_);
    ffw_ik::ContactResult cr;
    solver_->computeContacts(kd_, 1, cr, &col_);
    const double rc = cr.closest.empty() ? 0.30 - col_.collision_margin : cr.closest.front().clearance();
    return use_parts_ ? std::min(rc, partsClearance(q, true)) : rc;
  }

  // goal(): from seed, solveStep toward (this arm T, R0 | other arm held) with orientation weight x s until it stops
  // moving (<= 400 steps). Returns q; pe = position error (m), ae = orientation error (deg), c = clearance.
  Vec14 goal(const Vec14 &seed, const Eigen::Vector3d &T, const Eigen::Matrix3d &R0, const Eigen::Isometry3d &other,
             double s, double &pe, double &ae, double &c, double tol = -1) {
    put(d_, seed);
    mj_fwdPosition(m_, d_);
    eh_.clear();
    dh_.clear();
    Eigen::Isometry3d tgt = Eigen::Isometry3d::Identity();
    tgt.translation() = T;
    tgt.linear() = R0;
    ffw_ik::SolverConfig cfg = cfg_;
    cfg.ori_weight *= s;
    cfg.dynamic_ori_far_discount = 1.0;
    if (tol > 0) cfg.tolerance = tol;
    const Eigen::Isometry3d &tl = arm_ == 0 ? tgt : other, &tr = arm_ == 0 ? other : tgt;
    Vec14 last = seed, q = seed;
    for (int it = 0; it < 400; ++it) {
      solver_->solveStep(d_, tl, tr, cfg, col_, eh_, dh_);
      for (int a : pinned_) d_->qpos[a] = base_[a];
      mj_kinematics(m_, d_);
      q = q14Of(d_);
      if ((q - last).cwiseAbs().maxCoeff() < 1e-6) break;
      last = q;
    }
    const Eigen::Isometry3d a = sitePose(d_, site_[arm_]);
    pe = (a.translation() - T).norm();
    ae = angleOf(a.linear().transpose() * R0) * 180.0 / M_PI;
    c = clearance(q);
    return q;
  }

  // raw solve() from a seed toward both gripper poses (teleop config, 300 steps): another IK fold
  Vec14 solveGoal(const Vec14 &seed, const Eigen::Isometry3d &me, const Eigen::Isometry3d &other, double &pe,
                  double &re) {
    put(gd_, seed);
    mj_fwdPosition(m_, gd_);
    ffw_ik::SolverConfig cfg = ffw_ik::teleopSolverConfig();
    cfg.frozen_joints = {"head", "lift_joint"};
    cfg.max_steps = 300;
    cfg.debug_prints = false;
    const Eigen::Isometry3d &tl = arm_ == 0 ? me : other, &tr = arm_ == 0 ? other : me;
    goal_solver_->solve(gd_, tl, tr, cfg, col_);
    for (int a : pinned_) gd_->qpos[a] = base_[a];
    mj_fwdPosition(m_, gd_);
    const Eigen::Isometry3d a = sitePose(gd_, site_[arm_]);
    pe = (a.translation() - me.translation()).norm();
    re = angleOf(a.linear().transpose() * me.linear());
    return q14Of(gd_);
  }

  // gripper pose (this arm) and its jacobian columns for this arm's joints, other arm = qother
  void siteJac(const Vec7 &q, const Vec7 &qother, Eigen::Vector3d &p, Eigen::Matrix3d &R,
               Eigen::Matrix<double, 3, 7> &Jp, Eigen::Matrix<double, 3, 7> &Jr) {
    std::copy(base_.begin(), base_.end(), kd_->qpos);
    for (int i = 0; i < 7; ++i) {
      kd_->qpos[adr_[7 * arm_ + i]] = q[i];
      kd_->qpos[adr_[7 * (1 - arm_) + i]] = qother[i];
    }
    mj_kinematics(m_, kd_);
    mj_comPos(m_, kd_);
    mj_jacSite(m_, kd_, jp_.data(), jr_.data(), site_[arm_]);
    const Eigen::Isometry3d a = sitePose(kd_, site_[arm_]);
    p = a.translation();
    R = a.linear();
    for (int i = 0; i < 7; ++i) {
      const int dof = dof_[7 * arm_ + i];
      for (int r = 0; r < 3; ++r) {
        Jp(r, i) = jp_[r * m_->nv + dof];
        Jr(r, i) = jr_[r * m_->nv + dof];
      }
    }
  }

 private:
  static Eigen::Isometry3d sitePose(const mjData *d, int id) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(d->site_xpos[3 * id], d->site_xpos[3 * id + 1], d->site_xpos[3 * id + 2]);
    T.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(d->site_xmat + 9 * id);
    return T;
  }

  static constexpr int kPartAffinity = 0xFFFF;  // parts collide with any robot contype bit
  static constexpr double kPartDsafe = 0.010;   // m: arm links keep 1 cm from the parts
  mjModel *mp_ = nullptr;
  mjData *pd_ = nullptr;
  std::vector<bool> is_part_, hand_body_, is_held_;
  std::vector<int> held_geoms_, zg_m_, zg_p_;
  int n_zones_ = 0;
  int held_mocap_ = -1;
  bool held_on_ = false;
  Eigen::Isometry3d held_ = Eigen::Isometry3d::Identity();
  Eigen::Matrix3d held_cad_ = Eigen::Matrix3d::Identity();
  std::vector<int> part_fem_;
  std::vector<double> mpos_, mquat_;
  int n_part_geoms_ = 0;
  bool use_parts_ = false;
  mjModel *m_ = nullptr;
  mjData *d_ = nullptr, *gd_ = nullptr, *kd_ = nullptr;
  std::unique_ptr<ffw_ik::IKSolver> solver_, goal_solver_;
  ffw_ik::SolverConfig cfg_;
  ffw_ik::CollisionCostConfig col_;
  std::deque<double> eh_, dh_;
  int adr_[14], dof_[14], site_[2] = {-1, -1}, arm_ = 0, lift_adr_ = -1;
  double lo_[14], hi_[14];
  std::vector<int> pinned_;
  std::vector<double> base_, jp_, jr_;
};

namespace {

struct LineRes {
  std::vector<Vec7> up;  // this arm's joints every 5 mm
  double reach = 0, tilt = 0;
};

// The line move with orientation as a soft goal: at each 5 mm waypoint the LARGEST orientation weight that keeps
// the gripper on the line (pos err < 3 mm, no collision, no joint jump). Anchored at start's own gripper pose.
LineRes tiltLine(Ctx &c, const Vec14 &start, const Eigen::Vector3d &dv, double dist) {
  Eigen::Isometry3d me, other;
  c.fk(start, me, other);
  const double cmin = std::min(-5e-3, c.clearance(start) - 1e-3);
  LineRes r;
  Vec14 cur = start;
  r.up.push_back(c.mine(start));
  const int K = static_cast<int>(std::round(dist / kStep));
  for (int k = 1; k <= K; ++k) {
    const Eigen::Vector3d T = me.translation() + dv * kStep * k;
    bool ok = false;
    Vec14 q;
    double pe = 0, ae = 0, cl = 0;
    for (double s : kScales) {
      q = c.goal(cur, T, me.linear(), other, s, pe, ae, cl);
      if (pe < 3e-3 && cl >= cmin && (c.mine(q) - c.mine(cur)).cwiseAbs().maxCoeff() < 0.3) {
        ok = true;
        break;
      }
    }
    if (!ok) {
      r.reach = (k - 1) * kStep;
      return r;
    }
    cur = c.with(start, c.mine(q));
    r.up.push_back(c.mine(q));
    r.tilt = std::max(r.tilt, ae);
  }
  r.reach = dist;
  return r;
}

// Other IK folds holding the same gripper poses, from random seeds idx (seeded 1000 + i)
std::vector<Vec7> sampleFolds(Ctx &c, const Vec14 &q14, const std::vector<int> &idx, double cmin) {
  Eigen::Isometry3d me, other;
  c.fk(q14, me, other);
  std::vector<Vec7> out;
  for (int i : idx) {
    std::mt19937_64 rng(1000 + i);
    Vec7 seed;
    for (int j = 0; j < 7; ++j) seed[j] = std::uniform_real_distribution<double>(c.lo(j) + 0.05, c.hi(j) - 0.05)(rng);
    double pe = 0, re = 0;
    const Vec14 g = c.solveGoal(c.with(q14, seed), me, other, pe, re);
    if (pe < 3e-3 && re < 0.01 && c.clearance(g) >= cmin && (c.mine(g) - c.mine(q14)).cwiseAbs().maxCoeff() > 0.3)
      out.push_back(c.mine(g));
  }
  return out;
}

// Other IK folds by a SWEEP over the arm's redundancy (the 1-D self-motion of a 7-joint arm): pin joint k at a value,
// solve the other 6 for the exact gripper pose (damped least squares, projected onto the joint limits) from a few
// starts.  Every pinned value of every swept joint lands on whatever fold passes through it, so folds the random
// seeds miss (narrow, far from the current one) are found.  Tasks are (joint, slice range) chunks for the pool.
std::vector<Vec7> sweepFolds(Ctx &c, const Vec14 &q14, int k, int i0, int i1, int nslice, double cmin) {
  Eigen::Isometry3d P0, other;
  c.fk(q14, P0, other);
  const Vec7 qo = q14.segment<7>(7 * (1 - c.arm())), qme = c.mine(q14);
  std::vector<Vec7> out;
  std::mt19937_64 rng(7919 * k + i0);
  for (int i = i0; i < i1; ++i) {
    const double v = c.lo(k) + 1e-3 + (c.hi(k) - c.lo(k) - 2e-3) * (i + 0.5) / nslice;
    for (int s = 0; s < 3; ++s) {
      Vec7 q;
      for (int j = 0; j < 7; ++j)
        q[j] = s == 0 ? std::clamp(qme[j], c.lo(j), c.hi(j))
                      : std::uniform_real_distribution<double>(c.lo(j), c.hi(j))(rng);
      q[k] = v;
      bool ok = false;
      for (int it = 0; it < 60; ++it) {
        Eigen::Vector3d p;
        Eigen::Matrix3d R;
        Eigen::Matrix<double, 3, 7> Jp, Jr;
        c.siteJac(q, qo, p, R, Jp, Jr);
        Eigen::Matrix<double, 6, 1> e;
        e.head<3>() = P0.translation() - p;
        const Eigen::AngleAxisd aa(P0.linear() * R.transpose());
        e.tail<3>() = aa.axis() * aa.angle();
        if (e.head<3>().norm() < 2e-4 && e.tail<3>().norm() < 2e-3) {
          ok = true;
          break;
        }
        Eigen::Matrix<double, 6, 7> J;
        J.topRows<3>() = Jp;
        J.bottomRows<3>() = Jr * 0.1;   // 1 rad ~ 10 cm
        e.tail<3>() *= 0.1;
        J.col(k).setZero();
        const Eigen::Matrix<double, 6, 6> A = J * J.transpose() + 1e-5 * Eigen::Matrix<double, 6, 6>::Identity();
        Vec7 dq = J.transpose() * A.ldlt().solve(e);
        const double n = dq.cwiseAbs().maxCoeff();
        if (n > 0.3) dq *= 0.3 / n;
        q += dq;
        for (int j = 0; j < 7; ++j) q[j] = std::clamp(q[j], c.lo(j), c.hi(j));
      }
      if (!ok) continue;
      if ((q - qme).cwiseAbs().maxCoeff() <= 0.3) break;   // the current fold itself
      if (c.clearance(c.with(q14, q)) < cmin) continue;
      out.push_back(q);
      break;
    }
  }
  return out;
}

// Elbow swivel: walk this arm's 1-D null space (6-D gripper task, 7 joints) from q14 in direction sgn, holding the
// gripper pose (Newton correction each step), up to n steps of h rad (joint-space norm).  Stops at a joint limit, a
// robot clearance below cmin or a live part within 1 cm of an arm link.  path[0] = start.
std::vector<Vec7> swivelWalk(Ctx &c, const Vec14 &q14, int sgn, double h, int n, double cmin) {
  Eigen::Isometry3d P0, other;
  c.fk(q14, P0, other);
  const Vec7 qo = q14.segment<7>(7 * (1 - c.arm()));
  Vec7 q = c.mine(q14), prev_dir = Vec7::Zero();
  std::vector<Vec7> path{q};
  for (int k = 0; k < n; ++k) {
    Eigen::Vector3d p;
    Eigen::Matrix3d R;
    Eigen::Matrix<double, 3, 7> Jp, Jr;
    c.siteJac(q, qo, p, R, Jp, Jr);
    Eigen::Matrix<double, 6, 7> J;
    J << Jp, Jr;
    Eigen::JacobiSVD<Eigen::Matrix<double, 6, 7>> svd(J, Eigen::ComputeFullV);
    Vec7 nd = svd.matrixV().col(6);
    if (k == 0) nd *= sgn * (nd[2] >= 0 ? 1.0 : -1.0);  // a fixed sign convention per direction (joint 3 = upper arm roll)
    else if (nd.dot(prev_dir) < 0) nd = -nd;
    prev_dir = nd;
    Vec7 qn = q + h * nd;
    for (int it = 0; it < 4; ++it) {  // back onto the gripper pose
      c.siteJac(qn, qo, p, R, Jp, Jr);
      J << Jp, Jr;
      Eigen::Matrix<double, 6, 1> e;
      e.head<3>() = P0.translation() - p;
      const Eigen::AngleAxisd aa(P0.linear() * R.transpose());
      e.tail<3>() = aa.axis() * aa.angle();
      if (e.head<3>().norm() < 1e-5 && e.tail<3>().norm() < 1e-4) break;
      const Eigen::Matrix<double, 6, 6> JJt = J * J.transpose() + 1e-6 * Eigen::Matrix<double, 6, 6>::Identity();
      qn += J.transpose() * JJt.ldlt().solve(e);
    }
    bool lim = false;  // only a joint moving further INTO its limit stops the walk (it may start on one)
    for (int j = 0; j < 7; ++j)
      lim = lim || (qn[j] < c.lo(j) + 0.005 && qn[j] < q[j]) || (qn[j] > c.hi(j) - 0.005 && qn[j] > q[j]);
    if (lim) break;
    for (int j = 0; j < 7; ++j) qn[j] = std::clamp(qn[j], c.lo(j), c.hi(j));
    const Vec14 q14n = c.with(q14, qn);
    if (c.clearance(q14n) < cmin || c.partsClearance(q14n, false) < 0) break;
    q = qn;
    path.push_back(q);
  }
  return path;
}

// One smooth detour q0 -> e in joint space (N inner control points) that keeps the gripper near its start pose:
// sum (|dp| + RM * angle)^4 + smoothness; optional collision penalty (clearance below cmin + BUF). Projected L-BFGS
// with box bounds; stops at the deadline with the current iterate.
std::vector<Vec7> detour(Ctx &c, const Vec7 &q0, const Vec7 &e, const Vec7 &qo, const Eigen::Isometry3d &P0,
                         double cmin, Clock::time_point deadline, const std::vector<Vec7> *x0 = nullptr,
                         bool use_col = false) {
  constexpr int N = 40;
  constexpr double W = 30.0, RM = 0.10, BUF = 0.01, WC = 1e3;
  const int n = 7 * N;
  const double tgt = cmin + BUF;
  Eigen::VectorXd lo(n), hi(n), x(n);
  for (int i = 0; i < N; ++i)
    for (int j = 0; j < 7; ++j) {
      lo[7 * i + j] = std::min(c.lo(j) + 1e-3, std::min(q0[j], e[j]));
      hi[7 * i + j] = std::max(c.hi(j) - 1e-3, std::max(q0[j], e[j]));
      x[7 * i + j] = x0 ? (*x0)[i + 1][j] : q0[j] + (e[j] - q0[j]) * (i + 1) / (N + 1);
    }
  const Vec14 base14 = [&] {
    Vec14 q = Vec14::Zero();
    q.segment<7>(7 * (1 - c.arm())) = qo;
    return q;
  }();
  auto col = [&](const Vec7 &q, double &val, Vec7 &g) {
    const double cl = c.clearance(c.with(base14, q));
    val = 0;
    g.setZero();
    if (cl >= tgt) return;
    Vec7 gc;
    for (int j = 0; j < 7; ++j) {
      Vec7 qq = q;
      qq[j] += 1e-4;
      gc[j] = (c.clearance(c.with(base14, qq)) - cl) / 1e-4;
    }
    val = WC * (tgt - cl) * (tgt - cl);
    g = -2 * WC * (tgt - cl) * gc;
  };
  auto fg = [&](const Eigen::VectorXd &xv, Eigen::VectorXd &g) {
    std::vector<Vec7> Q(N + 2);
    Q[0] = q0;
    Q[N + 1] = e;
    for (int i = 0; i < N; ++i) Q[i + 1] = xv.segment<7>(7 * i);
    g.setZero(n);
    double val = 0;
    for (int i = 0; i < N; ++i) {
      Eigen::Vector3d p;
      Eigen::Matrix3d R;
      Eigen::Matrix<double, 3, 7> Jp, Jr;
      c.siteJac(Q[i + 1], qo, p, R, Jp, Jr);
      const Eigen::Vector3d dx = p - P0.translation();
      const double pn = dx.norm();
      const Eigen::Matrix3d E = R * P0.linear().transpose();
      const double r = angleOf(E);
      const Eigen::Vector3d w(E(2, 1) - E(1, 2), E(0, 2) - E(2, 0), E(1, 0) - E(0, 1));
      Vec7 gp = (dx / std::max(pn, 1e-9)).transpose() * Jp;
      Vec7 gr = r > 1e-6 ? Vec7((w / std::max(w.norm(), 1e-12)).transpose() * Jr) : Vec7::Zero();
      const double u = pn + RM * r;
      val += u * u * u * u;
      g.segment<7>(7 * i) += 4 * u * u * u * (gp + RM * gr);
      if (use_col) {
        double cv;
        Vec7 cg;
        col(Q[i + 1], cv, cg);  // control point
        val += cv;
        g.segment<7>(7 * i) += cg;
        col(0.5 * (Q[i + 1] + Q[i + 2]), cv, cg);  // midpoint to the next one
        val += cv;
        g.segment<7>(7 * i) += 0.5 * cg;
        if (i + 1 < N) g.segment<7>(7 * (i + 1)) += 0.5 * cg;
      }
    }
    const double ka = W * 1e-3 * N, kv = 1e-5;
    std::vector<Vec7> GA(N + 2, Vec7::Zero()), GV(N + 2, Vec7::Zero());
    for (int i = 0; i + 2 < N + 2; ++i) {
      const Vec7 D2 = Q[i + 2] - 2 * Q[i + 1] + Q[i];
      val += ka * D2.squaredNorm();
      GA[i] += D2;
      GA[i + 1] -= 2 * D2;
      GA[i + 2] += D2;
    }
    for (int i = 0; i + 1 < N + 2; ++i) {
      const Vec7 D1 = Q[i + 1] - Q[i];
      val += kv * D1.squaredNorm();
      GV[i] -= D1;
      GV[i + 1] += D1;
    }
    for (int i = 0; i < N; ++i) g.segment<7>(7 * i) += 2 * ka * GA[i + 1] + 2 * kv * GV[i + 1];
    return val;
  };

  // projected L-BFGS (memory 10)
  auto proj = [&](Eigen::VectorXd v) { return v.cwiseMax(lo).cwiseMin(hi); };
  Eigen::VectorXd g(n), gn(n);
  double f = fg(x, g);
  std::vector<Eigen::VectorXd> S, Y;
  std::vector<double> rho;
  for (int it = 0; it < 2000 && Clock::now() < deadline; ++it) {
    Eigen::VectorXd pg = g;
    for (int i = 0; i < n; ++i)
      if ((x[i] <= lo[i] && g[i] > 0) || (x[i] >= hi[i] && g[i] < 0)) pg[i] = 0;
    if (pg.cwiseAbs().maxCoeff() < 1e-5) break;
    // two-loop recursion on the free variables
    Eigen::VectorXd q = pg;
    std::vector<double> al(S.size());
    for (int k = static_cast<int>(S.size()) - 1; k >= 0; --k) {
      al[k] = rho[k] * S[k].dot(q);
      q -= al[k] * Y[k];
    }
    if (!S.empty()) q *= S.back().dot(Y.back()) / Y.back().squaredNorm();
    for (size_t k = 0; k < S.size(); ++k) q += (al[k] - rho[k] * Y[k].dot(q)) * S[k];
    Eigen::VectorXd dir = -q;
    for (int i = 0; i < n; ++i)
      if (pg[i] == 0) dir[i] = 0;
    if (g.dot(dir) >= 0) {
      dir = -pg;
      S.clear();
      Y.clear();
      rho.clear();
    }
    double alpha = S.empty() ? std::min(1.0, 1.0 / std::max(pg.norm(), 1e-12)) : 1.0;
    Eigen::VectorXd xn;
    double fn = f;
    bool ok = false;
    for (int ls = 0; ls < 30; ++ls) {
      xn = proj(x + alpha * dir);
      fn = fg(xn, gn);
      if (fn <= f + 1e-4 * g.dot(xn - x)) {
        ok = true;
        break;
      }
      alpha *= 0.5;
    }
    if (!ok) break;
    const Eigen::VectorXd s = xn - x, y = gn - g;
    if (s.dot(y) > 1e-10) {
      S.push_back(s);
      Y.push_back(y);
      rho.push_back(1.0 / s.dot(y));
      if (S.size() > 10) {
        S.erase(S.begin());
        Y.erase(Y.begin());
        rho.erase(rho.begin());
      }
    }
    const bool small = (f - fn) <= 2.220446049250313e-09 * std::max({std::abs(f), std::abs(fn), 1.0});
    x = xn;
    g = gn;
    f = fn;
    if (small) break;
  }
  std::vector<Vec7> Q(N + 2);
  Q[0] = q0;
  Q[N + 1] = e;
  for (int i = 0; i < N; ++i) Q[i + 1] = x.segment<7>(7 * i);
  return Q;
}

// detour quality: max gripper excursion (m), max orientation change (deg), min clearance along it
void assess(Ctx &c, const std::vector<Vec7> &Q, const Vec7 &qo, const Eigen::Isometry3d &P0, double &ex, double &ang,
            double &clr) {
  const Spline7 sp(linspace(0, 1, static_cast<int>(Q.size())), Q);
  Vec14 base14 = Vec14::Zero();
  base14.segment<7>(7 * (1 - c.arm())) = qo;
  ex = ang = 0;
  clr = std::numeric_limits<double>::infinity();
  const std::vector<double> u = linspace(0, 1, 400);
  for (size_t i = 0; i < u.size(); ++i) {
    const Vec14 q = c.with(base14, sp(u[i]));
    Eigen::Isometry3d me, other;
    c.fk(q, me, other);
    ex = std::max(ex, (me.translation() - P0.translation()).norm());
    ang = std::max(ang, angleOf(me.linear().transpose() * P0.linear()) * 180.0 / M_PI);
    if (i % 4 == 0) clr = std::min(clr, c.clearance(q));
  }
}

// Follow gripper poses from start with the IK node's local solve (5 mm / 3 deg steps, full orientation weight), as the
// IK node will track them. Scores the joints' distance to their limits: w1 = closest joint, w2 = second closest,
// minimum over the whole way. Fails where it cannot follow (> 2 mm / 2 deg), jumps, clips the robot (below cmin) or
// an arm link comes within 1 cm of a live part (the hand is the same in every fold and is the MPC's to check).
struct FollowRes {
  bool ok = false;
  double w1 = 9, w2 = 9;
  int reached = 0;  // poses fully followed
  std::string why;
};

// FFW_FOLD_DEBUG=<dir>: every followPoses call writes <dir>/follow_<n>.jsonl, one line per solver step (target,
// reached gripper pose, the arm's 7 joints, misses, clearances) and a last line with the verdict (12-17: render
// where a "cannot follow pose k" happens).
struct FollowDbg {
  FILE *f = nullptr;
  explicit FollowDbg(size_t n_poses) {
    const char *d = std::getenv("FFW_FOLD_DEBUG");
    if (!d || !*d) return;
    static std::atomic<int> cnt{0};
    char path[512];
    std::snprintf(path, sizeof(path), "%s/follow_%04d.jsonl", d, cnt++);
    f = std::fopen(path, "w");
    if (f) std::fprintf(f, "{\"poses\": %zu}\n", n_poses);
  }
  ~FollowDbg() { if (f) std::fclose(f); }
  static void pose(FILE *f, const char *key, const Eigen::Vector3d &t, const Eigen::Matrix3d &R) {
    const Eigen::Quaterniond q(R);
    std::fprintf(f, "\"%s\": [%.5f, %.5f, %.5f, %.6f, %.6f, %.6f, %.6f]", key, t.x(), t.y(), t.z(), q.w(), q.x(), q.y(),
                 q.z());
  }
  void step(Ctx &c, size_t k, int i, int n, const Eigen::Vector3d &T, const Eigen::Matrix3d &R, const Vec14 &q,
            double pe, double ae, double cl, double pc);
  void verdict(const FollowRes &r);
};

FollowRes followPoses(Ctx &c, const Vec14 &start, const std::vector<Eigen::Isometry3d> &poses, double cmin,
                      Clock::time_point deadline) {
  FollowRes r;
  FollowDbg dbg(poses.size());
  struct V { FollowDbg &d; FollowRes &r; ~V() { d.verdict(r); } } vguard{dbg, r};
  Eigen::Isometry3d A, other;
  c.fk(start, A, other);
  auto score = [&](const Vec14 &q) {
    const Vec7 x = c.mine(q);
    double m[7];
    for (int j = 0; j < 7; ++j) m[j] = std::min(x[j] - c.lo(j), c.hi(j) - x[j]);
    std::sort(m, m + 7);
    r.w1 = std::min(r.w1, m[0]);
    r.w2 = std::min(r.w2, m[1]);
  };
  Vec14 cur = start;
  score(cur);
  char buf[160];
  for (size_t k = 0; k < poses.size(); ++k) {
    const Eigen::Isometry3d &B = poses[k];
    const double dp = (B.translation() - A.translation()).norm();
    const double da = angleOf(A.linear().transpose() * B.linear());
    const int n = std::max(1, static_cast<int>(std::ceil(std::max(dp / kStep, da / (3.0 * M_PI / 180.0)))));
    const Eigen::Quaterniond qa(A.linear()), qb(B.linear());
    for (int i = 1; i <= n; ++i) {
      if (Clock::now() > deadline) {
        r.why = "out of time";
        return r;
      }
      const double u = static_cast<double>(i) / n;
      const Eigen::Vector3d T = A.translation() + u * (B.translation() - A.translation());
      const Eigen::Matrix3d R = qa.slerp(u, qb).toRotationMatrix();
      double pe = 0, ae = 0, cl = 0;
      // the IK node runs with ik_tolerance 1e-4 (launch); the teleop default 2.5 mm stops short of a 2 mm check
      const Vec14 q = c.goal(cur, T, R, other, 1.0, pe, ae, cl, 1e-4);
      if (dbg.f) dbg.step(c, k, i, n, T, R, q, pe, ae, cl, c.partsClearance(q, false));
      if (pe > 2e-3 || ae > 2.0) {
        std::snprintf(buf, sizeof(buf), "cannot follow pose %zu (%.1f mm %.1f deg)", k, pe * 1e3, ae);
        r.why = buf;
        return r;
      }
      if ((c.mine(q) - c.mine(cur)).cwiseAbs().maxCoeff() > 0.3) {
        std::snprintf(buf, sizeof(buf), "joint jump at pose %zu", k);
        r.why = buf;
        return r;
      }
      if (cl < cmin) {
        std::snprintf(buf, sizeof(buf), "robot clearance %.1f mm at pose %zu", cl * 1e3, k);
        r.why = buf;
        return r;
      }
      const double pc = c.partsClearance(q, false);
      if (pc < 0) {
        std::snprintf(buf, sizeof(buf), "arm %.1f mm from a part at pose %zu", (pc + 0.01) * 1e3, k);
        r.why = buf;
        return r;
      }
      cur = c.with(start, c.mine(q));
      score(cur);
    }
    A = B;
    r.reached = static_cast<int>(k) + 1;
  }
  r.ok = true;
  return r;
}

void FollowDbg::step(Ctx &c, size_t k, int i, int n, const Eigen::Vector3d &T, const Eigen::Matrix3d &R,
                     const Vec14 &q, double pe, double ae, double cl, double pc) {
  Eigen::Isometry3d me, oth;
  c.fk(q, me, oth);
  const Vec7 x = c.mine(q);
  std::fprintf(f, "{\"k\": %zu, \"i\": %d, \"n\": %d, ", k, i, n);
  pose(f, "target", T, R);
  std::fprintf(f, ", ");
  pose(f, "reached", me.translation(), me.linear());
  std::fprintf(f, ", \"q\": [%.5f, %.5f, %.5f, %.5f, %.5f, %.5f, %.5f], \"pe_mm\": %.3f, \"ae_deg\": %.3f, "
                  "\"robot_clear_mm\": %.2f, \"parts_clear_mm\": %.2f}\n",
               x[0], x[1], x[2], x[3], x[4], x[5], x[6], pe * 1e3, ae, cl * 1e3, pc * 1e3);
}

void FollowDbg::verdict(const FollowRes &r) {
  if (!f) return;
  std::fprintf(f, "{\"ok\": %s, \"why\": \"%s\", \"reached\": %d, \"w1\": %.4f, \"w2\": %.4f}\n",
               r.ok ? "true" : "false", r.why.c_str(), r.reached, r.w1, r.w2);
}

}  // namespace

// ───────────────────────── Planner ─────────────────────────

Planner::Planner(const mjModel *m, const ffw_ik::CollisionCostConfig &col, Options opt) : opt_(opt) {
  nq_ = m->nq;
  nmocap_ = m->nmocap;
  base_qpos_.assign(m->nq, 0.0);
  base_mpos_.assign(3 * nmocap_, 0.0);
  base_mquat_.assign(4 * nmocap_, 0.0);
  for (int i = 0; i < nmocap_; ++i) base_mquat_[4 * i] = 1.0;
  for (int i = 0; i <= opt_.threads; ++i) ctx_.push_back(std::make_unique<Ctx>(m, col));
  for (int i = 1; i <= opt_.threads; ++i) workers_.emplace_back([this, i] { workerLoop(i); });
  manager_ = std::thread([this] { managerLoop(); });
}

Planner::~Planner() {
  {
    std::lock_guard<std::mutex> lk(jm_);
    stop_ = true;
  }
  jcv_.notify_all();
  {
    std::lock_guard<std::mutex> lk(mu_);
  }
  mcv_.notify_all();
  if (manager_.joinable()) manager_.join();
  for (auto &w : workers_) w.join();
}

static void lowerPriority() { setpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)), 10); }

void Planner::workerLoop(int i) {
  lowerPriority();  // never compete with the 100 Hz teleop loop
  for (;;) {
    std::function<void(Ctx &)> job;
    {
      std::unique_lock<std::mutex> lk(jm_);
      jcv_.wait(lk, [this] { return stop_ || !jobs_.empty(); });
      if (stop_ && jobs_.empty()) return;
      job = std::move(jobs_.front());
      jobs_.pop();
    }
    job(*ctx_[i]);
  }
}

template <class F>
auto Planner::submit(F f) -> std::future<decltype(f(std::declval<Ctx &>()))> {
  using R = decltype(f(std::declval<Ctx &>()));
  auto task = std::make_shared<std::packaged_task<R(Ctx &)>>(std::move(f));
  std::future<R> fut = task->get_future();
  {
    std::lock_guard<std::mutex> lk(jm_);
    jobs_.push([task](Ctx &c) { (*task)(c); });
  }
  jcv_.notify_one();
  return fut;
}

void Planner::managerLoop() {
  lowerPriority();
  for (;;) {
    Request r;
    FoldRequest fr;
    bool fold = false;
    {
      std::unique_lock<std::mutex> lk(mu_);
      mcv_.wait(lk, [this] {
        std::lock_guard<std::mutex> jl(jm_);
        return stop_ || !pending_.empty() || !pending_fold_.empty();
      });
      {
        std::lock_guard<std::mutex> jl(jm_);
        if (stop_) return;
      }
      if (!pending_.empty()) {
        r = pending_.front();
        pending_.pop();
      } else {
        fr = pending_fold_.front();
        pending_fold_.pop();
        fold = true;
      }
    }
    if (fold) {
      FoldResult f = planFold(fr);
      std::printf("[fold] plan %d: %s in %.2f s (current %.3f, new %.3f rad) %s [%s]\n", f.id, f.kind.c_str(),
                  f.solve_s, f.margin_cur, f.margin_new, f.why.c_str(), f.trace.c_str());
      std::fflush(stdout);
      std::lock_guard<std::mutex> lk(mu_);
      done_fold_[f.id] = std::move(f);
      while (done_fold_.size() > 8) done_fold_.erase(done_fold_.begin());
      continue;
    }
    std::string trace;
    ffw_teleop::UnstickPlan p = plan(r, &trace);
    std::printf("[unstick %c] planner: %s in %.2f s [%s]\n", r.arm ? 'r' : 'l', p.kind.c_str(), p.solve_s,
                trace.c_str());
    std::lock_guard<std::mutex> lk(mu_);
    done_[p.id] = std::move(p);
    while (done_.size() > 8) done_.erase(done_.begin());
  }
}

int Planner::request(char side, double lift, const Eigen::Matrix<double, 14, 1> &q14, const Eigen::Vector3d &dir) {
  std::lock_guard<std::mutex> lk(mu_);
  Request r;
  r.id = ++next_id_;
  r.arm = side == 'r' ? 1 : 0;
  r.qpos = base_qpos_;
  r.dir = dir;
  r.vmax = vmax_;
  r.amax = amax_;
  r.q14 = q14;  // arms + lift from the arguments, the rest (head) from the last base qpos
  r.lift = lift;
  pending_.push(r);
  mcv_.notify_one();
  return r.id;
}

bool Planner::take(int id, ffw_teleop::UnstickPlan &out) {
  std::lock_guard<std::mutex> lk(mu_);
  auto it = done_.find(id);
  if (it == done_.end()) return false;
  out = std::move(it->second);
  done_.erase(done_.begin(), std::next(it));
  return true;
}

int Planner::requestFold(FoldRequest r) {
  std::lock_guard<std::mutex> lk(mu_);
  r.id = ++next_id_;
  r.qpos = base_qpos_;
  r.mocap_pos = base_mpos_;
  r.mocap_quat = base_mquat_;
  r.zones = zones_;
  pending_fold_.push(r);
  mcv_.notify_one();
  return r.id;
}

bool Planner::takeFold(int id, FoldResult &out) {
  std::lock_guard<std::mutex> lk(mu_);
  auto it = done_fold_.find(id);
  if (it == done_fold_.end()) return false;
  out = it->second;  // kept: query may repeat
  return true;
}

FoldResult Planner::planFold(const FoldRequest &rq) {
  const auto t0 = Clock::now();
  const auto deadline = t0 + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(rq.budget));
  std::ostringstream tr;
  tr.precision(2);
  tr << std::fixed;
  FoldResult out;
  out.id = rq.id;
  Ctx &c = *ctx_[0];
  Request R;
  R.arm = rq.arm;
  R.qpos = rq.qpos;
  if (rq.start_q.size() == 7) c.armIntoQpos(rq.arm, rq.start_q, R.qpos);  // planned from where the task will start
  R.q14 = c.q14FromQpos(R.qpos);
  R.lift = c.liftFromQpos(rq.qpos);
  const auto mpos = rq.mocap_pos, mquat = rq.mocap_quat;
  const int excl = rq.exclude_female;
  const bool held_on = rq.held_valid;
  const Eigen::Isometry3d held = rq.held;
  const std::vector<double> zones = rq.zones;
  auto setup = [R, mpos, mquat, excl, held_on, held, zones](Ctx &k) {
    k.setBaseFromRequest(R.qpos, R);
    k.setZones(zones);
    k.setParts(mpos, mquat, excl);
    k.setHeld(held_on, held);
    k.setUseParts(false);
  };
  setup(c);
  const int arm = rq.arm;
  const Vec14 q14 = R.q14;
  const Vec7 qme = q14.segment<7>(7 * arm), qo = q14.segment<7>(7 * (1 - arm));
  Eigen::Isometry3d P0, PO;
  c.fk(q14, P0, PO);
  const double cmin = std::min(-5e-3, c.clearance(q14) - 1e-3);
  auto finish = [&](const std::string &kind, const std::string &why) {
    out.kind = kind;
    out.why = why;
    out.solve_s = secSince(t0);
    out.trace = tr.str();
    c.setUseParts(false);
    return out;
  };
  if (rq.poses.empty()) return finish("none", "no poses");
  if (!c.nPartGeoms()) tr << "no part geoms in the model; ";
  tr << (c.heldChecked() ? "held male checked; " : "no held male; ");

  // 1. the current fold first: most locks end here (no sampling, quick)
  const auto poses = rq.poses;
  const FollowRes cur = submit([=](Ctx &k) {
                          setup(k);
                          return followPoses(k, q14, poses, cmin, deadline);
                        }).get();
  out.margin_cur = cur.ok ? cur.w2 : -1;
  out.min_cur = cur.ok ? cur.w1 : -1;
  out.reach_cur = cur.reached;
  tr << "current " << secSince(t0) << "s (" << (cur.ok ? "ok" : cur.why) << ")";
  if (cur.ok && cur.w2 >= rq.tight) return finish("current_ok", "");

  // 1b. posture guard: the elbow swivel first (the gripper does not move at all)
  if (rq.swivel) {
    std::vector<std::future<std::vector<Vec7>>> ws;
    for (int sg = -1; sg <= 1; sg += 2)
      ws.push_back(submit([=](Ctx &k) {
        setup(k);
        return swivelWalk(k, q14, sg, 0.02, 120, cmin);
      }));
    std::vector<std::vector<Vec7>> walks;
    for (auto &w : ws) walks.push_back(w.get());
    struct SC { int w, i; };
    std::vector<SC> sc;
    for (int w = 0; w < 2; ++w)
      for (int i = 5; i < static_cast<int>(walks[w].size()); i += 5) sc.push_back({w, i});
    std::vector<std::future<FollowRes>> sf;
    for (const auto &x : sc) {
      const Vec14 s = c.with(q14, walks[x.w][x.i]);
      sf.push_back(submit([=](Ctx &k) {
        setup(k);
        return followPoses(k, s, poses, cmin, deadline);
      }));
    }
    int best = -1;
    FollowRes bres;
    const double need_s = cur.ok ? cur.w2 + rq.gain : 0.0;
    for (size_t j = 0; j < sf.size(); ++j) {
      const FollowRes f = sf[j].get();
      const bool better = rq.partial ? (f.reached >= cur.reached + rq.partial_gain || (f.ok && cur.ok && f.w2 >= need_s))
                                     : (f.ok && f.w2 >= need_s);
      if (!better) continue;
      const bool beats = best < 0 || (rq.partial && f.reached != bres.reached ? f.reached > bres.reached
                                                                                : f.w2 > bres.w2 + 0.02 ||
                                                                                      (std::abs(f.w2 - bres.w2) <= 0.02 &&
                                                                                       sc[j].i < sc[best].i));
      if (beats) {
        best = static_cast<int>(j);
        bres = f;
      }
    }
    tr << "; swivel " << secSince(t0) << "s (" << walks[0].size() - 1 << "/" << walks[1].size() - 1 << " steps, "
       << sc.size() << " tried)";
    if (best >= 0) {
      const auto &W = walks[sc[best].w];
      std::vector<Vec7> Q(W.begin(), W.begin() + sc[best].i + 1);
      double ex, ang, clr;
      assess(c, Q, qo, P0, ex, ang, clr);
      const Spline7 sp(linspace(0, 1, static_cast<int>(Q.size())), Q);
      const std::vector<double> su = smoothTopp(sp, rq.vmax, rq.amax, {});
      out.X.clear();
      for (double s : su) out.X.push_back(sp(s));
      out.q_end = Q.back();
      out.reach_new = bres.reached;
      out.margin_new = bres.w2;
      out.min_new = bres.w1;
      out.duration_s = out.X.size() / 100.0;
      out.excursion_mm = ex * 1e3;
      out.parts_clear_mm = clr * 1e3;
      tr << "; swivel switch " << sc[best].i << " steps";
      return finish("switch", cur.ok ? "second-closest joint " + std::to_string(cur.w2).substr(0, 5) + " rad from its limit"
                                     : cur.why);
    }
  }

  // 2. other folds holding the current gripper pose (parallel): the redundancy sweep (j1, j3, j7) + random seeds
  std::vector<std::future<std::vector<Vec7>>> fs;
  for (int k : {0, 2, 6})
    for (int ch = 0; ch < 4; ++ch) {
      const int ns = opt_.sweep_slices, i0 = ns * ch / 4, i1 = ns * (ch + 1) / 4;
      fs.push_back(submit([=](Ctx &kx) {
        setup(kx);
        return sweepFolds(kx, q14, k, i0, i1, ns, cmin);
      }));
    }
  {
    const int S = opt_.seeds, C = 7;
    int start = 0;
    for (int ch = 0; ch < C; ++ch) {
      const int len = S / C + (ch < S % C ? 1 : 0);
      std::vector<int> idx(len);
      std::iota(idx.begin(), idx.end(), start);
      start += len;
      fs.push_back(submit([=](Ctx &k) {
        setup(k);
        return sampleFolds(k, q14, idx, cmin);
      }));
    }
  }
  std::vector<Vec7> cands;
  for (auto &f : fs)
    for (auto &e : f.get()) cands.push_back(e);
  std::vector<Vec7> uniq;
  for (const auto &e : cands) {
    bool far = true;
    for (const auto &u : uniq) far = far && (e - u).cwiseAbs().maxCoeff() > 0.3;
    if (far) uniq.push_back(e);
    if (uniq.size() >= 16) break;
  }
  out.n_folds = static_cast<int>(uniq.size());
  tr << "; folds " << secSince(t0) << "s (" << uniq.size() << ")";

  // 3. follow the poses from each fold (parallel)
  std::vector<std::future<FollowRes>> ff;
  for (const auto &e : uniq) {
    const Vec14 s = c.with(q14, e);
    ff.push_back(submit([=](Ctx &k) {
      setup(k);
      return followPoses(k, s, poses, cmin, deadline);
    }));
  }
  std::vector<FollowRes> fr;
  for (auto &f : ff) fr.push_back(f.get());
  tr << "; follow " << secSince(t0) << "s";

  // 4. the better folds, best first
  const double need = cur.ok ? cur.w2 + rq.gain : 0.0;
  std::vector<int> order;
  for (size_t i = 0; i < uniq.size(); ++i) {
    const bool better = rq.partial ? (fr[i].reached >= cur.reached + rq.partial_gain ||
                                      (fr[i].ok && cur.ok && fr[i].w2 >= need))
                                   : (fr[i].ok && fr[i].w2 >= need);
    if (better) order.push_back(static_cast<int>(i));
    tr << "; fold " << i << ": " << (fr[i].ok ? "all, w2 " + std::to_string(fr[i].w2).substr(0, 5) : fr[i].why)
       << " (" << fr[i].reached << "/" << poses.size() << ")";
  }
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
    if (rq.partial && fr[a].reached != fr[b].reached) return fr[a].reached > fr[b].reached;
    if (std::abs(fr[a].w2 - fr[b].w2) > 0.02) return fr[a].w2 > fr[b].w2;
    return (uniq[a] - qme).norm() < (uniq[b] - qme).norm();
  });
  const std::string why_cur = cur.ok ? "second-closest joint " + std::to_string(cur.w2).substr(0, 5) + " rad from its limit"
                                     : cur.why;
  if (order.empty()) return finish("none", "no better fold (current: " + why_cur + ")");

  // 5. the switch: detour holding the gripper (and the male) where it is; parts are obstacles for the whole arm.
  // The detour moves the hand a few cm: with the male already next to a neighbor it cannot be made collision-free
  // here (and trying costs the whole budget) -> the caller switches higher up instead.
  double cap = rq.max_excursion;
  {
    const double hd = c.heldDistAt(q14);
    // beyond the 5 cm part-distance range (held male and whole arm): a larger hand swing during the switch is allowed
    const double pc = c.partsClearance(q14, true) + 0.01;
    tr << "; parts: male " << hd * 1e3 << " mm, arm " << pc * 1e3 << " mm";
    if (rq.max_excursion_free > cap && hd > 0.045 && pc > 0.045) {  // distances saturate at 5 cm; the swing is collision-checked anyway
      cap = rq.max_excursion_free;
      tr << "; free space: hand may swing " << cap * 1e3 << " mm";
    }
    if (hd < kHeldRoom) {
      char b[96];
      std::snprintf(b, sizeof(b), "no collision-free switch here: the male is %.0f mm from a part (needs %.0f)",
                    hd * 1e3, kHeldRoom * 1e3);
      tr << "; " << b;
      return finish("none", std::string(b) + " (current: " + why_cur + ")");
    }
  }
  c.setUseParts(true);
  const double cminp = std::min(-5e-3, c.clearance(q14) - 1e-3);
  for (int i : order) {
    if (Clock::now() > deadline) {
      tr << "; budget used up";
      break;
    }
    // one switch, not two: slide the chosen fold along its own elbow swing (hand fixed) to its roomiest point that
    // still follows the poses, so no second "tight" switch is needed right after this one
    Vec7 e = uniq[i];
    {
      auto w2of = [&](const Vec7 &x) {
        double m[7];
        for (int j = 0; j < 7; ++j) m[j] = std::min(x[j] - c.lo(j), c.hi(j) - x[j]);
        std::sort(m, m + 7);
        return m[1];
      };
      double best = w2of(e);
      Vec7 cand = e;
      for (int sgn : {1, -1}) {
        const std::vector<Vec7> w = swivelWalk(c, c.with(q14, e), sgn, 0.02, 60, cmin);
        for (const auto &x : w)
          if (w2of(x) > best + 0.02) { best = w2of(x); cand = x; }
      }
      if ((cand - e).cwiseAbs().maxCoeff() > 1e-6) {
        const FollowRes f2 = followPoses(c, c.with(q14, cand), poses, cmin, deadline);
        if (f2.reached >= fr[i].reached) {
          tr << "; fold " << i << " slid to its roomiest point (2nd margin " << w2of(e) << " -> " << best << ")";
          e = cand;
        }
      }
    }
    auto t1 = Clock::now();
    double ex, ang, clr;
    std::vector<Vec7> Q = detour(c, qme, e, qo, P0, cminp, deadline);
    assess(c, Q, qo, P0, ex, ang, clr);
    tr << "; detour " << i << " " << secSince(t1) << "s clr " << clr * 100 << "cm ex " << ex * 100 << "cm";
    if (clr < cminp) {
      t1 = Clock::now();
      Q = detour(c, qme, e, qo, P0, cminp, deadline, &Q, true);
      assess(c, Q, qo, P0, ex, ang, clr);
      tr << " +col " << secSince(t1) << "s clr " << clr * 100 << "cm";
      if (clr < cminp) continue;
    }
    if (cap > 0 && ex > cap) {
      tr << " (hand would move " << ex * 1e3 << " mm > " << cap * 1e3 << ")";
      continue;
    }
    const Spline7 sp(linspace(0, 1, static_cast<int>(Q.size())), Q);
    const std::vector<double> su = smoothTopp(sp, rq.vmax, rq.amax, {});
    out.X.clear();
    for (double s : su) {
      Vec7 x = sp(s);
      for (int j = 0; j < 7; ++j) x[j] = std::clamp(x[j], c.lo(j) + 1e-3, c.hi(j) - 1e-3);
      out.X.push_back(x);
    }
    out.q_end = e;
    out.reach_new = fr[i].reached;
    out.margin_new = fr[i].w2;
    out.min_new = fr[i].w1;
    out.duration_s = out.X.size() / 100.0;
    out.excursion_mm = ex * 1e3;
    out.parts_clear_mm = clr * 1e3;
    return finish("switch", why_cur);
  }
  return finish("none", "no collision-free switch (current: " + why_cur + ")");
}

ffw_teleop::UnstickPlan Planner::plan(const Request &rq, std::string *trace) {
  const auto t0 = Clock::now();
  const auto deadline = t0 + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(opt_.budget));
  std::ostringstream tr;
  tr.precision(2);
  tr << std::fixed;
  ffw_teleop::UnstickPlan out;
  out.id = rq.id;
  Ctx &c = *ctx_[0];
  std::vector<double> base = rq.qpos;
  std::vector<double> zones_now;
  {
    std::lock_guard<std::mutex> lk(mu_);
    zones_now = zones_;
  }
  c.setBaseFromRequest(base, rq);
  c.setZones(zones_now);
  const int arm = rq.arm;
  const Vec14 q14 = rq.q14;
  const Eigen::Vector3d dv = rq.dir.normalized();
  const Vec7 qo = q14.segment<7>(7 * (1 - arm));

  Eigen::Isometry3d P0, PO;
  c.fk(q14, P0, PO);
  const double dist = kLineMax;  // how far it actually gets is the line's reach
  out.dist = dist;
  const double cmin = std::min(-5e-3, c.clearance(q14) - 1e-3);

  // 1. the line from here + fold sampling, in parallel
  auto setup = [base, rq, zones_now](Ctx &k) {
    k.setBaseFromRequest(base, rq);
    k.setZones(zones_now);
  };
  auto f_cur = submit([=](Ctx &k) {
    setup(k);
    return tiltLine(k, q14, dv, dist);
  });
  std::vector<std::future<std::vector<Vec7>>> fs;
  {
    const int S = opt_.seeds, C = 7;
    int start = 0;
    for (int ch = 0; ch < C; ++ch) {
      const int len = S / C + (ch < S % C ? 1 : 0);
      std::vector<int> idx(len);
      std::iota(idx.begin(), idx.end(), start);
      start += len;
      fs.push_back(submit([=](Ctx &k) {
        setup(k);
        return sampleFolds(k, q14, idx, cmin);
      }));
    }
  }
  std::vector<Vec7> cands;
  for (auto &f : fs)
    for (auto &e : f.get()) cands.push_back(e);
  const Vec7 qme = q14.segment<7>(7 * arm);
  std::stable_sort(cands.begin(), cands.end(),
                   [&](const Vec7 &a, const Vec7 &b) { return (a - qme).norm() < (b - qme).norm(); });
  std::vector<Vec7> uniq;
  for (const auto &e : cands) {
    bool far = true;
    for (const auto &u : uniq) far = far && (e - u).cwiseAbs().maxCoeff() > 0.3;
    if (far) uniq.push_back(e);
    if (static_cast<int>(uniq.size()) >= opt_.K) break;
  }
  // 2. the line from each other fold, in parallel
  std::vector<std::future<LineRes>> fl;
  for (const auto &e : uniq) {
    Vec14 s = q14;
    s.segment<7>(7 * arm) = e;
    fl.push_back(submit([=](Ctx &k) {
      setup(k);
      return tiltLine(k, s, dv, dist);
    }));
  }
  struct Opt {
    bool fold;
    Vec7 e;
    LineRes line;
  };
  std::vector<Opt> res;
  res.push_back({false, qme, f_cur.get()});
  for (size_t i = 0; i < uniq.size(); ++i) res.push_back({true, uniq[i], fl[i].get()});
  tr << "search " << secSince(t0) << "s (" << uniq.size() << " folds, current reach " << res[0].line.reach * 100
     << " cm)";

  // 3. pick
  std::vector<Opt> order, rest;
  for (auto &o : res) (o.line.reach >= dist - 1e-9 && o.line.tilt < 1.0 ? order : rest).push_back(o);
  const bool any_full = !order.empty();
  std::stable_sort(rest.begin(), rest.end(), [](const Opt &a, const Opt &b) {
    const double ra = std::round(a.line.reach * 1000), rb = std::round(b.line.reach * 1000);
    return ra != rb ? ra > rb : a.line.tilt < b.line.tilt;
  });
  order.insert(order.end(), rest.begin(), rest.end());
  out.reach = res[0].line.reach;
  if (!any_full && order[0].line.reach < 0.01) {
    out.kind = "none";
    out.solve_s = secSince(t0);
    if (trace) *trace = tr.str();
    return out;
  }
  // 4. detour (first choice that is collision-free) + 5. timing
  for (const auto &o : order) {
    if (o.line.reach < 0.01) break;
    std::vector<Vec7> Q;
    if (o.fold) {
      if (Clock::now() > deadline) {
        tr << "; budget used up";
        break;
      }
      auto t1 = Clock::now();
      double ex, ang, clr;
      Q = detour(c, qme, o.e, qo, P0, cmin, deadline);
      assess(c, Q, qo, P0, ex, ang, clr);
      tr << "; detour " << secSince(t1) << "s clr " << clr * 100 << "cm";
      if (clr < cmin) {
        t1 = Clock::now();
        Q = detour(c, qme, o.e, qo, P0, cmin, deadline, &Q, true);
        assess(c, Q, qo, P0, ex, ang, clr);
        tr << "; detour+col " << secSince(t1) << "s clr " << clr * 100 << "cm";
        if (clr < cmin) continue;
      }
    }
    out.kind = o.fold ? (o.line.tilt < 1.0 ? "detour" : "detour+tilt") : (o.line.tilt < 1.0 ? "direct" : "tilt");
    out.reach = o.line.reach;
    out.tilt_deg = o.line.tilt;
    // timing: detour (minus its last DROP points) + smoothed line as one clamped spline
    constexpr int DROP = 3;
    std::vector<Vec7> UP = o.line.up;
    for (int pass = 0; pass < 3 && UP.size() > 2; ++pass) {
      const std::vector<Vec7> old = UP;
      for (size_t i = 1; i + 1 < UP.size(); ++i) UP[i] = 0.25 * old[i - 1] + 0.5 * old[i] + 0.25 * old[i + 1];
    }
    std::vector<Vec7> Wp;
    int jn = 0;
    if (!Q.empty()) {
      Wp.assign(Q.begin(), Q.end() - 1 - DROP);
      jn = static_cast<int>(Wp.size());
    }
    Wp.insert(Wp.end(), UP.begin(), UP.end());
    std::vector<double> uk(1, 0.0);
    std::vector<Vec7> Wu(1, Wp[0]);
    for (size_t i = 1; i < Wp.size(); ++i) {
      const double dl = (Wp[i] - Wp[i - 1]).norm();
      if (dl < 1e-12) {  // repeated point: keep the knots strictly increasing
        if (static_cast<int>(i) <= jn) --jn;
        continue;
      }
      uk.push_back(uk.back() + dl);
      Wu.push_back(Wp[i]);
    }
    if (Wu.size() < 2) continue;
    for (auto &v : uk) v /= uk.back();
    const double uj = uk[std::clamp(jn, 0, static_cast<int>(uk.size()) - 1)];
    const Spline7 sp(uk, Wu);
    const int NG = 4000;
    const std::vector<double> sg = linspace(0, 1, NG);
    std::vector<Eigen::Vector3d> Pg(NG);
    for (int i = 0; i < NG; ++i) {
      Eigen::Isometry3d me, other;
      Vec14 q = q14;
      q.segment<7>(7 * arm) = sp(sg[i]);
      c.fk(q, me, other);
      Pg[i] = me.translation();
    }
    std::vector<double> cap(NG);
    const double ds = sg[1] - sg[0];
    for (int i = 0; i < NG; ++i) {
      const Eigen::Vector3d d = i == 0 ? Eigen::Vector3d((Pg[1] - Pg[0]) / ds)
                                : i == NG - 1 ? Eigen::Vector3d((Pg[NG - 1] - Pg[NG - 2]) / ds)
                                              : Eigen::Vector3d((Pg[i + 1] - Pg[i - 1]) / (2 * ds));
      cap[i] = sg[i] >= uj ? opt_.gripper_speed / std::max(d.norm(), 1e-6) : 1e9;
    }
    const std::vector<double> su = smoothTopp(sp, rq.vmax, rq.amax, cap);
    out.X.reserve(su.size());
    for (double s : su) {  // spline overshoot between waypoints must not cross a joint limit
      Vec7 x = sp(s);
      for (int j = 0; j < 7; ++j) x[j] = std::clamp(x[j], c.lo(j) + 1e-3, c.hi(j) - 1e-3);
      out.X.push_back(x);
    }
    out.nj = static_cast<int>(std::lower_bound(su.begin(), su.end(), uj) - su.begin());
    out.solve_s = secSince(t0);
    if (trace) *trace = tr.str();
    return out;
  }
  out.kind = "none";
  out.X.clear();
  out.solve_s = secSince(t0);
  if (trace) *trace = tr.str();
  return out;
}

}  // namespace ffw_unstick
