// Native stall planner for the auto-unstick (see unstick_planner.hpp). A port of the python planner
// (scripts/unstick: recover.py / tilt_line.py / bg_plan.py / fast_time.py) onto the robot's own IK solver.

#include "unstick_planner.hpp"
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
#include <random>
#include <sstream>

namespace ffw_unstick {

namespace {

using Clock = std::chrono::steady_clock;
double secSince(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

// Session box (arm_base_link frame, m): [x lo, x hi, y lo, y hi, z lo, z hi], left / right arm
// (box_session.npz of the 2026-12-03 session: where the gripper actually went).
constexpr double kBox[2][6] = {
    {0.10875887326462083, 0.6842067636596038, 0.008431135274548444, 0.47406680390610056, -0.6712834008354246,
     -0.335671057672528},
    {0.3401183403887994, 0.5571028167049928, -0.2971717434156335, -0.013248372637380984, -0.5548929630949624,
     -0.39146633021655247}};
constexpr double kLineMax = 0.15, kStep = 0.005;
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
    base_body_ = mj_name2id(m_, mjOBJ_BODY, "arm_base_link");
    jp_.resize(3 * m_->nv);
    jr_.resize(3 * m_->nv);
  }
  ~Ctx() {
    solver_.reset();
    goal_solver_.reset();
    mj_deleteData(d_);
    mj_deleteData(gd_);
    mj_deleteData(kd_);
    mj_deleteModel(m_);
  }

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
  Eigen::Vector3d armBase() {
    std::copy(base_.begin(), base_.end(), kd_->qpos);
    mj_kinematics(m_, kd_);
    return Eigen::Vector3d(kd_->xpos[3 * base_body_], kd_->xpos[3 * base_body_ + 1], kd_->xpos[3 * base_body_ + 2]);
  }

  // min clearance (dist - d_safe) over all pairs at q
  double clearance(const Vec14 &q) {
    put(kd_, q);
    mj_fwdPosition(m_, kd_);
    ffw_ik::ContactResult cr;
    solver_->computeContacts(kd_, 1, cr, &col_);
    return cr.closest.empty() ? 0.30 - col_.collision_margin : cr.closest.front().clearance();
  }

  // goal(): from seed, solveStep toward (this arm T, R0 | other arm held) with orientation weight x s until it stops
  // moving (<= 400 steps). Returns q; pe = position error (m), ae = orientation error (deg), c = clearance.
  Vec14 goal(const Vec14 &seed, const Eigen::Vector3d &T, const Eigen::Matrix3d &R0, const Eigen::Isometry3d &other,
             double s, double &pe, double &ae, double &c) {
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

  mjModel *m_ = nullptr;
  mjData *d_ = nullptr, *gd_ = nullptr, *kd_ = nullptr;
  std::unique_ptr<ffw_ik::IKSolver> solver_, goal_solver_;
  ffw_ik::SolverConfig cfg_;
  ffw_ik::CollisionCostConfig col_;
  std::deque<double> eh_, dh_;
  int adr_[14], dof_[14], site_[2] = {-1, -1}, base_body_ = -1, arm_ = 0, lift_adr_ = -1;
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

}  // namespace

// ───────────────────────── Planner ─────────────────────────

Planner::Planner(const mjModel *m, const ffw_ik::CollisionCostConfig &col, Options opt) : opt_(opt) {
  nq_ = m->nq;
  base_qpos_.assign(m->nq, 0.0);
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
    {
      std::unique_lock<std::mutex> lk(mu_);
      mcv_.wait(lk, [this] {
        std::lock_guard<std::mutex> jl(jm_);
        return stop_ || !pending_.empty();
      });
      {
        std::lock_guard<std::mutex> jl(jm_);
        if (stop_) return;
      }
      r = pending_.front();
      pending_.pop();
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
  c.setBaseFromRequest(base, rq);
  const int arm = rq.arm;
  const Vec14 q14 = rq.q14;
  const Eigen::Vector3d dv = rq.dir.normalized();
  const Vec7 qo = q14.segment<7>(7 * (1 - arm));

  // line length: room left in the session box along the push
  Eigen::Isometry3d P0, PO;
  c.fk(q14, P0, PO);
  const Eigen::Vector3d rel = P0.translation() - c.armBase();
  double dist = 0;
  auto inside = [&](const Eigen::Vector3d &p) {
    for (int k = 0; k < 3; ++k)
      if (p[k] < kBox[arm][2 * k] || p[k] > kBox[arm][2 * k + 1]) return false;
    return true;
  };
  while (dist < kLineMax && inside(rel + dv * (dist + kStep))) dist += kStep;
  out.dist = dist;
  if (dist < 0.01) {
    out.kind = "edge";
    out.solve_s = secSince(t0);
    return out;
  }
  const double cmin = std::min(-5e-3, c.clearance(q14) - 1e-3);

  // 1. the line from here + fold sampling, in parallel
  auto setup = [base, rq](Ctx &k) { k.setBaseFromRequest(base, rq); };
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
    for (double s : su) out.X.push_back(sp(s));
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
