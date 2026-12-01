//
// ffw_ik_traj_cli.cpp
//
// ROS-free command-line front end to ffw_ik::IKSolver: one start joint state +
// fixed EE targets in, the solver's IK trajectory out (JSON on stdout).
//
// Same model and tuning as ffw_ik_solver_teleop: scene_inverse_kinematic.xml
// (ffw_bg2_large_margin_no_gripper_joint.xml, 0.30 detection margin, no peg /
// hole geoms), teleopSolverConfig() + teleopCollisionConfig() (d_safe 0.10,
// left<->right gripper bodies 0.01 so the fingers may nearly touch). The
// finger bodies are posed from --gripper-l/--gripper-r exactly like the
// teleop node's apply_gripper_sync().
//
// Targets are the EE sites (left_gripper_site / right_gripper_site) in the
// model's world frame (= base_link), quaternions w x y z. An omitted target
// holds that EE where the start pose puts it.
//
// The trajectory is the solver's iteration path (one qpos per solveStep,
// joint-velocity-limited), not a time-parameterised motion. After the teleop
// solve a "polish" phase (null-space off, arm-fold pull weak, collision terms
// unchanged) brings a fixed target in to ~0.2 mm; --no-polish skips it.
//
//   ffw_ik_traj --joints "arm_l_joint1=0.04,arm_l_joint2=0.96,..."
//               --target-r "0.45 -0.1 0.9 0 0.707 0 0.707" --frozen head,lift
//   ffw_ik_traj --serve        # one JSON request per stdin line, one reply per line
//

#include "ffw_ik_solver.h"
#include "teleop_solver_config.hpp"

#include <Eigen/Dense>
#include <mujoco/mujoco.h>
#include <nlohmann/json.hpp>

#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace {

constexpr double kGripperLMin = 0.0;
constexpr double kGripperLMax = 1.2;
constexpr double kGripperRMin = 0.175;
constexpr double kGripperRMax = 1.2;
// Arm-fold attractor weight kept in the polish phase: a weak pull so the elbow
// still prefers folding. Its EE bias is linear in the weight: 0.001 leaves
// <= 0.2 mm on the peg-hole resets (teleop's 0.025 leaves ~2.5 mm).
constexpr double kPolishArmFoldWeight = 0.001;

void usage() {
  std::fprintf(stderr, R"(usage: ffw_ik_traj [options]
  --model PATH          IK scene (default: $FFW_IK_MODEL, else <exe>/../ffw_collision_checker/
                        3rd_party/robotis_ffw/scene_inverse_kinematic.xml)
  --joints "n=v,..."    start joint positions by name (missing joints = 0)
  --q "v v ..."         start qpos in model order (see --list-joints); overrides --joints
  --gripper-l V         left gripper_l_joint1 [rad] for the finger geoms (default 1.1)
  --gripper-r V         right gripper_r_joint1 [rad] (default 1.1)
  --target-l "x y z qw qx qy qz"   left_gripper_site goal (omit = hold)
  --target-r "x y z qw qx qy qz"   right_gripper_site goal (omit = hold)
  --position-only       track position only (orientation free)
  --frozen a,b          joint-name substrings frozen in the QP (default "head")
  --left-weight W       left arm task weight (0 = left arm not driven, default 1)
  --right-weight W      right arm task weight (default 1)
  --max-steps N         solver iterations (default 300)
  --tolerance E         convergence error (default teleop 2.5e-3)
  --margin D            global d_safe [m] (default teleop 0.10)
  --polish-steps N      after the teleop solve, up to N more steps with the null-space
                        off and a weak arm-fold pull (collision unchanged) so a fixed
                        target is met to --polish-tolerance (default 300, 2e-4)
  --polish-arm-fold-weight W   arm-fold weight in the polish phase (default 0.001,
                        <= 0.2 mm EE bias; 0 = exact, 0.025 = teleop)
  --no-polish           teleop solve only (stops ~2-4 mm short of a fixed target)
  --arm-fold-weight W   arm-fold attractor weight in the main phase (teleop 0.025)
  --nullspace-weight W, --inertia-weight W, --damping W, --step-size S
                        main-phase SolverConfig overrides
  --pair-margin a,b,D   per-pair d_safe by body-name prefix (repeatable;
                        replaces the default gripper_l_,gripper_r_,0.01)
  --no-pair-margins     no per-pair overrides (fingers keep the global d_safe)
  --stride K            emit every K-th trajectory point (the last is always kept)
  --list-joints         print the joint names (qpos order) and exit
  --serve               JSON-lines mode: each stdin line is a request object with
                        the same keys (joints, q, gripper_l, gripper_r, target_l,
                        target_r, position_only, frozen, left_weight, right_weight,
                        max_steps, tolerance, margin, pair_margins, stride,
                        polish_steps, polish_tolerance, polish_arm_fold_weight, arm_fold_weight,
                        nullspace_weight, inertia_weight, damping, step_size)
)");
}

std::string exeDir() {
  char buf[4096];
  ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
  if (n <= 0) return ".";
  buf[n] = '\0';
  std::string p(buf);
  return p.substr(0, p.find_last_of('/'));
}

std::vector<double> parseNumbers(const std::string &s) {
  std::string t = s;
  for (char &c : t)
    if (c == ',') c = ' ';
  std::istringstream is(t);
  std::vector<double> v;
  double x;
  while (is >> x) v.push_back(x);
  if (!is.eof()) throw std::runtime_error("bad number list: '" + s + "'");
  return v;
}

std::vector<std::string> splitComma(const std::string &s) {
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ','))
    if (!item.empty()) out.push_back(item);
  return out;
}

json parseJointsArg(const std::string &s) {
  json j = json::object();
  for (const auto &kv : splitComma(s)) {
    auto eq = kv.find('=');
    if (eq == std::string::npos) throw std::runtime_error("bad --joints entry: '" + kv + "'");
    j[kv.substr(0, eq)] = std::stod(kv.substr(eq + 1));
  }
  return j;
}

json parsePairMargin(const std::string &s) {
  auto parts = splitComma(s);
  if (parts.size() != 3) throw std::runtime_error("bad --pair-margin: '" + s + "' (want a,b,D)");
  return json::array({parts[0], parts[1], std::stod(parts[2])});
}

// apply_gripper_sync() of ffw_ik_solver_teleop: the model welds the fingers,
// so their body_quat carries the gripper angle.
void applyGripper(mjModel *m, char side, double pos) {
  const std::string pre = std::string("gripper_") + side + "_rh_p12_rn_";
  const Eigen::Quaterniond q0(0.0, 0.0, 1.0, 0.0);
  auto set = [&](const char *finger, const Eigen::Quaterniond &q) {
    int id = mj_name2id(m, mjOBJ_BODY, (pre + finger).c_str());
    if (id < 0) return;
    m->body_quat[4 * id + 0] = q.w();
    m->body_quat[4 * id + 1] = q.x();
    m->body_quat[4 * id + 2] = q.y();
    m->body_quat[4 * id + 3] = q.z();
  };
  const Eigen::Vector3d x = Eigen::Vector3d::UnitX();
  set("r1", q0 * Eigen::Quaterniond(Eigen::AngleAxisd(pos, x)));
  set("r2", Eigen::Quaterniond(Eigen::AngleAxisd(-pos, x)));
  set("l1", q0 * Eigen::Quaterniond(Eigen::AngleAxisd(-pos, x)));
  set("l2", Eigen::Quaterniond(Eigen::AngleAxisd(pos, x)));
}

Eigen::Isometry3d sitePose(const mjData *d, int site) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Map<const Eigen::Vector3d>(d->site_xpos + 3 * site);
  T.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(d->site_xmat + 9 * site);
  return T;
}

json poseJson(const Eigen::Isometry3d &T) {
  Eigen::Quaterniond q(T.rotation());
  q.normalize();
  const auto &p = T.translation();
  return json::array({p.x(), p.y(), p.z(), q.w(), q.x(), q.y(), q.z()});
}

Eigen::Isometry3d poseFrom(const json &v) {
  std::vector<double> a = v.is_string() ? parseNumbers(v.get<std::string>()) : v.get<std::vector<double>>();
  if (a.size() != 7) throw std::runtime_error("a target needs 7 numbers: x y z qw qx qy qz");
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(a[0], a[1], a[2]);
  Eigen::Quaterniond q(a[3], a[4], a[5], a[6]);
  if (q.norm() < 1e-9) throw std::runtime_error("zero target quaternion");
  T.linear() = q.normalized().toRotationMatrix();
  return T;
}

class Runner {
public:
  explicit Runner(const std::string &xml) {
    char err[1000] = "";
    m_ = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
    if (!m_) throw std::runtime_error(std::string("MuJoCo load error: ") + err);
    d_ = mj_makeData(m_);
    site_l_ = mj_name2id(m_, mjOBJ_SITE, "left_gripper_site");
    site_r_ = mj_name2id(m_, mjOBJ_SITE, "right_gripper_site");
    if (site_l_ < 0 || site_r_ < 0) throw std::runtime_error("model has no left/right_gripper_site");
    for (int j = 0; j < m_->njnt; ++j) {
      const char *n = mj_id2name(m_, mjOBJ_JOINT, j);
      names_.push_back(n ? n : "");
    }
  }
  ~Runner() {
    mj_deleteData(d_);
    mj_deleteModel(m_);
  }

  json jointNames() const { return names_; }

  json run(const json &req) {
    // --- start state ---------------------------------------------------
    mj_resetData(m_, d_);
    if (req.contains("q")) {
      std::vector<double> q = req["q"].is_string() ? parseNumbers(req["q"].get<std::string>())
                                                   : req["q"].get<std::vector<double>>();
      if ((int)q.size() != m_->nq)
        throw std::runtime_error("q has " + std::to_string(q.size()) + " values, model nq = " +
                                 std::to_string(m_->nq));
      for (int i = 0; i < m_->nq; ++i) d_->qpos[i] = q[i];
    } else if (req.contains("joints")) {
      for (auto it = req["joints"].begin(); it != req["joints"].end(); ++it) {
        int id = mj_name2id(m_, mjOBJ_JOINT, it.key().c_str());
        if (id < 0) {
          // gripper joints are not in the IK model; take them as finger angles
          if (it.key() == "gripper_l_joint1" || it.key() == "gripper_r_joint1") continue;
          throw std::runtime_error("unknown joint '" + it.key() + "'");
        }
        d_->qpos[m_->jnt_qposadr[id]] = it.value().get<double>();
      }
    }
    double gl = req.value("gripper_l", 1.1), gr = req.value("gripper_r", 1.1);
    if (req.contains("joints")) {
      gl = req["joints"].value("gripper_l_joint1", gl);
      gr = req["joints"].value("gripper_r_joint1", gr);
    }
    gl = std::clamp(gl, kGripperLMin, kGripperLMax);
    gr = std::clamp(gr, kGripperRMin, kGripperRMax);
    applyGripper(m_, 'l', gl);
    applyGripper(m_, 'r', gr);
    mj_fwdPosition(m_, d_);

    const Eigen::Isometry3d start_l = sitePose(d_, site_l_), start_r = sitePose(d_, site_r_);
    const Eigen::Isometry3d target_l = req.contains("target_l") ? poseFrom(req["target_l"]) : start_l;
    const Eigen::Isometry3d target_r = req.contains("target_r") ? poseFrom(req["target_r"]) : start_r;

    // --- solver config (teleop tuning + overrides) ---------------------
    ffw_ik::SolverConfig cfg = ffw_ik::teleopSolverConfig();
    ffw_ik::CollisionCostConfig col = ffw_ik::teleopCollisionConfig();
    cfg.max_steps = req.value("max_steps", 300);
    cfg.tolerance = req.value("tolerance", cfg.tolerance);
    cfg.left_weight_scale = req.value("left_weight", 1.0);
    cfg.right_weight_scale = req.value("right_weight", 1.0);
    cfg.track_orientation = !req.value("position_only", false);
    if (req.contains("frozen")) {
      cfg.frozen_joints = req["frozen"].is_string()
                              ? splitComma(req["frozen"].get<std::string>())
                              : req["frozen"].get<std::vector<std::string>>();
    }
    cfg.nullspace_weight = req.value("nullspace_weight", cfg.nullspace_weight);
    cfg.inertia_weight = req.value("inertia_weight", cfg.inertia_weight);
    cfg.damping = req.value("damping", cfg.damping);
    cfg.step_size = req.value("step_size", cfg.step_size);
    col.collision_margin = req.value("margin", col.collision_margin);
    col.arm_dist_weight = req.value("arm_fold_weight", col.arm_dist_weight);
    if (req.contains("pair_margins")) {
      col.pair_margins.clear();
      for (const auto &pm : req["pair_margins"])
        col.pair_margins.push_back({pm.at(0).get<std::string>(), pm.at(1).get<std::string>(),
                                    pm.at(2).get<double>()});
    }
    const int stride = std::max(1, req.value("stride", 1));

    // --- solve (IKSolver::solve, keeping each step's diagnostics) -------
    // Phase "main" = the teleop solver as is. Its arm-fold attractor (and the
    // null-space injection) pull against the EE task, so it settles ~2-4 mm
    // off a fixed target (teleop closes that loop on the measured pose).
    // Phase "polish" continues from there with the null-space off and the
    // arm-fold pull weak (polish_arm_fold_weight) -- collision terms unchanged --
    // down to polish_tolerance.
    const int polish_steps = req.value("polish_steps", 300);
    ffw_ik::SolverConfig pcfg = cfg;
    ffw_ik::CollisionCostConfig pcol = col;
    pcfg.nullspace_weight = 0.0;
    pcfg.tolerance = req.value("polish_tolerance", 2e-4);
    pcol.arm_dist_weight = req.value("polish_arm_fold_weight", kPolishArmFoldWeight);

    ffw_ik::IKSolver solver(m_);
    json traj = json::array(), errs = json::array(), dists = json::array();
    ffw_ik::StepResult r;
    int steps = 0, main_steps = 0;
    auto runPhase = [&](const ffw_ik::SolverConfig &c, const ffw_ik::CollisionCostConfig &cc, int max_steps) {
      std::deque<double> err_hist, dist_hist;
      for (int step = 0; step < max_steps; ++step) {
        r = solver.solveStep(d_, target_l, target_r, c, cc, err_hist, dist_hist);
        bool done = r.converged || r.early_converged || r.stalled || step + 1 == max_steps;
        if (steps % stride == 0 || done) {
          traj.push_back(std::vector<double>(d_->qpos, d_->qpos + m_->nq));
          errs.push_back(r.error);
          dists.push_back(std::isfinite(r.min_dist) ? r.min_dist : 0.30);
        }
        ++steps;
        if (done) break;
      }
    };
    runPhase(cfg, col, cfg.max_steps);
    main_steps = steps;
    const bool main_converged = r.converged;
    if (polish_steps > 0 && !(r.converged && r.error < pcfg.tolerance)) runPhase(pcfg, pcol, polish_steps);
    mj_fwdPosition(m_, d_);

    // --- final pose report ---------------------------------------------
    ffw_ik::ContactResult contacts;
    solver.computeContacts(d_, std::max(1, d_->ncon), contacts, &col);
    json closest = json::array();
    for (size_t i = 0; i < contacts.closest.size() && i < 5; ++i) {
      const auto &c = contacts.closest[i];
      const char *b1 = mj_id2name(m_, mjOBJ_BODY, c.body1);
      const char *b2 = mj_id2name(m_, mjOBJ_BODY, c.body2);
      closest.push_back({{"body1", b1 ? b1 : ""}, {"body2", b2 ? b2 : ""},
                         {"dist", c.dist}, {"d_safe", c.margin}});
    }
    const Eigen::Isometry3d ee_l = sitePose(d_, site_l_), ee_r = sitePose(d_, site_r_);
    auto posErr = [](const Eigen::Isometry3d &a, const Eigen::Isometry3d &b) {
      return (a.translation() - b.translation()).norm();
    };
    auto rotErr = [](const Eigen::Isometry3d &a, const Eigen::Isometry3d &b) {
      return Eigen::AngleAxisd(a.rotation().transpose() * b.rotation()).angle();
    };
    json qmap = json::object();
    for (int j = 0; j < m_->njnt; ++j) qmap[names_[j]] = d_->qpos[m_->jnt_qposadr[j]];

    double min_dist = contacts.closest.empty() ? 0.30 : contacts.closest.front().dist;
    return {
        {"ok", true},
        {"joint_names", names_},
        {"trajectory", traj},
        {"error", errs},
        {"min_dist", dists},
        {"steps", steps},
        {"main_steps", main_steps},
        {"main_converged", main_converged},
        {"converged", r.converged},
        {"early_converged", r.early_converged},
        {"stalled", r.stalled},
        {"final",
         {{"q", qmap},
          {"ee_l", poseJson(ee_l)},
          {"ee_r", poseJson(ee_r)},
          {"pos_err_l", posErr(ee_l, target_l)},
          {"pos_err_r", posErr(ee_r, target_r)},
          {"rot_err_l", rotErr(ee_l, target_l)},
          {"rot_err_r", rotErr(ee_r, target_r)},
          {"error", r.error},
          {"min_dist", min_dist},
          {"in_collision", min_dist < 0.0},
          {"closest", closest}}},
        {"start", {{"ee_l", poseJson(start_l)}, {"ee_r", poseJson(start_r)}}},
        {"gripper", {gl, gr}},
    };
  }

private:
  mjModel *m_ = nullptr;
  mjData *d_ = nullptr;
  int site_l_ = -1, site_r_ = -1;
  std::vector<std::string> names_;
};

}  // namespace

// The solver library printf()s debug lines ([IK DEBUG] ...) to stdout: keep
// the real stdout for the JSON replies only and point fd 1 at stderr.
static FILE *g_out = stdout;

static void emit(const json &j) {
  std::fputs((j.dump() + "\n").c_str(), g_out);
  std::fflush(g_out);
}

int main(int argc, char **argv) {
  if (int fd = dup(STDOUT_FILENO); fd >= 0) {
    std::fflush(stdout);
    dup2(STDERR_FILENO, STDOUT_FILENO);
    if (FILE *f = fdopen(fd, "w")) g_out = f;
  }
  std::string model;
  if (const char *env = std::getenv("FFW_IK_MODEL")) model = env;
  if (model.empty()) {
    // kit layout (bin/ next to ffw_collision_checker/), then the source tree (build/ in the package)
    for (const char *rel : {"/../ffw_collision_checker/3rd_party/robotis_ffw/scene_inverse_kinematic.xml",
                            "/../3rd_party/robotis_ffw/scene_inverse_kinematic.xml"}) {
      model = exeDir() + rel;
      if (access(model.c_str(), R_OK) == 0) break;
    }
  }

  json req = json::object();
  json pair_margins = json::array();
  bool serve = false, list = false, custom_pairs = false;
  try {
    for (int i = 1; i < argc; ++i) {
      std::string a = argv[i];
      auto next = [&]() -> std::string {
        if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
        return argv[++i];
      };
      if (a == "-h" || a == "--help") { usage(); return 0; }
      else if (a == "--model") model = next();
      else if (a == "--joints") req["joints"] = parseJointsArg(next());
      else if (a == "--q") req["q"] = parseNumbers(next());
      else if (a == "--gripper-l") req["gripper_l"] = std::stod(next());
      else if (a == "--gripper-r") req["gripper_r"] = std::stod(next());
      else if (a == "--target-l") req["target_l"] = parseNumbers(next());
      else if (a == "--target-r") req["target_r"] = parseNumbers(next());
      else if (a == "--position-only") req["position_only"] = true;
      else if (a == "--frozen") req["frozen"] = splitComma(next());
      else if (a == "--left-weight") req["left_weight"] = std::stod(next());
      else if (a == "--right-weight") req["right_weight"] = std::stod(next());
      else if (a == "--max-steps") req["max_steps"] = std::stoi(next());
      else if (a == "--tolerance") req["tolerance"] = std::stod(next());
      else if (a == "--margin") req["margin"] = std::stod(next());
      else if (a == "--nullspace-weight") req["nullspace_weight"] = std::stod(next());
      else if (a == "--inertia-weight") req["inertia_weight"] = std::stod(next());
      else if (a == "--damping") req["damping"] = std::stod(next());
      else if (a == "--step-size") req["step_size"] = std::stod(next());
      else if (a == "--arm-fold-weight") req["arm_fold_weight"] = std::stod(next());
      else if (a == "--polish-steps") req["polish_steps"] = std::stoi(next());
      else if (a == "--polish-tolerance") req["polish_tolerance"] = std::stod(next());
      else if (a == "--no-polish") req["polish_steps"] = 0;
      else if (a == "--polish-arm-fold-weight") req["polish_arm_fold_weight"] = std::stod(next());
      else if (a == "--pair-margin") { pair_margins.push_back(parsePairMargin(next())); custom_pairs = true; }
      else if (a == "--no-pair-margins") custom_pairs = true;
      else if (a == "--stride") req["stride"] = std::stoi(next());
      else if (a == "--list-joints") list = true;
      else if (a == "--serve") serve = true;
      else throw std::runtime_error("unknown option " + a);
    }
    if (custom_pairs) req["pair_margins"] = pair_margins;

    Runner runner(model);
    if (list) {
      emit(runner.jointNames());
      return 0;
    }
    if (!serve) {
      emit(runner.run(req));
      return 0;
    }
    std::string line;
    while (std::getline(std::cin, line)) {
      if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
      json reply;
      try {
        reply = runner.run(json::parse(line));
      } catch (const std::exception &e) {
        reply = {{"ok", false}, {"error_message", e.what()}};
      }
      emit(reply);
    }
    return 0;
  } catch (const std::exception &e) {
    emit({{"ok", false}, {"error_message", e.what()}});
    std::fprintf(stderr, "ffw_ik_traj: %s\n", e.what());
    return 1;
  }
}
