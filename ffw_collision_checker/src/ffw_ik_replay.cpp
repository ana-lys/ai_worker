//
// ffw_ik_replay.cpp
//
// Offline replay of a recorded teleop session through the real
// ffw_ik::IKSolver (teleopSolverConfig / teleopCollisionConfig), one
// solveStep per recorded solver tick, to compare cost-term variants on the
// same start state and the same operator command.
//
// Input (made by a bag export script):
//   --start=<file>   "joint_name value" lines: the solver state at t0
//   --ticks=<file>   CSV: t, left target (xyz + wxyz), raw right command
//                    (xyz + wxyz), recorded right target (xyz + wxyz)
// The right target is rebuilt each tick from the RAW command with the
// teleop's leash (clip_leash_max_dist_m / clip_leash_max_angle_rad around
// the previous achieved pose), so a variant that tracks differently gets
// its own leash. The left target is the recorded one.
//
// Variant flags (defaults = the deployed teleop):
//   --fold=<arm_dist_weight>      (0.025)
//   --fold_barrier=<d0> --fold_scale=<s>  exponential fold barrier (0 = quadratic)
//   --fold_leak=<d> --fold_leak_scale=<s>  smooth projection leak for the fold term
//   --proj_damping=<lambda^2>     projector damping (1e-4)
//   --null=<nullspace_weight>     (1e-2)
//   --inertia=<inertia_weight>    (5e-3)   --actuator_inertia
//   --effort=<effort_weight>      (0)
//   --jchange=<joint_change_weight> (0)
//   --project                     (project secondary terms into the EE null space)
//   --collision_scale=<s>         (0.5)
//   --frozen=head,lift_joint      (lift locked, as on the robot)
//   --leash=0                     chase the recorded right target (no leash)
// Output: --out=<csv> per tick: t, right EE pos error (m), right EE rot
// error (rad), elbow (arm_r_link4) z, effort cost, min clearance, 14 arm q.
//

#include "ffw_ik_solver.h"
#include "teleop_solver_config.hpp"

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <deque>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

std::string arg(int argc, char **argv, const std::string &key, const std::string &def) {
  const std::string pre = "--" + key + "=";
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a.rfind(pre, 0) == 0) return a.substr(pre.size());
  }
  return def;
}

bool flag(int argc, char **argv, const std::string &key) {
  for (int i = 1; i < argc; ++i)
    if (std::string(argv[i]) == "--" + key) return true;
  return false;
}

Eigen::Isometry3d pose(const std::vector<double> &v, int o) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(v[o], v[o + 1], v[o + 2]);
  T.linear() = Eigen::Quaterniond(v[o + 3], v[o + 4], v[o + 5], v[o + 6]).normalized().toRotationMatrix();
  return T;
}

Eigen::Isometry3d sitePose(const mjData *d, int id) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(d->site_xpos[3 * id], d->site_xpos[3 * id + 1], d->site_xpos[3 * id + 2]);
  T.linear() = Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(d->site_xmat + 9 * id).cast<double>();
  return T;
}

// Teleop leash: the target may lead the achieved pose by at most max_d / max_a.
Eigen::Isometry3d leash(const Eigen::Isometry3d &raw, const Eigen::Isometry3d &ach,
                        double max_d, double max_a) {
  Eigen::Isometry3d T = raw;
  Eigen::Vector3d dp = raw.translation() - ach.translation();
  if (dp.norm() > max_d) T.translation() = ach.translation() + dp * (max_d / dp.norm());
  Eigen::AngleAxisd aa(raw.rotation() * ach.rotation().transpose());
  if (aa.angle() > max_a)
    T.linear() = Eigen::AngleAxisd(max_a, aa.axis()).toRotationMatrix() * ach.rotation();
  return T;
}

}  // namespace

int main(int argc, char **argv) {
  const std::string scene = arg(argc, argv, "scene", "scene_inverse_kinematic_smtm.xml");
  const std::string xml = ament_index_cpp::get_package_share_directory("ffw_collision_checker") +
                          "/3rd_party/robotis_ffw/" + scene;
  char err[1000];
  mjModel *m = mj_loadXML(xml.c_str(), nullptr, err, sizeof(err));
  if (!m) { std::cerr << "load error: " << err << "\n"; return 1; }
  mjData *d = mj_makeData(m);

  // Start state
  std::ifstream fs(arg(argc, argv, "start", "start_q.txt"));
  std::string name;
  double val;
  while (fs >> name >> val) {
    int j = mj_name2id(m, mjOBJ_JOINT, name.c_str());
    if (j >= 0) d->qpos[m->jnt_qposadr[j]] = val;
  }
  mj_fwdPosition(m, d);

  // Ticks
  std::ifstream ft(arg(argc, argv, "ticks", "ticks.csv"));
  std::string line;
  std::getline(ft, line);  // header
  std::vector<std::vector<double>> ticks;
  while (std::getline(ft, line)) {
    std::vector<double> v;
    std::stringstream ss(line);
    std::string c;
    while (std::getline(ss, c, ',')) v.push_back(std::stod(c));
    if (v.size() >= 22) ticks.push_back(v);
  }
  if (ticks.empty()) { std::cerr << "no ticks\n"; return 1; }

  // Config = deployed teleop + variant overrides
  ffw_ik::SolverConfig cfg = ffw_ik::teleopSolverConfig();
  ffw_ik::CollisionCostConfig col = ffw_ik::teleopCollisionConfig();
  const double cs = std::stod(arg(argc, argv, "collision_scale", "0.5"));
  col.collision_margin *= cs;
  for (auto &pm : col.pair_margins) pm.margin *= cs;
  col.arm_dist_weight = std::stod(arg(argc, argv, "fold", std::to_string(col.arm_dist_weight)));
  col.arm_fold_barrier_dist = std::stod(arg(argc, argv, "fold_barrier", std::to_string(col.arm_fold_barrier_dist)));
  col.arm_fold_barrier_scale = std::stod(arg(argc, argv, "fold_scale", std::to_string(col.arm_fold_barrier_scale)));
  col.arm_fold_leak_dist = std::stod(arg(argc, argv, "fold_leak", std::to_string(col.arm_fold_leak_dist)));
  col.arm_fold_leak_scale = std::stod(arg(argc, argv, "fold_leak_scale", std::to_string(col.arm_fold_leak_scale)));
  cfg.projection_damping = std::stod(arg(argc, argv, "proj_damping", "1e-4"));
  cfg.nullspace_weight = std::stod(arg(argc, argv, "null", std::to_string(cfg.nullspace_weight)));
  cfg.inertia_weight = std::stod(arg(argc, argv, "inertia", std::to_string(cfg.inertia_weight)));
  cfg.inertia_actuator_armature = flag(argc, argv, "actuator_inertia");
  cfg.effort_weight = std::stod(arg(argc, argv, "effort", "0"));
  cfg.joint_change_weight = std::stod(arg(argc, argv, "jchange", "0"));
  cfg.project_secondary = flag(argc, argv, "project") || (cfg.project_secondary && !flag(argc, argv, "no_project"));
  cfg.frozen_joints.clear();
  {
    std::stringstream ss(arg(argc, argv, "frozen", "head,lift_joint"));
    std::string f;
    while (std::getline(ss, f, ',')) if (!f.empty()) cfg.frozen_joints.push_back(f);
  }
  // teleop clip_leash defaults; --leash=0 chases the recorded target as-is
  // (the live teleop does that whenever its leash is not clipping).
  const bool use_leash = std::stod(arg(argc, argv, "leash", "1")) != 0.0;
  const double leash_d = 0.01, leash_a = 0.1;

  const int id_l = mj_name2id(m, mjOBJ_SITE, "left_gripper_site");
  const int id_r = mj_name2id(m, mjOBJ_SITE, "right_gripper_site");
  const int elbow = mj_name2id(m, mjOBJ_BODY, "arm_r_link4");
  std::vector<int> arm_q;
  for (const char *side : {"l", "r"})
    for (int k = 1; k <= 7; ++k) {
      std::string jn = std::string("arm_") + side + "_joint" + std::to_string(k);
      arm_q.push_back(m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, jn.c_str())]);
    }

  ffw_ik::IKSolver solver(m);
  std::deque<double> eh, dh;
  std::ofstream out(arg(argc, argv, "out", "replay.csv"));
  const int ua = mj_name2id(m, mjOBJ_SITE, "right_UA_site");
  const int ub = mj_name2id(m, mjOBJ_SITE, "right_UB_site");
  out << "t,pos_err,rot_err,elbow_z,effort,min_clear,fold_d,leak";
  for (const char *side : {"l", "r"})
    for (int k = 1; k <= 7; ++k) out << ",q_" << side << k;
  out << "\n";

  Eigen::Isometry3d prev_l = Eigen::Isometry3d::Identity(), prev_r = prev_l;
  for (const auto &v : ticks) {
    Eigen::Isometry3d tl = pose(v, 1);
    Eigen::Isometry3d raw_r = pose(v, 8);
    Eigen::Isometry3d tr = use_leash ? leash(raw_r, sitePose(d, id_r), leash_d, leash_a) : pose(v, 15);
    // As the teleop loop does: a moved target restarts the early-stop window,
    // otherwise a stall latched under an old target never releases.
    if (!tl.isApprox(prev_l, 1e-6) || !tr.isApprox(prev_r, 1e-6)) eh.clear();
    prev_l = tl;
    prev_r = tr;
    ffw_ik::StepResult res = solver.solveStep(d, tl, tr, cfg, col, eh, dh);
    (void)res;
    mj_fwdPosition(m, d);
    Eigen::Isometry3d ach = sitePose(d, id_r);
    double pe = (ach.translation() - raw_r.translation()).norm();
    double re = Eigen::AngleAxisd(raw_r.rotation() * ach.rotation().transpose()).angle();
    ffw_ik::ContactResult cr;
    solver.computeContacts(d, 5, cr, &col);
    double mc = cr.closest.empty() ? 1.0 : cr.closest.front().clearance();
    out << v[0] << "," << pe << "," << re << "," << d->xpos[3 * elbow + 2] << ","
        << solver.effortCost(d) << "," << mc << ","
        << (Eigen::Map<const Eigen::Matrix<mjtNum, 3, 1>>(d->site_xpos + 3 * ua) -
            Eigen::Map<const Eigen::Matrix<mjtNum, 3, 1>>(d->site_xpos + 3 * ub)).norm()
        << "," << solver.getLastFoldLeak();
    for (int a : arm_q) out << "," << d->qpos[a];
    out << "\n";
  }
  (void)id_l;
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
