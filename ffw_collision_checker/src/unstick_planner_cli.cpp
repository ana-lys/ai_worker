// unstick_planner_cli: run the native auto-unstick planner once on a pose file (validation / timing).
//   unstick_planner_cli scene.xml pose.txt l|r dx,dy,dz [vmax amax [gripper_speed m/s]]
// pose.txt: "joint_name value" lines (arms, lift, head ...). Prints kind, reach, tilt, timing, path summary.
#include "unstick_planner.hpp"
#include "teleop_solver_config.hpp"

#include <cstdio>
#include <fstream>
#include <sstream>

int main(int argc, char **argv) {
  if (argc < 5) {
    std::fprintf(stderr, "usage: %s scene.xml pose.txt l|r dx,dy,dz [vmax amax]\n", argv[0]);
    return 1;
  }
  char err[1000];
  mjModel *m = mj_loadXML(argv[1], nullptr, err, sizeof(err));
  if (!m) {
    std::fprintf(stderr, "load: %s\n", err);
    return 1;
  }
  std::vector<double> qpos(m->nq, 0.0);
  std::ifstream f(argv[2]);
  for (std::string n; f >> n;) {
    double v;
    f >> v;
    const int j = mj_name2id(m, mjOBJ_JOINT, n.c_str());
    if (j >= 0) qpos[m->jnt_qposadr[j]] = v;
  }
  ffw_unstick::Request r;
  r.arm = argv[3][0] == 'r' ? 1 : 0;
  std::stringstream ss(argv[4]);
  for (int k = 0; k < 3; ++k) {
    std::string t;
    std::getline(ss, t, ',');
    r.dir[k] = std::stod(t);
  }
  r.vmax = argc > 5 ? std::stod(argv[5]) : 2.0;
  r.amax = argc > 6 ? std::stod(argv[6]) : 6.0;
  for (int i = 0; i < 14; ++i) {
    const std::string n = std::string("arm_") + (i < 7 ? "l" : "r") + "_joint" + std::to_string(i % 7 + 1);
    r.q14[i] = qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, n.c_str())]];
  }
  r.lift = qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, "lift_joint")]];
  r.qpos = qpos;
  ffw_ik::CollisionCostConfig col = ffw_ik::teleopCollisionConfig();
  col.collision_margin *= 0.5;  // collision_scale 0.5 (the teleop default)
  for (auto &pm : col.pair_margins) pm.margin *= 0.5;
  ffw_unstick::Options opt;
  if (argc > 7) opt.gripper_speed = std::stod(argv[7]);
  ffw_unstick::Planner P(m, col, opt);
  std::string trace;
  const auto p = P.plan(r, &trace);
  // gripper displacement along the push at the end
  mjData *d = mj_makeData(m);
  const int site = mj_name2id(m, mjOBJ_SITE, r.arm ? "right_gripper_site" : "left_gripper_site");
  auto tip = [&](const ffw_unstick::Vec7 *q7) {
    std::copy(qpos.begin(), qpos.end(), d->qpos);
    for (int i = 0; q7 && i < 7; ++i)
      d->qpos[m->jnt_qposadr[mj_name2id(
          m, mjOBJ_JOINT, (std::string("arm_") + (r.arm ? "r" : "l") + "_joint" + std::to_string(i + 1)).c_str())]] =
          (*q7)[i];
    mj_kinematics(m, d);
    return Eigen::Vector3d(d->site_xpos[3 * site], d->site_xpos[3 * site + 1], d->site_xpos[3 * site + 2]);
  };
  const Eigen::Vector3d p0 = tip(nullptr), dv = r.dir.normalized();
  Eigen::Vector3d mv = Eigen::Vector3d::Zero();
  if (!p.X.empty()) mv = tip(&p.X.back()) - p0;
  double vmax = 0, amax = 0;
  for (size_t i = 1; i < p.X.size(); ++i) {
    vmax = std::max(vmax, ((p.X[i] - p.X[i - 1]) * 100).cwiseAbs().maxCoeff());
    if (i > 1) amax = std::max(amax, ((p.X[i] - 2 * p.X[i - 1] + p.X[i - 2]) * 1e4).cwiseAbs().maxCoeff());
  }
  std::printf("%s %c: %-11s in %.2fs  line %.0f cm, moved %.1f cm along, off-axis %.1f cm, tilt %.1f deg, %zu ticks "
              "(%.1f s: detour %.1f s + line %.1f s), vmax %.2f rad/s amax %.2f rad/s2\n  [%s]\n",
              argv[2], r.arm ? 'r' : 'l', p.kind.c_str(), p.solve_s, p.dist * 100, mv.dot(dv) * 100,
              (mv - mv.dot(dv) * dv).norm() * 100, p.tilt_deg, p.X.size(), p.X.size() / 100.0, p.nj / 100.0, (p.X.size() - p.nj) / 100.0, vmax, amax,
              trace.c_str());
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
