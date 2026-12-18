// Joint range overrides on a loaded MuJoCo model: "arm_r_joint5=-2.0:2.0;arm_l_joint5=-2.0:2.0" ("" = none).
// Used by the IK node and the shadow solver (same string) so both see the same limits; the actuators' own
// firmware limits stay the hard stop (j5: +-pi on the SG2).
#pragma once
#include <mujoco/mujoco.h>
#include <sstream>
#include <string>
#include <vector>

namespace ffw_ik {
inline std::vector<std::string> applyJointRangeOverride(mjModel *m, const std::string &spec) {
  std::vector<std::string> log;
  std::stringstream ss(spec);
  std::string item;
  while (std::getline(ss, item, ';')) {
    const auto eq = item.find('='), col = item.find(':', eq == std::string::npos ? 0 : eq);
    if (item.empty() || eq == std::string::npos || col == std::string::npos) continue;
    const std::string name = item.substr(0, eq);
    const int j = mj_name2id(m, mjOBJ_JOINT, name.c_str());
    if (j < 0) { log.push_back("unknown joint " + name); continue; }
    const double lo = std::stod(item.substr(eq + 1, col - eq - 1)), hi = std::stod(item.substr(col + 1));
    std::ostringstream o;
    o << name << ": " << m->jnt_range[2 * j] << ".." << m->jnt_range[2 * j + 1] << " -> " << lo << ".." << hi;
    m->jnt_range[2 * j] = lo;
    m->jnt_range[2 * j + 1] = hi;
    m->jnt_limited[j] = 1;
    log.push_back(o.str());
  }
  return log;
}
}  // namespace ffw_ik
