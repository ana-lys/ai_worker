#pragma once

// EE-goal clamping from a GoalConstraints message. Mirrors joy_hand.cpp's
// apply_ee_locks() / apply_limit_profile() / apply_global_limit_profile()
// (same RPY convention, same order) -- keep the two in sync.

#include <algorithm>
#include <array>
#include <cmath>

#include <Eigen/Geometry>

#include "ffw_collision_checker/msg/goal_constraints.hpp"

namespace ffw_ik {

// Extrinsic XYZ Euler: R = Rx(roll) * Ry(pitch) * Rz(yaw)
inline Eigen::Vector3d extractRpy(const Eigen::Matrix3d &R) {
  double pitch = std::asin(std::clamp(R(0, 2), -1.0, 1.0));
  double yaw = std::atan2(-R(0, 1), R(0, 0));
  double roll = std::atan2(-R(1, 2), R(2, 2));
  return Eigen::Vector3d(roll, pitch, yaw);
}

inline Eigen::Matrix3d rpyToMatrix(double roll, double pitch, double yaw) {
  return Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()).toRotationMatrix() *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix() *
         Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

inline void applyEeLocks(const ffw_collision_checker::msg::GoalConstraints &c,
                         Eigen::Isometry3d &goal) {
  if (!c.roll_locked && !c.pitch_locked && !c.yaw_locked) return;
  Eigen::Vector3d rpy = extractRpy(goal.linear());
  const double s = c.orientation_slack;
  if (c.roll_locked) rpy.x() = std::clamp(rpy.x(), c.locked_roll - s, c.locked_roll + s);
  if (c.pitch_locked) rpy.y() = std::clamp(rpy.y(), c.locked_pitch - s, c.locked_pitch + s);
  if (c.yaw_locked) rpy.z() = std::clamp(rpy.z(), c.locked_yaw - s, c.locked_yaw + s);
  goal.linear() = rpyToMatrix(rpy.x(), rpy.y(), rpy.z());
}

inline void clampToBox(const std::array<double, 12> &b, Eigen::Isometry3d &goal) {
  Eigen::Vector3d t = goal.translation();
  t.x() = std::clamp(t.x(), b[0], b[1]);
  t.y() = std::clamp(t.y(), b[2], b[3]);
  t.z() = std::clamp(t.z(), b[4], b[5]);
  goal.translation() = t;
  Eigen::Vector3d rpy = extractRpy(goal.linear());
  goal.linear() = rpyToMatrix(std::clamp(rpy.x(), b[6], b[7]),
                              std::clamp(rpy.y(), b[8], b[9]),
                              std::clamp(rpy.z(), b[10], b[11]));
}

// Locks, then local box, then global box (outermost envelope). The global
// box needs T_frame_from_goal (global_frame <- goal_frame); pass nullptr when
// that TF is unavailable to skip it, like joy_hand (fails open).
inline void applyGoalConstraints(const ffw_collision_checker::msg::GoalConstraints &c,
                                 const Eigen::Isometry3d *T_frame_from_goal,
                                 Eigen::Isometry3d &goal) {
  applyEeLocks(c, goal);
  if (c.local_active) clampToBox(c.local_bounds, goal);
  if (c.global_active && T_frame_from_goal) {
    Eigen::Isometry3d in_frame = (*T_frame_from_goal) * goal;
    clampToBox(c.global_bounds, in_frame);
    goal = T_frame_from_goal->inverse() * in_frame;
  }
}

}  // namespace ffw_ik
