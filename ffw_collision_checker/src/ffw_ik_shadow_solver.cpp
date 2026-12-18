// ffw_ik_shadow_solver: a second, passive IK solver running beside
// ffw_ik_solver_teleop (the primary). It answers one-shot "solve to these EE
// poses" queries on /ik_shadow/solve_ee_pose, seeded from the live robot
// /joint_states and mirroring every live setting that shapes the primary's
// solve:
//   - static solver/collision tuning   teleop_solver_config.hpp (compile time)
//   - frozen joints, arm weights       /ik_solver/live_state (primary, latched)
//   - EE locks, local/global boxes     /spacemouse/<arm>/goal_constraints
//                                      (joy_hand mappers, latched)
//   - dynamic obstacle                 /dynamic_obstacle_pose
// It publishes nothing and never commands the robot: its only output is the
// service response. Headless (no viewer).

#include "ffw_ik_solver.h"
#include "goal_constraints.hpp"
#include "teleop_solver_config.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <mujoco/mujoco.h>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "ffw_collision_checker/msg/goal_constraints.hpp"
#include "ffw_collision_checker/msg/solver_live_state.hpp"
#include "ffw_collision_checker/srv/solve_ee_pose.hpp"
#include "smtm_zones.hpp"
#include "joint_range_override.hpp"

using ffw_collision_checker::msg::GoalConstraints;
using ffw_collision_checker::msg::SolverLiveState;
using ffw_collision_checker::srv::SolveEePose;

namespace {

Eigen::Isometry3d poseToEigen(const geometry_msgs::msg::Pose &p) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  if (q.norm() < 1e-9) q = Eigen::Quaterniond::Identity();
  T.linear() = q.normalized().toRotationMatrix();
  return T;
}

geometry_msgs::msg::Pose eigenToPose(const Eigen::Isometry3d &T) {
  geometry_msgs::msg::Pose p;
  p.position.x = T.translation().x();
  p.position.y = T.translation().y();
  p.position.z = T.translation().z();
  Eigen::Quaterniond q(T.linear());
  p.orientation.w = q.w();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  return p;
}

Eigen::Isometry3d transformToEigen(const geometry_msgs::msg::TransformStamped &t) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(t.transform.translation.x, t.transform.translation.y,
                                    t.transform.translation.z);
  Eigen::Quaterniond q(t.transform.rotation.w, t.transform.rotation.x,
                       t.transform.rotation.y, t.transform.rotation.z);
  T.linear() = q.normalized().toRotationMatrix();
  return T;
}

bool poseChanged(const Eigen::Isometry3d &a, const Eigen::Isometry3d &b) {
  return (a.translation() - b.translation()).norm() > 1e-9 ||
         Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle() > 1e-9;
}

Eigen::Isometry3d interpolatePose(const Eigen::Isometry3d &a, const Eigen::Isometry3d &b,
                                  double t) {
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.translation() = (1.0 - t) * a.translation() + t * b.translation();
  out.linear() = Eigen::Quaterniond(a.linear())
                     .slerp(t, Eigen::Quaterniond(b.linear()))
                     .toRotationMatrix();
  return out;
}

// Resample a two-hand EE path to n poses evenly spaced by cumulative EE
// distance (|dp_left| + |dp_right| per step). Paths of n or fewer poses are
// returned as-is. A path with no translation at all (pure rotation) falls
// back to even spacing by step index.
void resamplePath(const std::vector<Eigen::Isometry3d> &left,
                  const std::vector<Eigen::Isometry3d> &right, size_t n,
                  std::vector<Eigen::Isometry3d> &out_l,
                  std::vector<Eigen::Isometry3d> &out_r) {
  const size_t N = left.size();
  if (N <= n || n < 2) {
    out_l = left;
    out_r = right;
    return;
  }
  std::vector<double> cum(N, 0.0);
  for (size_t i = 1; i < N; ++i) {
    cum[i] = cum[i - 1] +
             (left[i].translation() - left[i - 1].translation()).norm() +
             (right[i].translation() - right[i - 1].translation()).norm();
  }
  const bool by_index = cum.back() < 1e-9;
  if (by_index)
    for (size_t i = 0; i < N; ++i) cum[i] = static_cast<double>(i);

  out_l.clear();
  out_r.clear();
  size_t seg = 0;
  for (size_t k = 0; k < n; ++k) {
    const double s = cum.back() * static_cast<double>(k) / static_cast<double>(n - 1);
    while (seg + 2 < N && cum[seg + 1] < s) ++seg;
    const double len = cum[seg + 1] - cum[seg];
    const double t = len > 1e-12 ? std::clamp((s - cum[seg]) / len, 0.0, 1.0) : 0.0;
    out_l.push_back(interpolatePose(left[seg], left[seg + 1], t));
    out_r.push_back(interpolatePose(right[seg], right[seg + 1], t));
  }
}

Eigen::Isometry3d sitePose(const mjData *d, int site_id) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d::Map(d->site_xpos + 3 * site_id);
  T.linear() = Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
                   d->site_xmat + 9 * site_id).cast<double>();
  return T;
}

}  // namespace

class ShadowSolverNode : public rclcpp::Node {
public:
  ShadowSolverNode() : Node("ffw_ik_shadow_solver") {
    max_iterations_ = declare_parameter<int>("max_iterations", 500);
    // Refuse to solve from a stale seed (robot state feed stopped).
    joint_state_timeout_s_ = declare_parameter<double>("joint_state_timeout_s", 1.0);
    trajectory_samples_ = declare_parameter<int>("trajectory_samples", 20);
    // Unlike the primary, the shadow defaults to the most permissive model for
    // reachability queries: no finger bodies and the lowest collision margin.
    ik_scene_ = declare_parameter<std::string>("ik_scene", "scene_inverse_kinematic_no_finger.xml");
    // d_safe x collision_scale (global + every pair margin), clamped [0.2, 1.0]
    collision_scale_ = std::clamp(declare_parameter<double>("collision_scale", 0.2), 0.2, 1.0);
    // The solve is local (seeded from the live joints) and can stall against a
    // joint limit, e.g. the right shoulder roll at 0 when the target needs the
    // arm to cross the midline. If the live seed does not converge, retry from
    // up to `restarts` seeds = live posture with the requested arms' joints
    // perturbed uniformly by +-restart_spread_rad (inside their ranges); the
    // closest result wins (response seed_attempt, 0 = live seed).
    restarts_ = declare_parameter<int>("restarts", 8);
    restart_spread_rad_ = declare_parameter<double>("restart_spread_rad", 0.6);
    // Diagnostics: scale the costs that compete with the EE goal (1.0 = the
    // teleop values). Read per query, so `ros2 param set` takes effect on the
    // next solve. restarts / restart_spread_rad are re-read per query too.
    declare_parameter<double>("arm_dist_weight_scale", 1.0);
    declare_parameter<double>("nullspace_weight_scale", 1.0);
    declare_parameter<double>("inertia_weight_scale", 1.0);
    declare_parameter<double>("step_size", 0.0);   // > 0 overrides teleopSolverConfig's step_size
    // > 0 overrides teleopSolverConfig's tolerance (5 mm); match the primary's ik_tolerance (smtm: 0.0001 m)
    declare_parameter<double>("tolerance", 0.0);
    declare_parameter<double>("ori_weight_scale", 1.0);
    // same joint-limit room as the IK node (ffw_ik_solver_teleop limit_room_*), so its predictions match the arm
    declare_parameter<double>("limit_room_weight", 0.2);
    declare_parameter<double>("limit_room_band", 0.35);
    declare_parameter<double>("limit_room_step", 0.003);

    // Same MuJoCo model as the primary (see ffw_ik_solver_teleop main()).
    const std::string xml_path =
        ament_index_cpp::get_package_share_directory("ffw_collision_checker") +
        "/3rd_party/robotis_ffw/" + ik_scene_;
    char error[1000];
    m_ = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
    if (!m_) throw std::runtime_error(std::string("MuJoCo load error: ") + error);
    d_ = mj_makeData(m_);
    left_site_ = mj_name2id(m_, mjOBJ_SITE, "left_gripper_site");
    right_site_ = mj_name2id(m_, mjOBJ_SITE, "right_gripper_site");
    obstacle_body_ = mj_name2id(m_, mjOBJ_BODY, "dynamic_obstacle");
    zone_geoms_ = smtm_zones::zoneGeoms(m_);
    // joint range overrides: the same string as the IK node's (else the shadow judges other limits)
    for (const auto &s : ffw_ik::applyJointRangeOverride(
             m_, declare_parameter<std::string>("joint_range_override", "")))
      RCLCPP_WARN(get_logger(), "[joint range] %s", s.c_str());

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    const auto latched = rclcpp::QoS(1).reliable().transient_local();

    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10, [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          // Merge by name: /joint_states may arrive split across publishers.
          for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i)
            joint_positions_[msg->name[i]] = msg->position[i];
          last_joint_state_time_ = now();
          joint_state_seen_ = true;
        });

    obstacle_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/dynamic_obstacle_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          obstacle_pose_ = msg->pose;
        });

    live_state_sub_ = create_subscription<SolverLiveState>(
        "/ik_solver/live_state", latched, [this](const SolverLiveState::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          live_state_ = *msg;
        });

    for (const std::string arm : {"left", "right"}) {
      constraint_subs_.push_back(create_subscription<GoalConstraints>(
          "/spacemouse/" + arm + "/goal_constraints", latched,
          [this, arm](const GoalConstraints::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mutex_);
            goal_constraints_[arm] = *msg;
          }));
    }

    solve_srv_ = create_service<SolveEePose>(
        "/ik_shadow/solve_ee_pose",
        [this](const std::shared_ptr<SolveEePose::Request> req,
               std::shared_ptr<SolveEePose::Response> res) { solve(*req, *res); });

    RCLCPP_INFO(get_logger(), "Shadow IK solver ready on /ik_shadow/solve_ee_pose (model %s, "
                "collision_scale %.2f, restarts %d x +-%.2f rad)",
                xml_path.c_str(), collision_scale_, restarts_, restart_spread_rad_);
  }

  ~ShadowSolverNode() override {
    if (d_) mj_deleteData(d_);
    if (m_) mj_deleteModel(m_);
  }

private:
  void solve(const SolveEePose::Request &req, SolveEePose::Response &res) {
    // Snapshot live inputs.
    std::map<std::string, double> joints;
    std::optional<geometry_msgs::msg::Pose> obstacle;
    std::optional<SolverLiveState> live;
    std::map<std::string, GoalConstraints> constraints;
    bool seen;
    rclcpp::Time last_js;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      joints = joint_positions_;
      obstacle = obstacle_pose_;
      live = live_state_;
      constraints = goal_constraints_;
      seen = joint_state_seen_;
      last_js = last_joint_state_time_;
    }

    if (!req.solve_left && !req.solve_right) {
      res.success = false;
      res.message = "Nothing to solve: set solve_left and/or solve_right";
      return;
    }
    for (size_t i = 0; i < req.seed.name.size() && i < req.seed.position.size(); ++i)
      joints[req.seed.name[i]] = req.seed.position[i];
    const bool full_seed = !req.seed.name.empty();  // caller-supplied seed: live joints only fill the gaps
    if (!seen && !full_seed) {
      res.success = false;
      res.message = "No /joint_states received yet";
      return;
    }
    // (last_js is only a valid ROS-clock time once a /joint_states arrived: subtracting it before throws)
    const double age = seen ? (now() - last_js).seconds() : 0.0;
    if (seen && !full_seed && age > joint_state_timeout_s_) {
      res.success = false;
      res.message = "/joint_states is stale (" + std::to_string(age) + " s old)";
      return;
    }

    // Seed from the live robot state.
    mju_zero(d_->qpos, m_->nq);
    mju_zero(d_->qvel, m_->nv);
    for (const auto &[name, pos] : joints) {
      int jid = mj_name2id(m_, mjOBJ_JOINT, name.c_str());
      if (jid >= 0) d_->qpos[m_->jnt_qposadr[jid]] = pos;
    }
    if (obstacle && obstacle_body_ >= 0 && m_->body_mocapid[obstacle_body_] >= 0) {
      const int mid = m_->body_mocapid[obstacle_body_];
      d_->mocap_pos[3 * mid + 0] = obstacle->position.x;
      d_->mocap_pos[3 * mid + 1] = obstacle->position.y;
      d_->mocap_pos[3 * mid + 2] = obstacle->position.z;
      Eigen::Quaterniond q(obstacle->orientation.w, obstacle->orientation.x,
                           obstacle->orientation.y, obstacle->orientation.z);
      if (std::abs(q.norm() - 1.0) >= 0.1) q = Eigen::Quaterniond::Identity();
      d_->mocap_quat[4 * mid + 0] = q.w();
      d_->mocap_quat[4 * mid + 1] = q.x();
      d_->mocap_quat[4 * mid + 2] = q.y();
      d_->mocap_quat[4 * mid + 3] = q.z();
    }
    // the primary's keep-out zones (placed from the live female row), so this solve avoids them the same way
    {
      std::vector<double> zb;
      if (live) zb.assign(live->zone_boxes.begin(), live->zone_boxes.end());
      smtm_zones::applyZones(m_, zone_geoms_, zb);
    }
    mj_fwdPosition(m_, d_);

    // Primary's live settings.
    ffw_ik::SolverConfig cfg = ffw_ik::teleopSolverConfig();
    // no per-step [IK DEBUG] prints: the executor's lock check asks this solver from far-off seeds, where every
    // step is a "HUGE JUMP" — printing them made each unreachable solve take seconds (12:11 run)
    cfg.debug_prints = false;
    ffw_ik::CollisionCostConfig col = ffw_ik::teleopCollisionConfig();
    restarts_ = get_parameter("restarts").as_int();
    restart_spread_rad_ = get_parameter("restart_spread_rad").as_double();
    col.arm_dist_weight *= get_parameter("arm_dist_weight_scale").as_double();
    cfg.nullspace_weight *= get_parameter("nullspace_weight_scale").as_double();
    cfg.inertia_weight *= get_parameter("inertia_weight_scale").as_double();
    if (get_parameter("step_size").as_double() > 0.0) cfg.step_size = get_parameter("step_size").as_double();
    if (get_parameter("tolerance").as_double() > 0.0) cfg.tolerance = get_parameter("tolerance").as_double();
    cfg.limit_room_weight = get_parameter("limit_room_weight").as_double();
    cfg.limit_room_band = get_parameter("limit_room_band").as_double();
    cfg.limit_room_step = get_parameter("limit_room_step").as_double();
    cfg.ori_weight *= get_parameter("ori_weight_scale").as_double();
    col.collision_margin *= collision_scale_;
    for (auto &pm : col.pair_margins) pm.margin *= collision_scale_;
    std::vector<std::string> notes;
    res.live_state_received = live.has_value();
    if (live) {
      cfg.frozen_joints = live->frozen_joints;
      cfg.left_weight_scale = live->left_weight_scale;
      cfg.right_weight_scale = live->right_weight_scale;
      if (req.solve_left && live->left_weight_scale == 0.0)
        notes.push_back("left arm is disabled in the primary (held)");
      if (req.solve_right && live->right_weight_scale == 0.0)
        notes.push_back("right arm is disabled in the primary (held)");
    } else {
      notes.push_back("no /ik_solver/live_state (primary not running?): defaults used");
    }

    // Goals: requested arms get the (constrained) target. An arm not
    // requested keeps its current pose as the goal with normal weight -- not
    // frozen -- so it compensates for shared-lift motion exactly like the
    // primary does for an arm with no new input.
    const Eigen::Isometry3d cur_l = sitePose(d_, left_site_);
    const Eigen::Isometry3d cur_r = sitePose(d_, right_site_);
    Eigen::Isometry3d goal_l = cur_l, goal_r = cur_r;
    res.left_clamped = false;
    res.right_clamped = false;
    if (req.solve_left) {
      const Eigen::Isometry3d raw = poseToEigen(req.left_target);
      goal_l = raw;
      if (!req.skip_goal_constraints) constrain("left", constraints, goal_l, notes);
      res.left_clamped = poseChanged(raw, goal_l);
    }
    if (req.solve_right) {
      const Eigen::Isometry3d raw = poseToEigen(req.right_target);
      goal_r = raw;
      if (!req.skip_goal_constraints) constrain("right", constraints, goal_r, notes);
      res.right_clamped = poseChanged(raw, goal_r);
    }

    // Fresh solver per attempt: IKSolver keeps nullspace phase / QP warm-start
    // state across steps, which would make answers depend on query history.
    const int max_iter = req.max_iterations > 0 ? req.max_iterations : max_iterations_;
    const std::vector<mjtNum> live_qpos(d_->qpos, d_->qpos + m_->nq);
    // closest-to-goal score of the current d_: position [m] + 0.05 x rotation [rad]
    auto score = [&]() {
      mj_kinematics(m_, d_);
      const Eigen::Isometry3d al = sitePose(d_, left_site_), ar = sitePose(d_, right_site_);
      double e = 0.0;
      if (req.solve_left)
        e += (goal_l.translation() - al.translation()).norm() +
             0.05 * Eigen::AngleAxisd(goal_l.linear().transpose() * al.linear()).angle();
      if (req.solve_right)
        e += (goal_r.translation() - ar.translation()).norm() +
             0.05 * Eigen::AngleAxisd(goal_r.linear().transpose() * ar.linear()).angle();
      return e;
    };
    // restart-perturbed joints: the requested arms' hinge joints that are not frozen
    std::vector<int> pert_joints;
    for (int j = 0; j < m_->njnt; ++j) {
      const char *nm = mj_id2name(m_, mjOBJ_JOINT, j);
      if (!nm || m_->jnt_type[j] != mjJNT_HINGE) continue;
      const std::string n(nm);
      const bool arm = (req.solve_left && n.rfind("arm_l_joint", 0) == 0) ||
                       (req.solve_right && n.rfind("arm_r_joint", 0) == 0);
      if (!arm) continue;
      if (std::find(cfg.frozen_joints.begin(), cfg.frozen_joints.end(), n) != cfg.frozen_joints.end())
        continue;
      pert_joints.push_back(j);
    }
    std::mt19937 rng(12345);
    std::uniform_real_distribution<double> U(-restart_spread_rad_, restart_spread_rad_);

    ffw_ik::StepResult step;
    std::vector<Eigen::Isometry3d> path_l, path_r;
    std::vector<mjtNum> best_qpos;
    double best_e = 1e9;
    int it = 0, best_attempt = 0;
    for (int attempt = 0; attempt <= std::max(0, restarts_); ++attempt) {
      std::copy(live_qpos.begin(), live_qpos.end(), d_->qpos);
      if (attempt > 0) {
        for (int j : pert_joints) {
          double q = d_->qpos[m_->jnt_qposadr[j]] + U(rng);
          if (m_->jnt_limited[j]) q = std::clamp(q, (double)m_->jnt_range[2 * j], (double)m_->jnt_range[2 * j + 1]);
          d_->qpos[m_->jnt_qposadr[j]] = q;
        }
      }
      mj_fwdPosition(m_, d_);
      ffw_ik::IKSolver solver(m_);
      std::deque<double> err_hist, dist_hist;
      std::vector<Eigen::Isometry3d> pl{sitePose(d_, left_site_)}, pr{sitePose(d_, right_site_)};
      ffw_ik::StepResult st;
      int k = 0;
      // Stop only on real convergence. The primary (disable_idle_sleep=true,
      // its default) keeps stepping every tick past early_converged/stalled,
      // so stopping on those would report a coarser answer than it reaches.
      for (; k < max_iter; ++k) {
        st = solver.solveStep(d_, goal_l, goal_r, cfg, col, err_hist, dist_hist);
        // solveStep's site poses predate its own qpos update; refresh them.
        mj_kinematics(m_, d_);
        pl.push_back(sitePose(d_, left_site_));
        pr.push_back(sitePose(d_, right_site_));
        if (st.converged) {
          ++k;
          break;
        }
      }
      const double e = score();
      if (attempt == 0 || e < best_e) {
        best_e = e;
        best_attempt = attempt;
        best_qpos.assign(d_->qpos, d_->qpos + m_->nq);
        step = st;
        it = k;
        path_l = pl;
        path_r = pr;
      }
      if (st.converged) break;
    }
    std::copy(best_qpos.begin(), best_qpos.end(), d_->qpos);
    res.seed_attempt = best_attempt;
    if (best_attempt > 0)
      notes.push_back("solved from restart seed " + std::to_string(best_attempt) +
                      " (live seed did not converge); the EE path starts at that seed");
    mj_fwdPosition(m_, d_);

    // Response.
    const Eigen::Isometry3d ach_l = sitePose(d_, left_site_);
    const Eigen::Isometry3d ach_r = sitePose(d_, right_site_);
    res.left_goal = eigenToPose(goal_l);
    res.right_goal = eigenToPose(goal_r);
    res.left_achieved = eigenToPose(ach_l);
    res.right_achieved = eigenToPose(ach_r);
    res.left_dist_to_goal = (goal_l.translation() - ach_l.translation()).norm();
    res.right_dist_to_goal = (goal_r.translation() - ach_r.translation()).norm();
    res.left_rot_to_goal = Eigen::AngleAxisd(goal_l.linear().transpose() * ach_l.linear()).angle();
    res.right_rot_to_goal = Eigen::AngleAxisd(goal_r.linear().transpose() * ach_r.linear()).angle();

    std::vector<Eigen::Isometry3d> traj_l, traj_r;
    resamplePath(path_l, path_r, static_cast<size_t>(std::max(trajectory_samples_, 2)),
                 traj_l, traj_r);
    for (const auto &T : traj_l) res.left_ee_trajectory.push_back(eigenToPose(T));
    for (const auto &T : traj_r) res.right_ee_trajectory.push_back(eigenToPose(T));
    res.min_collision_dist = step.min_dist;
    res.iterations = it;
    res.stalled = step.stalled;
    res.success = step.converged;

    res.solution.header.stamp = now();
    for (int j = 0; j < m_->njnt; ++j) {
      if (m_->jnt_type[j] != mjJNT_HINGE && m_->jnt_type[j] != mjJNT_SLIDE) continue;
      const char *name = mj_id2name(m_, mjOBJ_JOINT, j);
      if (!name) continue;
      res.solution.name.push_back(name);
      res.solution.position.push_back(d_->qpos[m_->jnt_qposadr[j]]);
    }

    std::string msg = step.converged ? "converged"
                      : std::string("not converged after ") + std::to_string(it) +
                            " iterations" + (step.stalled ? " (stalled)" : "");
    for (const auto &n : notes) msg += "; " + n;
    res.message = msg;
  }

  void constrain(const std::string &arm, const std::map<std::string, GoalConstraints> &all,
                 Eigen::Isometry3d &goal, std::vector<std::string> &notes) {
    auto it = all.find(arm);
    if (it == all.end()) {
      notes.push_back("no " + arm + " goal constraints (mapper not running?): unclamped");
      return;
    }
    const GoalConstraints &c = it->second;
    std::optional<Eigen::Isometry3d> T_frame_from_goal;
    if (c.global_active) {
      try {
        T_frame_from_goal = transformToEigen(tf_buffer_->lookupTransform(
            c.global_frame, c.goal_frame, tf2::TimePointZero, tf2::durationFromSec(0.05)));
      } catch (const tf2::TransformException &ex) {
        notes.push_back(arm + " global box skipped: TF " + c.goal_frame + " -> " +
                        c.global_frame + " unavailable");
      }
    }
    ffw_ik::applyGoalConstraints(c, T_frame_from_goal ? &*T_frame_from_goal : nullptr, goal);
  }

  mjModel *m_ = nullptr;
  mjData *d_ = nullptr;
  int left_site_ = -1, right_site_ = -1, obstacle_body_ = -1;
  int max_iterations_ = 500;
  std::string ik_scene_;
  double collision_scale_ = 0.2;
  int restarts_ = 8;
  double restart_spread_rad_ = 0.6;
  double joint_state_timeout_s_ = 1.0;
  int trajectory_samples_ = 20;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::mutex mutex_;
  std::map<std::string, double> joint_positions_;
  rclcpp::Time last_joint_state_time_;
  bool joint_state_seen_ = false;
  std::optional<geometry_msgs::msg::Pose> obstacle_pose_;
  std::optional<SolverLiveState> live_state_;
  std::vector<int> zone_geoms_;
  std::map<std::string, GoalConstraints> goal_constraints_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<SolverLiveState>::SharedPtr live_state_sub_;
  std::vector<rclcpp::Subscription<GoalConstraints>::SharedPtr> constraint_subs_;
  rclcpp::Service<SolveEePose>::SharedPtr solve_srv_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ShadowSolverNode>());
  rclcpp::shutdown();
  return 0;
}
