//
// ffw_ik_solver_test.cpp
//
// Stand-alone test driver for ffw_ik::IKSolver.
//
// Workflow (loops indefinitely until the viewer is closed):
//   1. Sample a random, collision-free joint pose as the IK goal.
//   2. Forward-compute the gripper site positions at that pose.
//   3. Run IK from the current robot state toward those EE targets.
//   4. Visualize the trajectory and print pass/fail.
//   5. Use the reached pose as the next starting state.
//

#include "ffw_ik_solver.h"
#include "teleop_solver_config.hpp"
#include "auto_unstick.hpp"
#include "unstick_planner.hpp"

#include <algorithm>
#include <atomic>
#include <iomanip>
#include <chrono>
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include <Eigen/Dense>
#include <GLFW/glfw3.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mujoco/mujoco.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "ffw_spacemouse_msgs/msg/left_control_override.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "ffw_collision_checker/srv/toggle_joint_group.hpp"
#include "ffw_collision_checker/srv/save_load_pose.hpp"
#include "ffw_collision_checker/msg/collision_debug.hpp"
#include "ffw_collision_checker/msg/solver_live_state.hpp"
#include "ffw_collision_checker/msg/solver_debug.hpp"
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <filesystem>
#include <functional>
#include <fstream>
#include <map>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

// ============================================================
// Minimal GLFW / MuJoCo viewer
// ============================================================

// Viewer dropdown menu (a click-only subset of ik_solver_cli.py). Pages are
// rebuilt from live state every frame by the provider set in main().
struct MenuItem {
  std::string label;
  int state = 0;                      // 0 neutral, 1 free/unlocked (green), 2 locked (red)
  std::string go;                     // non-empty: open this page
  std::function<std::string()> act;   // run on click; returns a status message
};
using MenuProvider = std::function<std::vector<MenuItem>(const std::string &page)>;

// mjv_moveCamera across MuJoCo versions: older releases take the scene (for
// its frustum scale), newer ones dropped that argument. Picked at compile time;
// cam is a template type so the branch not taken is never type-checked.
template <class S, class C>
auto moveCameraImpl(const mjModel *m, int a, mjtNum dx, mjtNum dy, S *scn, C *cam, int)
    -> decltype(mjv_moveCamera(m, a, dx, dy, scn, cam)) {
  mjv_moveCamera(m, a, dx, dy, scn, cam);
}
template <class S, class C>
void moveCameraImpl(const mjModel *m, int a, mjtNum dx, mjtNum dy, S *, C *cam, long) {
  mjv_moveCamera(m, a, dx, dy, cam);
}
inline void moveCamera(const mjModel *m, int a, mjtNum dx, mjtNum dy, mjvScene *scn, mjvCamera *cam) {
  moveCameraImpl(m, a, dx, dy, scn, cam, 0);
}

class SimpleViewer {
public:
  explicit SimpleViewer(mjModel *model) : m_(model) {
    if (!glfwInit()) {
      std::cerr << "[Viewer] GLFW init failed.\n";
      return;
    }

    window_ = glfwCreateWindow(1200, 900, "FFW IK Test", nullptr, nullptr);
    if (!window_) {
      std::cerr << "[Viewer] Window creation failed.\n";
      glfwTerminate();
      return;
    }
    glfwMakeContextCurrent(window_);
    // No vsync: a vsync'd swap blocks until the monitor refresh (60 Hz), which paced the whole control loop at
    // 60 Hz instead of 100 Hz (slower, laggier arm). The loop keeps its own 100 Hz clock below.
    glfwSwapInterval(0);

    mjv_defaultCamera(&cam_);
    cam_.distance = 2.0;
    cam_.azimuth = 0.0; // Changed from 180 to view from back
    cam_.elevation = -60.0;
    cam_.type = mjCAMERA_FREE;
    cam_.lookat[0] = 0.75;
    cam_.lookat[1] = 0.0;
    cam_.lookat[2] = 0.65;

    mjv_defaultCamera(&cam_top_);
    cam_top_.distance = 2.0;
    cam_top_.azimuth = 180.0;   // View from the front
    cam_top_.elevation = -15.0; // Straight on
    cam_top_.type = mjCAMERA_FREE;
    cam_top_.lookat[0] = 0.75;
    cam_top_.lookat[1] = 0.0;
    cam_top_.lookat[2] = 0.65;

    cam_home_ = cam_;
    cam_top_home_ = cam_top_;

    // Mouse control of both views (MuJoCo simulate conventions), applied to
    // the half the cursor was over when the button went down:
    //   left drag = rotate, right drag = pan, middle drag / wheel = zoom,
    //   shift = horizontal variant, Backspace = reset both views.
    glfwSetWindowUserPointer(window_, this);
    glfwSetMouseButtonCallback(window_, [](GLFWwindow *w, int button, int action, int) {
      static_cast<SimpleViewer *>(glfwGetWindowUserPointer(w))->onMouseButton(button, action);
    });
    glfwSetCursorPosCallback(window_, [](GLFWwindow *w, double x, double y) {
      static_cast<SimpleViewer *>(glfwGetWindowUserPointer(w))->onCursor(x, y);
    });
    glfwSetScrollCallback(window_, [](GLFWwindow *w, double, double dy) {
      static_cast<SimpleViewer *>(glfwGetWindowUserPointer(w))->onScroll(dy);
    });
    glfwSetKeyCallback(window_, [](GLFWwindow *w, int key, int, int act, int) {
      auto *v = static_cast<SimpleViewer *>(glfwGetWindowUserPointer(w));
      if (act == GLFW_PRESS && key == GLFW_KEY_ESCAPE && v->menu_open_) {
        v->menu_open_ = false;
        return;
      }
      if (act == GLFW_PRESS && key == GLFW_KEY_BACKSPACE) {
        v->cam_ = v->cam_home_;
        v->cam_top_ = v->cam_top_home_;
      }
    });

    mjv_defaultOption(&opt_);
    mjv_defaultScene(&scn_);
    mjr_defaultContext(&con_);
    mjv_makeScene(m_, &scn_, 2000);
    mjr_makeContext(m_, &con_, mjFONTSCALE_150);
    enabled_ = true;
  }

  ~SimpleViewer() {
    if (enabled_) {
      mjv_freeScene(&scn_);
      mjr_freeContext(&con_);
    }
    if (window_)
      glfwDestroyWindow(window_);
    glfwTerminate();
  }

  struct UnstickGauge {
    std::vector<Eigen::Vector3d> path;
    std::string text;
    double bar = 0;
    bool playing = false;
  } unstick_[2];
  bool unstick_on_ = false;

  void drawUnstickPaths() {
    const float orange[4] = {1.0f, 0.55f, 0.1f, 0.9f};
    for (const auto &G : unstick_)
      for (size_t i = 0; i + 1 < G.path.size() && scn_.ngeom < scn_.maxgeom; ++i) {
        mjtNum a[3] = {G.path[i].x(), G.path[i].y(), G.path[i].z()};
        mjtNum b[3] = {G.path[i + 1].x(), G.path[i + 1].y(), G.path[i + 1].z()};
        mjtNum sz[3] = {0, 0, 0}, mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        mjvGeom *g = &scn_.geoms[scn_.ngeom++];
        mjv_initGeom(g, mjGEOM_CAPSULE, sz, a, mat, orange);
        mjv_connector(g, mjGEOM_CAPSULE, 0.005, a, b);
      }
  }

  // bottom view looks from behind the robot: the left arm is on the left of the screen
  void drawUnstickGauges(const mjrRect &vp) {
    if (!unstick_on_) return;
    const int W = static_cast<int>(vp.width * 0.30), H = 16, y = has_wall_ ? 150 : 24;
    for (int a = 0; a < 2; ++a) {
      const UnstickGauge &G = unstick_[a];
      const int x = a == 0 ? 24 : vp.width - W - 24;
      const bool active = G.playing || G.bar > 0;
      const float c = active ? 0.9f : 0.5f;
      mjr_rectangle({x - 2, y - 2, W + 4, H + 4}, c, c, c, 1);
      mjr_rectangle({x, y, W, H}, 0.1f, 0.1f, 0.12f, 1);
      const int fill = static_cast<int>(W * std::clamp(G.bar, 0.0, 1.0));
      if (G.playing) mjr_rectangle({x, y, fill, H}, 1, 0.55f, 0.1f, 1);
      else mjr_rectangle({x, y, fill, H}, 1, 0.85f, 0.2f, 1);
      if (!G.playing) mjr_rectangle({x + W / 2 - 1, y - 6, 3, H + 12}, 1, 1, 1, 1);  // 1.0 s = search
      const mjrRect tr = {x, y + H + 6, W, 60};
      mjr_overlay(active ? mjFONT_BIG : mjFONT_NORMAL, a == 0 ? mjGRID_BOTTOMLEFT : mjGRID_BOTTOMRIGHT, tr,
                  G.text.c_str(), nullptr, &con_);
    }
  }

  void addCustomGeoms(mjData *d) {
    drawUnstickPaths();
    // 1. (Disabled) Orange skeleton overlay
    // The skeleton is no longer drawn so we can see the solid robot model instead.

    // 2. Draw target spheres and axes
    if (spheres_enabled_ && scn_.ngeom + 12 <= scn_.maxgeom) {
      if (!track_orientation_) {
        const mjtNum size[3] = {sphere_r_, sphere_r_, sphere_r_};
        const mjtNum mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};

        mjvGeom *gl = &scn_.geoms[scn_.ngeom++];
        mjv_initGeom(gl, mjGEOM_SPHERE, size, pos_l_, mat, rgba_);
        gl->category = mjCAT_DECOR;

        mjvGeom *gr = &scn_.geoms[scn_.ngeom++];
        mjv_initGeom(gr, mjGEOM_SPHERE, size, pos_r_, mat, rgba_);
        gr->category = mjCAT_DECOR;
      } else {
        drawAxes(pose_l_, 0.5f);
        drawAxes(pose_r_, 0.5f);

        int id_l = mj_name2id(m_, mjOBJ_SITE, "left_gripper_site");
        int id_r = mj_name2id(m_, mjOBJ_SITE, "right_gripper_site");
        if (id_l >= 0 && id_r >= 0) {
          Eigen::Isometry3d curr_l = Eigen::Isometry3d::Identity();
          Eigen::Isometry3d curr_r = Eigen::Isometry3d::Identity();
          curr_l.translation() = Eigen::Vector3d::Map(d->site_xpos + 3 * id_l);
          curr_r.translation() = Eigen::Vector3d::Map(d->site_xpos + 3 * id_r);
          curr_l.linear() =
              Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
                  d->site_xmat + 9 * id_l)
                  .cast<double>();
          curr_r.linear() =
              Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
                  d->site_xmat + 9 * id_r)
                  .cast<double>();
          drawAxes(curr_l, 1.0f);
          drawAxes(curr_r, 1.0f);
        }
      }
    }

    // 3. Draw collision spheres (small red spheres)
    for (const auto& ci : active_collisions_) {
        if (ci.dist > 0.155) continue; // Only draw if within collision margin
        if (scn_.ngeom + 2 > scn_.maxgeom) break;
        
        // Colour by how close the pair is to its hard block (clearance = dist - d_safe of that pair): solid red
        // within 5 mm of the block (or past it), blending to a small faint amber dot by 30 mm and beyond.
        const float u = static_cast<float>(std::clamp((ci.clearance() - 0.005) / 0.025, 0.0, 1.0));
        const mjtNum r = 0.02 - 0.008 * u;
        mjtNum size[3] = {r, r, r};
        mjtNum mat[9] = {1,0,0, 0,1,0, 0,0,1};
        float rgba[4] = {1.0f, 0.8f * u, 0.3f * u, 0.9f + (0.12f - 0.9f) * u};
        
        mjtNum p1[3] = {ci.p1.x(), ci.p1.y(), ci.p1.z()};
        mjvGeom *g1 = &scn_.geoms[scn_.ngeom++];
        mjv_initGeom(g1, mjGEOM_SPHERE, size, p1, mat, rgba);
        g1->category = mjCAT_DECOR;
        
        mjtNum p2[3] = {ci.p2.x(), ci.p2.y(), ci.p2.z()};
        mjvGeom *g2 = &scn_.geoms[scn_.ngeom++];
        mjv_initGeom(g2, mjGEOM_SPHERE, size, p2, mat, rgba);
        g2->category = mjCAT_DECOR;
    }

    // 4. Wall force arrows (right_wall scene): on the wall surface, pointing
    // into the wall, length 3 cm/N (min 2 cm so a touch is visible, max 40 cm).
    for (const WallForce *wf : {&wall_l_, &wall_r_}) {
      if (!wf->active || scn_.ngeom + 1 > scn_.maxgeom) continue;
      const double len = std::clamp(0.03 * wf->force_n, 0.02, 0.40);
      const Eigen::Vector3d tip = wf->at + len * wf->dir;
      const mjtNum from[3] = {wf->at.x(), wf->at.y(), wf->at.z()};
      const mjtNum to[3] = {tip.x(), tip.y(), tip.z()};
      const float rgba[4] = {1.0f, 0.85f, 0.0f, 1.0f};
      mjvGeom *g = &scn_.geoms[scn_.ngeom++];
      mjv_initGeom(g, mjGEOM_ARROW, nullptr, nullptr, nullptr, rgba);
      mjv_connector(g, mjGEOM_ARROW, 0.012, from, to);
      g->category = mjCAT_DECOR;
    }
  }

  struct WallForce {
    bool active = false;        // arm within d_safe + band of the wall
    Eigen::Vector3d at = Eigen::Vector3d::Zero();   // closest point on the wall
    Eigen::Vector3d dir = Eigen::Vector3d::Zero();  // unit, arm -> into wall
    double force_n = 0.0;
    double dist = 0.0;          // arm-to-wall distance (m)
  };

  void setWallForces(bool has_wall, const WallForce &l, const WallForce &r,
                     double k) {
    has_wall_ = has_wall;
    wall_l_ = l;
    wall_r_ = r;
    wall_k_ = k;
  }

  // Camera under the cursor: the window is split top (cam_top_) / bottom (cam_).
  mjvCamera *camAt(double y) {
    int w = 0, h = 0;
    glfwGetWindowSize(window_, &w, &h);
    return (y < h / 2.0) ? &cam_top_ : &cam_;
  }

  void setMenuProvider(MenuProvider p) { menu_provider_ = std::move(p); }
  // auto-unstick display, per arm (0 = left, 1 = right): planned gripper path + a horizontal gauge at the bottom
  // (stuck timer 0..2 s with the 1.0 s search mark, or plan progress while playing) with its status line.
  void setUnstickPath(int a, std::vector<Eigen::Vector3d> p) { unstick_[a].path = std::move(p); }
  void setUnstickGauge(int a, const std::string &text, double bar, bool playing) {
    unstick_[a].text = text;
    unstick_[a].bar = bar;
    unstick_[a].playing = playing;
    unstick_on_ = true;
  }

  // Window (cursor) coords -> framebuffer pixel coords, origin bottom-left.
  void cursorToFb(double x, double y, double &fx, double &fy) {
    int w = 1, h = 1, fw = 1, fh = 1;
    glfwGetWindowSize(window_, &w, &h);
    glfwGetFramebufferSize(window_, &fw, &fh);
    fx = x * fw / std::max(1, w);
    fy = (h - y) * fh / std::max(1, h);
  }
  static bool inRect(const mjrRect &r, double x, double y) {
    return x >= r.left && x < r.left + r.width && y >= r.bottom && y < r.bottom + r.height;
  }

  // Returns true when the click belonged to the menu (so no camera drag).
  bool menuClick(double cx, double cy) {
    double x, y;
    cursorToFb(cx, cy, x, y);
    if (inRect(menu_button_rect_, x, y)) {
      menu_open_ = !menu_open_;
      menu_page_ = "root";
      return true;
    }
    if (!menu_open_) return false;
    for (size_t i = 0; i < menu_rects_.size(); ++i) {
      if (!inRect(menu_rects_[i], x, y) || i >= menu_items_.size()) continue;
      const MenuItem &it = menu_items_[i];
      if (!it.go.empty()) {
        menu_page_ = it.go;
      } else if (it.act) {
        menu_status_ = it.act();
        menu_status_until_ = glfwGetTime() + 4.0;
      }
      return true;
    }
    menu_open_ = false;  // click outside closes the menu
    return true;
  }

  void onMouseButton(int button, int action) {
    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS) {
      double cx, cy;
      glfwGetCursorPos(window_, &cx, &cy);
      if (menuClick(cx, cy)) {
        btn_left_ = btn_right_ = btn_middle_ = false;
        drag_cam_ = nullptr;
        return;
      }
    }
    btn_left_ = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    btn_right_ = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    btn_middle_ = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
    glfwGetCursorPos(window_, &last_x_, &last_y_);
    if (btn_left_ || btn_right_ || btn_middle_)
      drag_cam_ = camAt(last_y_);  // keep the view under the press for the whole drag
  }

  void onCursor(double x, double y) {
    double dx = x - last_x_, dy = y - last_y_;
    last_x_ = x;
    last_y_ = y;
    if (!(btn_left_ || btn_right_ || btn_middle_) || !drag_cam_)
      return;
    int w = 0, h = 0;
    glfwGetWindowSize(window_, &w, &h);
    double vh = std::max(1, h / 2);  // each view is half the window tall
    bool shift = glfwGetKey(window_, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                 glfwGetKey(window_, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
    mjtMouse action;
    if (btn_right_)
      action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
    else if (btn_left_)
      action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
    else
      action = mjMOUSE_ZOOM;
    moveCamera(m_, action, dx / vh, dy / vh, &scn_, drag_cam_);
  }

  void onScroll(double dy) {
    double x = 0, y = 0;
    glfwGetCursorPos(window_, &x, &y);
    moveCamera(m_, mjMOUSE_ZOOM, 0, -0.05 * dy, &scn_, camAt(y));
  }

  bool render(mjData *d) {
    if (!enabled_)
      return true;
    glfwPollEvents();
    if (glfwWindowShouldClose(window_))
      return false;

    mjrRect vp_full = {0, 0, 0, 0};
    glfwGetFramebufferSize(window_, &vp_full.width, &vp_full.height);

    int h_half = vp_full.height / 2;
    mjrRect vp_top = {0, h_half, vp_full.width, vp_full.height - h_half};
    mjrRect vp_bot = {0, 0, vp_full.width, h_half};

    // --- Render Top View ---
    mjv_updateScene(m_, d, &opt_, nullptr, &cam_top_, mjCAT_ALL, &scn_);
    addCustomGeoms(d);
    mjr_render(vp_top, &scn_, &con_);

    // --- Render Bottom View ---
    mjv_updateScene(m_, d, &opt_, nullptr, &cam_, mjCAT_ALL, &scn_);
    addCustomGeoms(d);
    mjr_render(vp_bot, &scn_, &con_);

    // --- Overlay EE Positions ---
    int id_l = mj_name2id(m_, mjOBJ_SITE, "left_gripper_site");
    int id_r = mj_name2id(m_, mjOBJ_SITE, "right_gripper_site");
    if (id_l >= 0 && id_r >= 0) {
      char text_l[512];
      char text_r[512];
      char real_str_l[32];
      char real_str_r[32];
      Eigen::Vector3d rpy_l = extract_rpy(pose_l_.linear());
      Eigen::Vector3d rpy_r = extract_rpy(pose_r_.linear());
      const mjtNum *pl = d->site_xpos + 3 * id_l;
      const mjtNum *pr = d->site_xpos + 3 * id_r;
      // Clipped-target vs achieved (m, L1): the IK leash's tracking residual —
      // how far the clamped command is from where IK actually settled.
      double clip_ach_l = (pose_l_.translation() -
                           Eigen::Map<const Eigen::Vector3d>(pl)).cwiseAbs().sum();
      double clip_ach_r = (pose_r_.translation() -
                           Eigen::Map<const Eigen::Vector3d>(pr)).cwiseAbs().sum();
      // Real-robot EE vs IK-achieved (m, L1); "--" until /joint_states flows
      // (sim-only mode never fills it).
      if (real_valid_l_) {
        snprintf(real_str_l, sizeof(real_str_l), "%7.3f", real_err_l_);
      } else {
        snprintf(real_str_l, sizeof(real_str_l), "   --   ");
      }
      if (real_valid_r_) {
        snprintf(real_str_r, sizeof(real_str_r), "%7.3f", real_err_r_);
      } else {
        snprintf(real_str_r, sizeof(real_str_r), "   --   ");
      }
      snprintf(text_l, sizeof(text_l),
               "LEFT EE XYZ:\nX: %7.3f\nY: %7.3f\nZ: %7.3f\nRoll:  "
               "%7.3f\nPitch: %7.3f\nYaw:   %7.3f\n"
               "Clip-Ach L1: %7.3f\nReal-Ach L1: %s",
               pl[0], pl[1], pl[2], rpy_l[0], rpy_l[1], rpy_l[2],
               clip_ach_l, real_str_l);
      snprintf(text_r, sizeof(text_r),
               "RIGHT EE XYZ:\nX: %7.3f\nY: %7.3f\nZ: %7.3f\nRoll:  "
               "%7.3f\nPitch: %7.3f\nYaw:   %7.3f\n"
               "Clip-Ach L1: %7.3f\nReal-Ach L1: %s",
               pr[0], pr[1], pr[2], rpy_r[0], rpy_r[1], rpy_r[2],
               clip_ach_r, real_str_r);
      mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, vp_full, text_l, nullptr, &con_);   // small: the views stay visible
      mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, vp_full, text_r, nullptr, &con_);
    }

    if (has_wall_) {
      char wall_txt[256];
      auto fmt = [](const WallForce &w, char *buf, size_t n) {
        if (w.active) snprintf(buf, n, "%5.1f N (%3.0f mm)", w.force_n, 1000.0 * w.dist);
        else snprintf(buf, n, "   --");
      };
      char sl[64], sr[64];
      fmt(wall_l_, sl, sizeof(sl));
      fmt(wall_r_, sr, sizeof(sr));
      snprintf(wall_txt, sizeof(wall_txt),
               "WALL FORCE (K=%.0f N/m)\nL: %s\nR: %s", wall_k_, sl, sr);
      mjr_overlay(mjFONT_BIG, mjGRID_BOTTOMRIGHT, vp_full, wall_txt, nullptr, &con_);
    }

    drawUnstickGauges(vp_full);
    drawMenu(vp_full);
    glfwSwapBuffers(window_);
    return true;
  }

  void drawMenu(const mjrRect &vp) {
    if (!menu_provider_) return;
    const int rowh = con_.charHeight + 12;
    const int width = std::min(vp.width - 20, 34 * con_.charHeight / 2 + 40);
    const int left = (vp.width - width) / 2;
    int top = vp.height - 8;  // pixels from the bottom edge
    menu_button_rect_ = {left, top - rowh, width, rowh};
    mjr_label(menu_button_rect_, mjFONT_NORMAL, menu_open_ ? "IK menu  ^" : "IK menu  v",
              0.12f, 0.16f, 0.22f, 0.92f, 1.f, 1.f, 1.f, &con_);
    top -= rowh + 2;
    menu_rects_.clear();
    menu_items_.clear();
    if (menu_open_) {
      menu_items_ = menu_provider_(menu_page_);
      if (menu_page_ != "root") menu_items_.insert(menu_items_.begin(), MenuItem{"<  Back", 0, "root", nullptr});
      for (const auto &it : menu_items_) {
        mjrRect r{left, top - rowh, width, rowh};
        float br = 0.20f, bg = 0.22f, bb = 0.26f;            // neutral
        if (it.state == 1) { br = 0.10f; bg = 0.38f; bb = 0.20f; }  // free / unlocked
        if (it.state == 2) { br = 0.50f; bg = 0.12f; bb = 0.10f; }  // locked
        mjr_label(r, mjFONT_NORMAL, it.label.c_str(), br, bg, bb, 0.92f, 1.f, 1.f, 1.f, &con_);
        menu_rects_.push_back(r);
        top -= rowh + 1;
      }
    }
    if (!menu_status_.empty() && glfwGetTime() < menu_status_until_) {
      mjrRect r{left, top - rowh, width, rowh};
      mjr_label(r, mjFONT_NORMAL, menu_status_.c_str(), 0.f, 0.f, 0.f, 0.75f, 1.f, 0.9f, 0.4f, &con_);
    }
  }

  void drawAxes(const Eigen::Isometry3d &pose, float alpha) {
    if (scn_.ngeom + 3 > scn_.maxgeom)
      return;

    double length = 0.15;
    double radius = 0.008;
    mjtNum mat[9];
    Eigen::Map<Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>> mat_map(mat);
    mat_map = pose.linear().cast<mjtNum>();

    for (int i = 0; i < 3; ++i) {
      Eigen::Vector3d offset = Eigen::Vector3d::Zero();
      offset[i] = length / 2.0;
      Eigen::Vector3d center = pose.translation() + pose.linear() * offset;

      mjtNum cpos[3] = {center.x(), center.y(), center.z()};
      mjtNum size[3] = {radius, radius, radius};
      size[i] = length / 2.0;

      float rgba[4] = {0.f, 0.f, 0.f, alpha};
      rgba[i] = 1.0f; // RGB for XYZ

      mjvGeom *g = &scn_.geoms[scn_.ngeom++];
      mjv_initGeom(g, mjGEOM_BOX, size, cpos, mat, rgba);
      g->category = mjCAT_DECOR;
    }
  }

  void setGoalSpheres(const Eigen::Vector3d &l, const Eigen::Vector3d &r,
                      double diameter = 0.09, float fr = 1.0f, float fg = 0.65f,
                      float fb = 0.0f, float fa = 0.85f) {
    spheres_enabled_ = true;
    track_orientation_ = false;
    pos_l_[0] = l.x();
    pos_l_[1] = l.y();
    pos_l_[2] = l.z();

    pos_r_[0] = r.x();
    pos_r_[1] = r.y();
    pos_r_[2] = r.z();

    sphere_r_ = std::max(0.0, 0.5 * diameter);
    rgba_[0] = fr;
    rgba_[1] = fg;
    rgba_[2] = fb;
    rgba_[3] = fa;
  }

  void setCollisions(const std::vector<ffw_ik::ContactInfo>& contacts) {
      active_collisions_ = contacts;
  }


  void setGoalPose(const Eigen::Isometry3d &l, const Eigen::Isometry3d &r,
                   bool track_ori) {
    track_orientation_ = track_ori;
    if (!track_ori) {
      setGoalSpheres(l.translation(), r.translation());
    } else {
      pose_l_ = l;
      pose_r_ = r;
      spheres_enabled_ = true;
    }
  }

  void setRealEEError(double err_l, double err_r, bool valid_l, bool valid_r) {
    real_err_l_ = err_l;
    real_err_r_ = err_r;
    real_valid_l_ = valid_l;
    real_valid_r_ = valid_r;
  }

  bool enabled() const { return enabled_; }

  static Eigen::Vector3d extract_rpy(const Eigen::Matrix3d &R) {
    double pitch = std::asin(std::clamp(R(0, 2), -1.0, 1.0));
    double yaw = std::atan2(-R(0, 1), R(0, 0));
    double roll = std::atan2(-R(1, 2), R(2, 2));
    return Eigen::Vector3d(roll, pitch, yaw);
  }

private:
  mjModel *m_ = nullptr;
  GLFWwindow *window_ = nullptr;
  mjvCamera cam_;
  mjvCamera cam_top_;
  mjvCamera cam_home_;
  mjvCamera cam_top_home_;
  mjvCamera *drag_cam_ = nullptr;
  MenuProvider menu_provider_;
  bool menu_open_ = false;
  std::string menu_page_ = "root";
  std::vector<MenuItem> menu_items_;
  std::vector<mjrRect> menu_rects_;
  mjrRect menu_button_rect_{0, 0, 0, 0};
  std::string menu_status_;
  double menu_status_until_ = 0.0;
  bool btn_left_ = false, btn_right_ = false, btn_middle_ = false;
  double last_x_ = 0.0, last_y_ = 0.0;
  mjvOption opt_;
  mjvScene scn_;
  mjrContext con_;
  bool enabled_ = false;
  bool spheres_enabled_ = false;
  bool track_orientation_ = false;
  mjtNum pos_l_[3] = {};
  mjtNum pos_r_[3] = {};
  Eigen::Isometry3d pose_l_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d pose_r_ = Eigen::Isometry3d::Identity();
  mjtNum sphere_r_ = 0.045;
  float rgba_[4] = {1.f, 0.65f, 0.f, 0.85f};
  std::vector<ffw_ik::ContactInfo> active_collisions_;
  double real_err_l_ = std::numeric_limits<double>::quiet_NaN();
  double real_err_r_ = std::numeric_limits<double>::quiet_NaN();
  bool real_valid_l_ = false;
  bool real_valid_r_ = false;
  bool has_wall_ = false;
  WallForce wall_l_, wall_r_;
  double wall_k_ = 0.0;
};

struct PoseState {
  Eigen::Vector3d target_l_pos = Eigen::Vector3d::Zero();
  Eigen::Matrix3d target_l_rot = Eigen::Matrix3d::Identity();
  Eigen::Vector3d target_r_pos = Eigen::Vector3d::Zero();
  Eigen::Matrix3d target_r_rot = Eigen::Matrix3d::Identity();
  double gripper_l_pos = 0.0;
  double gripper_r_pos = 0.0;
  double head_joint1_pos = 0.0;
  double head_joint2_pos = 0.0;
};

using std::placeholders::_1;

class TeleopNode : public rclcpp::Node {
public:
  TeleopNode() : Node("ffw_ik_solver_teleop") {

    // Two goal-update functions (quest_teleop_plan §10 fix): the delta one
    // consumes spacemouse absolute goals as deltas (accum/rebase); the pose
    // one consumes quest absolute goals directly (no accum/rebase). joy_hand
    // publishes on whichever topic matches the current mode, so which function
    // runs is decided by which topic delivered the last goal.
    pose_sub_l_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/spacemouse/left/ee_target_pose", 10,
        std::bind(&TeleopNode::update_goal_delta_l, this, _1));

    pose_sub_r_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/spacemouse/right/ee_target_pose", 10,
        std::bind(&TeleopNode::update_goal_delta_r, this, _1));

    quest_pose_sub_l_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/quest/left/ee_target_pose", 10,
        std::bind(&TeleopNode::update_goal_pose_l, this, _1));

    quest_pose_sub_r_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/quest/right/ee_target_pose", 10,
        std::bind(&TeleopNode::update_goal_pose_r, this, _1));

    // Per-arm quest state feed (joy_hand publishes on every state change): lets
    // the leash pick 1.5cm during APPROACH vs 3cm in TRACK (§8b).
    quest_state_sub_l_ = this->create_subscription<std_msgs::msg::String>(
        "/quest/left/state", 10,
        std::bind(&TeleopNode::quest_state_cb_l, this, _1));

    quest_state_sub_r_ = this->create_subscription<std_msgs::msg::String>(
        "/quest/right/state", 10,
        std::bind(&TeleopNode::quest_state_cb_r, this, _1));

    // §11: live per-arm trigger feed — absolute gripper command in TRACK mode
    // (1 → close, 0 → open). Published every active quest tick by joy_hand.
    quest_trigger_sub_l_ = this->create_subscription<std_msgs::msg::Float32>(
        "/quest/left/trigger", 10,
        std::bind(&TeleopNode::quest_trigger_cb_l, this, _1));

    quest_trigger_sub_r_ = this->create_subscription<std_msgs::msg::Float32>(
        "/quest/right/trigger", 10,
        std::bind(&TeleopNode::quest_trigger_cb_r, this, _1));

    // Left Meta Quest controller override (quest_to_ros2.py): thumbstick Y
    // drives the right gripper's open/close velocity (update_grippers).
    left_ctrl_sub_ = this->create_subscription<ffw_spacemouse_msgs::msg::LeftControlOverride>(
        "/quest/left/control_override", 10,
        std::bind(&TeleopNode::left_ctrl_cb, this, _1));

    joy_sub_l_ = this->create_subscription<sensor_msgs::msg::Joy>(
        "/left/joy", 10, std::bind(&TeleopNode::joy_callback_l, this, _1));

    // auto-unstick: the mappers' shaped push (joy_hand /spacemouse/<arm>/push = [x, y, z, precision])
    for (int a = 0; a < 2; ++a) {
      push_sub_[a] = this->create_subscription<std_msgs::msg::Float64MultiArray>(
          std::string("/spacemouse/") + (a ? "right" : "left") + "/push", 10,
          [this, a](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            if (msg->data.size() < 4) return;
            std::lock_guard<std::mutex> lk(push_mutex_);
            push_[a] = Eigen::Vector3d(msg->data[0], msg->data[1], msg->data[2]);
            push_prec_[a] = msg->data[3] > 0.5;
            push_t_[a] = std::chrono::steady_clock::now();
          });
    }
    unstick_event_pub_ = this->create_publisher<std_msgs::msg::String>("/ik_solver/unstick_event", 10);
    unstick_status_pub_ = this->create_publisher<std_msgs::msg::String>("/ik_solver/unstick_status", 10);

    joy_sub_r_ = this->create_subscription<sensor_msgs::msg::Joy>(
        "/right/joy", 10, std::bind(&TeleopNode::joy_callback_r, this, _1));

    // hardware_mode=true  (default): subscribe to real robot /joint_states for
    // sync. hardware_mode=false (sim-only): drive MuJoCo internally only;
    // publish nothing to ROS.
    this->declare_parameter("hardware_mode", true);
    hardware_mode_ = this->get_parameter("hardware_mode").as_bool();

    // joy_lift=false: ignore the BASE-mode /left/joy z lift; teleop_core
    // (ffw_spacemouse) then shifts the goals itself (MARKER_TELEOP_PLAN D7).
    this->declare_parameter("joy_lift", true);
    joy_lift_ = this->get_parameter("joy_lift").as_bool();

    // Dynamic joint group locking
    this->declare_parameter<bool>("left_arm_enabled", true);
    this->declare_parameter<bool>("right_arm_enabled", true);
    this->declare_parameter<bool>("lift_enabled", true);
    // Optional per-joint hard locks at startup (exact joint names, e.g.
    // ["arm_l_joint3"]). Hard-locked joints get zero velocity bounds in the
    // QP, so the solver works around them. Toggle live via /teleop_locks.
    this->declare_parameter<std::vector<std::string>>("hard_locked_joints", std::vector<std::string>{"lift_joint"});  // lift locked by default
    this->declare_parameter<bool>("collision_debug", true);
    // right_wall scene only: virtual wall-force stiffness (N/m) applied to the
    // leash residual (clipped target - achieved EE) along the wall normal.
    this->declare_parameter<double>("wall_force_k", 1000.0);
    // §10 slow->fast debug: print target_l/achieved/error each 0.2s during quest
    this->declare_parameter<bool>("quest_debug_solver", false);
    // Idle-sleep debug: log ee_settled wake/sleep transitions and the
    // raw-vs-leashed target_l_/r_ gap at the moment solveStep resumes, so a
    // delay-then-jump report can be confirmed against this mechanism.
    this->declare_parameter<bool>("ee_sleep_debug", false);
    // Idle-sleep wake threshold (target_moved(), used to decide a real new
    // goal arrived vs. sensor jitter re-asserting an unchanged target).
    // Tunable rather than a hardcoded constant: joy_hand.cpp's cubic
    // SpaceMouse response curve heavily attenuates gentle input, so a small
    // but genuinely intentional nudge can produce a target delta smaller
    // than a fixed threshold -- silently failing to wake until the operator
    // pushes hard enough to cross it. Defaults match the previous hardcoded
    // values (1mm / ~0.29deg); lower them live (ros2 param set) while
    // watching ee_sleep_debug's wake logging to find the level that wakes on
    // real small input without waking on idle rest noise.
    this->declare_parameter<double>("ee_wake_pos_threshold_m", 1e-3);
    this->declare_parameter<double>("ee_wake_rot_threshold_rad", 5e-3);
    // Bypasses the idle-sleep skip entirely -- solveStep() runs every tick
    // regardless of ee_settled, as if idle-sleep didn't exist. Live-settable
    // (ros2 param set). Defaults to true: confirmed via repeated isolation
    // testing (toggling this off and on) that idle-sleep's res.stalled
    // plateau heuristic was causing a "stuck then jump" symptom during
    // ACTIVE, continuous SpaceMouse teleop, not just at rest -- the
    // recent-operator-activity gate added alongside this switch reduced but
    // did not fully eliminate it (the ~150ms window is likely still too
    // short for natural pauses between deliberate movements). Verified safe
    // to disable outright: ee_settled has no correctness dependents anywhere
    // else in this file, and continuous solveStep costs ~13% CPU on the
    // (idle, 16-core) machine this node runs on -- unrelated to the
    // Dynamixel/USB bus contention on the robot side, a completely separate
    // machine. Set to false to re-enable idle-sleep once a more complete fix
    // for res.stalled's plateau-under-continuous-input behavior exists.
    this->declare_parameter<bool>("disable_idle_sleep", true);
    // clip_target()'s leash bounds, previously hardcoded default args (1cm /
    // 0.1rad) at its only call site. Tunable so the leash itself can be
    // loosened (e.g. 10.0 / 10.0 to effectively disable it) as a second
    // isolation test, independent of idle-sleep: if achieved pose still
    // visibly holds-then-jumps with an enormous leash, the leash isn't the
    // cause either, and the actuation/hardware-execution path (ros2_control/
    // joint_trajectory_controller/dynamixel) becomes the next suspect.
    this->declare_parameter<double>("clip_leash_max_dist_m", 0.01);
    this->declare_parameter<double>("clip_leash_max_angle_rad", 0.1);
    // Collision safety-distance scale: every d_safe (teleopCollisionConfig's
    // global collision_margin and each pair margin) is multiplied by this,
    // clamped to [0.2, 1.0]. 1.0 = the configured distances (global 10 cm,
    // left/right grippers 1 cm); default 0.5 (5 cm / 5 mm); 0.2 lets links
    // come 5x closer. The barrier stays a hard wall. Live-settable.
    this->declare_parameter<double>("collision_scale", 0.5);
    // Adaptive step size (OFF by default = the fixed solver_cfg.step_size, 0.2): the
    // fraction of the way toward the target taken per tick, from the target's
    // distance to the achieved pose -- step_near at/below step_near_m (and
    // step_rot_near_rad), the config step_size at/above step_far_m (and
    // step_rot_far_rad), linear between; the smaller of the position and rotation
    // values wins. Small streamed goal increments (scripted pushes, RL deltas) are
    // then followed within ~1 tick instead of through a ~step_size low-pass; big
    // jumps keep today's smooth approach. Joint velocity limits and the collision
    // CBF still bound every step.
    this->declare_parameter<bool>("adaptive_step", false);
    this->declare_parameter<double>("step_near", 1.0);
    this->declare_parameter<double>("step_near_m", 0.002);
    this->declare_parameter<double>("step_far_m", 0.02);
    this->declare_parameter<double>("step_rot_near_rad", 0.035);
    this->declare_parameter<double>("step_rot_far_rad", 0.35);
    // IK convergence tolerance (weighted pose error, m): solveStep takes no step below it. -1 = the static
    // teleop config (2.5e-3), which is a 2.5 mm dead band; the sim found 1e-4 (0.1 mm) jitter-free.
    this->declare_parameter<double>("ik_tolerance", -1.0);
    // Continuous fine step (0 = off; when on it replaces adaptive_step): step = step_size + (fine_step -
    // step_size) * exp(-e / fine_radius), e = the larger arm's weighted pose error. No boundary; the per-tick
    // motion still grows with e as long as step_size >= (fine_step - step_size) / e^2. Sim: 0.8 / 0.005.
    this->declare_parameter<double>("fine_step", 0.0);
    this->declare_parameter<double>("fine_radius", 0.005);
    // Joint acceleration cap on the solver's step (rad/s^2, 0 = off): ONE factor for all arm joints, so the
    // gripper keeps its direction (a per-joint cap bends the path). Sim: 15.
    this->declare_parameter<double>("accel_limit", 0.0);
    // Auto-unstick (both arms): precision off, SpaceMouse pushed to the max, gripper not moving along it for
    // 1.0 s -> the native planner (unstick_planner.hpp, background threads) searches a detour / wrist tilt; at
    // 2.0 s the arm plays it while the other arm holds. Let go = cancel (it stops where it is). auto_unstick.hpp.
    this->declare_parameter<bool>("unstick_enabled", false);
    this->declare_parameter<int>("unstick_threads", 8);
    this->declare_parameter<double>("unstick_max_vel", 1.0);   // rad/s, the timed plan's joint speed limit
    this->declare_parameter<double>("unstick_max_acc", 2.0);   // rad/s^2

    // MuJoCo scene in 3rd_party/robotis_ffw/ that the solver and its viewer
    // load. scene_inverse_kinematic_no_finger.xml = the same model without the
    // 8 RH-P12-RN-A finger bodies (generate_no_finger.py); margins unchanged.
    // Default = the SG2 SMTM model (same as spacemouse_unified_teleop's robot_model:=smtm default), so running
    // the node on its own does not silently fall back to the bg2 scene.
    this->declare_parameter<std::string>("ik_scene", "scene_inverse_kinematic_smtm.xml");
    this->declare_parameter<std::string>("robot_model", "smtm");
    robot_model_ = this->get_parameter("robot_model").as_string();

    // Qpos-rail mode: "ee" (default) keeps spacemouse/quest control; "rail"
    // hands the tick to /qpos_rail with the collision correction on;
    // "rail_free" hands it the tick with the correction skipped entirely
    // (external controller trusted to already be safe). Launch-time default
    // here; runtime flip via either `ros2 param set` (below) or
    // /teleop_goal_source (near real_joint_sub_).
    this->declare_parameter<std::string>("goal_source", "ee");
    {
      GoalSource gs;
      if (parse_goal_source(this->get_parameter("goal_source").as_string(), gs)) {
        goal_source_ = gs;
      }
    }

    left_arm_enabled_ = true;
    right_arm_enabled_ = true;
    lift_enabled_ = true;
    collision_debug_ = true;
    quest_debug_solver_ = this->get_parameter("quest_debug_solver").as_bool();
    ee_sleep_debug_ = this->get_parameter("ee_sleep_debug").as_bool();
    ee_wake_pos_threshold_m_ = this->get_parameter("ee_wake_pos_threshold_m").as_double();
    ee_wake_rot_threshold_rad_ = this->get_parameter("ee_wake_rot_threshold_rad").as_double();
    disable_idle_sleep_ = this->get_parameter("disable_idle_sleep").as_bool();
    const std::vector<std::string> hard_locked_joints =
        this->get_parameter("hard_locked_joints").as_string_array();
    for (const auto &jname : hard_locked_joints) {
      if (!jname.empty() && std::find(frozen_joints_.begin(), frozen_joints_.end(), jname) == frozen_joints_.end()) {
        frozen_joints_.push_back(jname);
      }
    }
    clip_leash_max_dist_m_ = this->get_parameter("clip_leash_max_dist_m").as_double();
    clip_leash_max_angle_rad_ = this->get_parameter("clip_leash_max_angle_rad").as_double();
    collision_scale_ = std::clamp(this->get_parameter("collision_scale").as_double(), 0.2, 1.0);
    adaptive_step_ = this->get_parameter("adaptive_step").as_bool();
    step_near_ = this->get_parameter("step_near").as_double();
    step_near_m_ = this->get_parameter("step_near_m").as_double();
    step_far_m_ = this->get_parameter("step_far_m").as_double();
    step_rot_near_rad_ = this->get_parameter("step_rot_near_rad").as_double();
    step_rot_far_rad_ = this->get_parameter("step_rot_far_rad").as_double();
    ik_tolerance_ = this->get_parameter("ik_tolerance").as_double();
    fine_step_ = this->get_parameter("fine_step").as_double();
    fine_radius_ = this->get_parameter("fine_radius").as_double();
    accel_limit_ = this->get_parameter("accel_limit").as_double();

    parameter_callback_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &parameters) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto &param : parameters) {
            if (param.get_name() == "left_arm_enabled") {
              std::lock_guard<std::mutex> lock(pose_mutex_);
              left_arm_enabled_ = param.as_bool();
              RCLCPP_INFO(this->get_logger(), "left_arm_enabled set to %s", left_arm_enabled_ ? "true" : "false");
            } else if (param.get_name() == "right_arm_enabled") {
              std::lock_guard<std::mutex> lock(pose_mutex_);
              right_arm_enabled_ = param.as_bool();
              RCLCPP_INFO(this->get_logger(), "right_arm_enabled set to %s", right_arm_enabled_ ? "true" : "false");
            } else if (param.get_name() == "lift_enabled") {
              std::lock_guard<std::mutex> lock(pose_mutex_);
              lift_enabled_ = param.as_bool();
              RCLCPP_INFO(this->get_logger(), "lift_enabled set to %s", lift_enabled_ ? "true" : "false");
            } else if (param.get_name() == "collision_debug") {
              std::lock_guard<std::mutex> lock(pose_mutex_);
              collision_debug_ = param.as_bool();
              RCLCPP_INFO(this->get_logger(), "collision_debug set to %s", collision_debug_ ? "true" : "false");
            } else if (param.get_name() == "goal_source") {
              const std::string v = param.as_string();
              GoalSource gs;
              if (!parse_goal_source(v, gs)) {
                result.successful = false;
                result.reason = "goal_source must be 'ee', 'rail', or 'rail_free'";
                continue;
              }
              goal_source_ = gs;
              publish_goal_source_state();
              RCLCPP_INFO(this->get_logger(), "goal_source set to %s", v.c_str());
            } else if (param.get_name() == "quest_debug_solver") {
              quest_debug_solver_ = param.as_bool();
              RCLCPP_INFO(this->get_logger(), "quest_debug_solver set to %s", quest_debug_solver_ ? "true" : "false");
            } else if (param.get_name() == "ee_sleep_debug") {
              ee_sleep_debug_ = param.as_bool();
              RCLCPP_INFO(this->get_logger(), "ee_sleep_debug set to %s", ee_sleep_debug_ ? "true" : "false");
            } else if (param.get_name() == "ee_wake_pos_threshold_m") {
              ee_wake_pos_threshold_m_ = param.as_double();
              RCLCPP_INFO(this->get_logger(), "ee_wake_pos_threshold_m set to %.4f", ee_wake_pos_threshold_m_);
            } else if (param.get_name() == "ee_wake_rot_threshold_rad") {
              ee_wake_rot_threshold_rad_ = param.as_double();
              RCLCPP_INFO(this->get_logger(), "ee_wake_rot_threshold_rad set to %.4f", ee_wake_rot_threshold_rad_);
            } else if (param.get_name() == "disable_idle_sleep") {
              disable_idle_sleep_ = param.as_bool();
              RCLCPP_INFO(this->get_logger(), "disable_idle_sleep set to %s", disable_idle_sleep_ ? "true" : "false");
            } else if (param.get_name() == "clip_leash_max_dist_m") {
              clip_leash_max_dist_m_ = param.as_double();
              RCLCPP_INFO(this->get_logger(), "clip_leash_max_dist_m set to %.4f", clip_leash_max_dist_m_);
            } else if (param.get_name() == "collision_scale") {
              collision_scale_ = std::clamp(param.as_double(), 0.2, 1.0);
              RCLCPP_INFO(this->get_logger(), "collision_scale set to %.2f (d_safe x %.2f)",
                          collision_scale_.load(), collision_scale_.load());
            } else if (param.get_name() == "clip_leash_max_angle_rad") {
              clip_leash_max_angle_rad_ = param.as_double();
              RCLCPP_INFO(this->get_logger(), "clip_leash_max_angle_rad set to %.4f", clip_leash_max_angle_rad_);
            } else if (param.get_name() == "adaptive_step") {
              adaptive_step_ = param.as_bool();
            } else if (param.get_name() == "step_near") {
              step_near_ = param.as_double();
            } else if (param.get_name() == "step_near_m") {
              step_near_m_ = param.as_double();
            } else if (param.get_name() == "step_far_m") {
              step_far_m_ = param.as_double();
            } else if (param.get_name() == "step_rot_near_rad") {
              step_rot_near_rad_ = param.as_double();
            } else if (param.get_name() == "step_rot_far_rad") {
              step_rot_far_rad_ = param.as_double();
            } else if (param.get_name() == "ik_tolerance") {
              ik_tolerance_ = param.as_double();
            } else if (param.get_name() == "fine_step") {
              fine_step_ = param.as_double();
            } else if (param.get_name() == "fine_radius") {
              fine_radius_ = std::max(1e-4, param.as_double());
            } else if (param.get_name() == "accel_limit") {
              accel_limit_ = param.as_double();
            }
          }
          return result;
        });

    collision_debug_pub_ = this->create_publisher<ffw_collision_checker::msg::CollisionDebug>(
        "/ik_solver/collision_debug", 10);

    // Current goal_source echo (see publish_goal_source_state()) -- the ZMQ
    // gateway relays this into the Priv frame so a controller can observe
    // which mode (ee/rail/rail_free) is actually active, not just which mode
    // it last commanded.
    goal_source_state_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/teleop_goal_source_state", 10);
    publish_goal_source_state();  // announce the launch-time default

    // Achieved EE pose (MuJoCo site pose) in map frame, per arm — published each
    // control tick so the SpaceMouse mapper can re-base its delta accumulation
    // onto the real pose at engage/switch time (see quest_teleop_plan.md §11).
    achieved_pose_pub_l_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/ik_solver/achieved_ee_pose_l", 10);
    achieved_pose_pub_r_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/ik_solver/achieved_ee_pose_r", 10);
    // The (clipped) target each arm chases, same frame: the mapper re-bases
    // onto it at an external-hold release (the IK settles a few mm off it).
    target_pose_pub_l_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/ik_solver/target_ee_pose_l", 10);
    target_pose_pub_r_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/ik_solver/target_ee_pose_r", 10);
    // Real-robot EE vs IK-achieved EE error (m), per arm. NaN until the first
    // /joint_states; in sim-only mode (hardware_mode:=false) no publisher ever
    // exists so it stays NaN forever.
    real_ee_error_pub_l_ = this->create_publisher<std_msgs::msg::Float32>(
        "/ik_solver/real_ee_error_l", 10);
    real_ee_error_pub_r_ = this->create_publisher<std_msgs::msg::Float32>(
        "/ik_solver/real_ee_error_r", 10);

    // Effective live solver settings for ffw_ik_shadow_solver. Latched so a
    // late-starting shadow gets the current state; republished on change.
    debug_pub_ = this->create_publisher<ffw_collision_checker::msg::SolverDebug>("/ik_solver/debug", 100);
    live_state_pub_ = this->create_publisher<ffw_collision_checker::msg::SolverLiveState>(
        "/ik_solver/live_state", rclcpp::QoS(1).reliable().transient_local());
    live_state_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100), [this]() {
          ffw_collision_checker::msg::SolverLiveState msg;
          msg.frozen_joints = get_frozen_joints();
          msg.left_weight_scale = is_left_arm_enabled() ? 1.0 : 0.0;
          msg.right_weight_scale = is_right_arm_enabled() ? 1.0 : 0.0;
          if (live_state_published_ && msg == last_live_state_) return;
          live_state_pub_->publish(msg);
          last_live_state_ = msg;
          live_state_published_ = true;
        });

    // If hardware_mode=false, base teleop is disabled, so there's no mode
    // switch. Default to ARM.
    current_mode_ = hardware_mode_ ? "BASE" : "ARM";

    // Same topics ik_solver_cli.py publishes on (used by the viewer menu).
    ee_lock_pub_ = this->create_publisher<std_msgs::msg::String>("/ik_solver/ee_lock", 10);
    limit_profile_pub_ = this->create_publisher<std_msgs::msg::String>("/teleop/limit_profile", 10);

    toggle_group_srv_ = this->create_service<ffw_collision_checker::srv::ToggleJointGroup>(
        "/ik_solver/toggle_joint_group",
        [this](const std::shared_ptr<ffw_collision_checker::srv::ToggleJointGroup::Request> req,
               std::shared_ptr<ffw_collision_checker::srv::ToggleJointGroup::Response> res) {
          std::lock_guard<std::mutex> lock(pose_mutex_);
          std::string group = req->group_name;
          if (group == "left_arm") {
            left_arm_enabled_ = !left_arm_enabled_;
            res->success = true;
            res->message = "Left arm toggled. Now " + std::string(left_arm_enabled_ ? "ENABLED" : "DISABLED");
          } else if (group == "right_arm") {
            right_arm_enabled_ = !right_arm_enabled_;
            res->success = true;
            res->message = "Right arm toggled. Now " + std::string(right_arm_enabled_ ? "ENABLED" : "DISABLED");
          } else if (group == "lift") {
            lift_enabled_ = !lift_enabled_;
            res->success = true;
            res->message = "Lift toggled. Now " + std::string(lift_enabled_ ? "ENABLED" : "DISABLED");
          } else {
            res->success = false;
            res->message = "Unknown group name: " + group + ". Valid groups: left_arm, right_arm, lift";
          }
          RCLCPP_INFO(this->get_logger(), "Toggle service: %s", res->message.c_str());
        });

    reset_to_home_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/ik_solver/reset_to_home",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          (void)req;
          std::lock_guard<std::mutex> lock(pose_mutex_);
          home_reset_requested_ = true;
          res->success = true;
          res->message = "Reset to home configuration requested.";
          RCLCPP_INFO(this->get_logger(), "Home reset service triggered");
        });

    save_pose_srv_ = this->create_service<ffw_collision_checker::srv::SaveLoadPose>(
        "/ik_solver/save_pose",
        [this](const std::shared_ptr<ffw_collision_checker::srv::SaveLoadPose::Request> req,
               std::shared_ptr<ffw_collision_checker::srv::SaveLoadPose::Response> res) {
          std::lock_guard<std::mutex> lock(pose_mutex_);
          std::string name = req->pose_name;
          if (name.empty()) {
            res->success = false;
            res->message = "Pose name cannot be empty.";
            return;
          }

          PoseState pose;
          pose.target_l_pos = target_l_.translation();
          pose.target_l_rot = target_l_.linear();
          pose.target_r_pos = target_r_.translation();
          pose.target_r_rot = target_r_.linear();
          pose.gripper_l_pos = gripper_l_pos_;
          pose.gripper_r_pos = gripper_r_pos_;
          pose.head_joint1_pos = latest_head_pos_[0];
          pose.head_joint2_pos = latest_head_pos_[1];

          if (req->to_file) {
            auto file_poses = read_poses_from_file();
            file_poses[name] = pose;
            if (write_poses_to_file(file_poses)) {
              res->success = true;
              res->message = "Pose '" + name + "' saved successfully to file.";
              RCLCPP_INFO(this->get_logger(), "Pose '%s' saved to poses file.", name.c_str());
            } else {
              res->success = false;
              res->message = "Failed to write to poses file.";
            }
          } else {
            memory_poses_[name] = pose;
            res->success = true;
            res->message = "Pose saved successfully to memory as '" + name + "'";
            RCLCPP_INFO(this->get_logger(), "Pose '%s' saved to memory.", name.c_str());
          }
        });

    load_pose_srv_ = this->create_service<ffw_collision_checker::srv::SaveLoadPose>(
        "/ik_solver/load_pose",
        [this](const std::shared_ptr<ffw_collision_checker::srv::SaveLoadPose::Request> req,
               std::shared_ptr<ffw_collision_checker::srv::SaveLoadPose::Response> res) {
          std::string name = req->pose_name;
          if (name.empty()) {
            res->success = false;
            res->message = "Pose name cannot be empty.";
            return;
          }

          PoseState pose;
          bool found = false;

          if (req->to_file) {
            auto file_poses = read_poses_from_file();
            auto it = file_poses.find(name);
            if (it != file_poses.end()) {
              pose = it->second;
              found = true;
            } else {
              res->success = false;
              res->message = "Pose '" + name + "' not found in poses file.";
              return;
            }
          } else {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            auto it = memory_poses_.find(name);
            if (it != memory_poses_.end()) {
              pose = it->second;
              found = true;
            } else {
              res->success = false;
              res->message = "Pose '" + name + "' not found in memory.";
              return;
            }
          }

          if (found) {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            target_to_load_ = pose;
            active_pose_name_ = name;
            pose_load_requested_ = true;
            res->success = true;
            res->message = "Pose '" + name + "' load requested safely.";
            RCLCPP_INFO(this->get_logger(), "Pose load requested for '%s'", name.c_str());
          }
        });

    list_saved_poses_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/ik_solver/list_saved_poses",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          (void)req;
          std::lock_guard<std::mutex> lock(pose_mutex_);
          std::string msg = "";
          for (auto const& [name, val] : memory_poses_) {
            if (!msg.empty()) msg += "\n";
            msg += name;
          }
          res->success = true;
          res->message = msg;
        });

    mode_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/teleop_mode", 10, [this](const std_msgs::msg::String::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(pose_mutex_);
          if (msg->data == "ARM" && current_mode_ == "BASE") {
            hardware_sync_requested_ = true;
          }
          current_mode_ = msg->data;
        });

    // Always subscribe to real/Gazebo robot joint states for sync on mode
    // switch.
    real_joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(pose_mutex_);
          latest_real_joints_ = *msg;
          joint_msg_count_++;
          // Never-reset gate: until the first /joint_states arrives, the
          // real-EE FK metric is not meaningful (stays NaN / "--").
          joint_state_seen_ = true;
        });

    // Qpos rail: external controller streams a desired joint-state every
    // tick while goal_source_ == RAIL. JointState-by-name (not a new message
    // type) so apply_rail_sync can reuse the same name->qposadr loop as
    // apply_hardware_sync, and partial commands (head/arms/lift optionally)
    // just work. Keep-newest; consumed (and rail_dirty_ cleared) once per
    // fresh message by apply_rail_sync on the main-loop thread — protected by
    // rail_mutex_, not pose_mutex_, since it's written on this (ROS spin)
    // thread and read on the main-loop thread.
    qpos_rail_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/qpos_rail", 10,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(rail_mutex_);
          latest_rail_joints_ = *msg;
          rail_seen_ = true;
          rail_dirty_ = true;
          rail_stamp_ = this->now();
        });

    // Runtime goal-source flip via topic (the natural channel for a
    // continuous external controller); `ros2 param set goal_source` (above)
    // covers manual/launch-time flipping.
    goal_source_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/teleop_goal_source", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          GoalSource gs;
          if (parse_goal_source(msg->data, gs)) {
            goal_source_ = gs;
            publish_goal_source_state();
            RCLCPP_INFO(this->get_logger(), "goal_source (topic) set to %s", msg->data.c_str());
          } else {
            RCLCPP_WARN(this->get_logger(),
                        "/teleop_goal_source: ignoring unknown value '%s' "
                        "(want 'ee', 'rail', or 'rail_free')",
                        msg->data.c_str());
          }
        });

    // Full machine-state resync request (fired by joy_base on joint-state
    // recovery): re-run apply_hardware_sync to snap MuJoCo back to the real
    // robot joints and re-base the arm targets — same primitive as the
    // BASE→ARM switch, so teleop resumes from where the robot actually is.
    resync_sub_ = this->create_subscription<std_msgs::msg::Empty>(
        "/teleop_resync", 10, [this](const std_msgs::msg::Empty::SharedPtr) {
          std::lock_guard<std::mutex> lock(pose_mutex_);
          hardware_sync_requested_ = true;
        });
    // Pose-change notification: fired when a pose load / home reset homing
    // completes, so joy_hand re-bases its ee_goal_ onto the new achieved pose.
    // Without it the mapper's goal stays anchored at the pre-load pose and the
    // limit profile (a world-frame clamp on that goal) applies relative to the
    // stale reference — the effective range shifts by the pose displacement.
    pose_changed_pub_ = this->create_publisher<std_msgs::msg::Empty>(
        "/teleop/pose_changed", 10);
    // When hardware_mode=false: no joint_states publisher — MuJoCo is internal
    // only.

    left_traj_pub_ = this->create_publisher<
        trajectory_msgs::msg::JointTrajectory>(
        "/leader/joint_trajectory_command_broadcaster_left/joint_trajectory",
        10);
    right_traj_pub_ = this->create_publisher<
        trajectory_msgs::msg::JointTrajectory>(
        "/leader/joint_trajectory_command_broadcaster_right/joint_trajectory",
        10);
    lift_traj_pub_ =
        this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/leader/joystick_controller_right/joint_trajectory", 10);
    head_traj_pub_ =
        this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
            "/leader/joystick_controller_left/joint_trajectory", 10);

    // Comma-separated joint names; each one toggles a hard lock (frozen in
    // the QP: zero velocity bounds, so the other joints compensate).
    locks_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/teleop_locks", 10, [this](const std_msgs::msg::String::SharedPtr msg) {
          std::stringstream ss(msg->data);
          std::string item;
          while (std::getline(ss, item, ',')) {
            item.erase(item.begin(), std::find_if(item.begin(), item.end(), [](unsigned char ch) { return !std::isspace(ch); }));
            item.erase(std::find_if(item.rbegin(), item.rend(), [](unsigned char ch) { return !std::isspace(ch); }).base(), item.end());
            if (item.empty()) continue;
            toggle_frozen_joint(item);
          }
          RCLCPP_INFO(this->get_logger(), "Toggled hard-locked joints: %s", msg->data.c_str());
        });

    obstacle_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/dynamic_obstacle_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(pose_mutex_);
          latest_obstacle_pose_ = *msg;
          obstacle_pose_received_ = true;
        });

    head_traj_sub_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/leader/joystick_controller_left/joint_trajectory", 10,
        [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            if (solving_to_home_) return;
            if (!msg->points.empty()) {
                for (size_t i = 0; i < msg->joint_names.size() && i < msg->points[0].positions.size(); ++i) {
                    if (msg->joint_names[i] == "head_joint1") latest_head_pos_[0] = msg->points[0].positions[i];
                    else if (msg->joint_names[i] == "head_joint2") latest_head_pos_[1] = msg->points[0].positions[i];
                }
            }
        });

    RCLCPP_INFO(this->get_logger(),
                "SpaceMouse IK Teleop started! Hardware Mode: %s",
                hardware_mode_ ? "TRUE" : "FALSE");
  }

  void set_initial_poses(const Eigen::Isometry3d &l,
                         const Eigen::Isometry3d &r) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    initial_l_ = l;
    initial_r_ = r;
    target_l_ = l;
    target_r_ = r;
    xml_home_l_ = l;
    xml_home_r_ = r;
  }

  void get_targets(Eigen::Isometry3d &l, Eigen::Isometry3d &r) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    l = target_l_;
    r = target_r_;
  }

  // §10 quest slow->fast debug: pre-clip target as last seen by the pose callback
  void get_raw_targets(Eigen::Isometry3d &l, Eigen::Isometry3d &r) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    l = raw_target_l_;
    r = raw_target_r_;
  }

  void clip_target(const Eigen::Isometry3d &achieved_l,
                   const Eigen::Isometry3d &achieved_r, double max_dist = 0.01,
                   double max_angle = 0.1) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (solving_to_home_) {
      return;
    }

    // Per-arm, per-state leash: the quest pose path runs 1.5cm during APPROACH
    // (before the triggers release) and 3cm in TRACK so the QP sees a larger
    // error (lower adaptive damping, less lag); the spacemouse delta path keeps
    // the tight 1cm default.
    const double max_dist_l = last_goal_from_quest_l_ ? quest_leash(quest_state_l_) : max_dist;
    const double max_dist_r = last_goal_from_quest_r_ ? quest_leash(quest_state_r_) : max_dist;

    // Left arm clipping. The leash is transient: it bounds only the target
    // handed to the next solveStep. accum (delta path) is deliberately NOT
    // rebased onto the leashed value — accum must track only the mapper's
    // published deltas, so the next update_goal_delta re-asserts the mapper's
    // absolute goal (which the mapper keeps clamped inside the limit profile).
    // Rebasing accum here pinned the target at achieved + leash while the
    // clamped goal was stationary (delta == 0), so the arm stopped short of
    // the profile boundary — or stayed outside it — instead of tracking the
    // in-box goal. The quest path never writes accum for the same reason.
    Eigen::Vector3d err_l = target_l_.translation() - achieved_l.translation();
    if (err_l.norm() > max_dist_l) {
      target_l_.translation() =
          achieved_l.translation() + err_l.normalized() * max_dist_l;
    }
    Eigen::AngleAxisd err_rot_l(target_l_.linear() *
                                achieved_l.linear().transpose());
    if (std::abs(err_rot_l.angle()) > max_angle) {
      Eigen::AngleAxisd clamped_rot_l(
          max_angle * (err_rot_l.angle() > 0 ? 1 : -1), err_rot_l.axis());
      target_l_.linear() =
          clamped_rot_l.toRotationMatrix() * achieved_l.linear();
    }

    // Right arm clipping
    Eigen::Vector3d err_r = target_r_.translation() - achieved_r.translation();
    if (err_r.norm() > max_dist_r) {
      target_r_.translation() =
          achieved_r.translation() + err_r.normalized() * max_dist_r;
    }
    Eigen::AngleAxisd err_rot_r(target_r_.linear() *
                                achieved_r.linear().transpose());
    if (std::abs(err_rot_r.angle()) > max_angle) {
      Eigen::AngleAxisd clamped_rot_r(
          max_angle * (err_rot_r.angle() > 0 ? 1 : -1), err_rot_r.axis());
      target_r_.linear() =
          clamped_rot_r.toRotationMatrix() * achieved_r.linear();
    }
  }

  // Store the achieved EE pose read from site_xpos each main-loop tick so the
  // quest pose callbacks (ROS thread) can leash the absolute goal against it.
  void set_achieved_poses(const Eigen::Isometry3d &achieved_l,
                          const Eigen::Isometry3d &achieved_r,
                          bool valid_l, bool valid_r) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (valid_l) {
      achieved_l_ = achieved_l;
      achieved_valid_l_ = true;
    }
    if (valid_r) {
      achieved_r_ = achieved_r;
      achieved_valid_r_ = true;
    }
  }

  void publish_joints(mjModel *m, mjData *d) {
    // Publish arm and lift trajectories continuously.
    // In BASE mode, the goals are locked horizontally but can ascend/descend
    // synchronously.
    publish_arm_trajectory(m, d, "l");
    publish_arm_trajectory(m, d, "r");
    publish_lift_trajectory(m, d);
  }

  void publish_arm_trajectory(mjModel *m, mjData *d,
                              const std::string &prefix) {
    trajectory_msgs::msg::JointTrajectory traj;
    traj.header.stamp = rclcpp::Time(0); // instant execution

    std::vector<std::string> joint_names = {
        "arm_" + prefix + "_joint1", "arm_" + prefix + "_joint2",
        "arm_" + prefix + "_joint3", "arm_" + prefix + "_joint4",
        "arm_" + prefix + "_joint5", "arm_" + prefix + "_joint6",
        "arm_" + prefix + "_joint7", "gripper_" + prefix + "_joint1"};

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.time_from_start.sec = 0;
    point.time_from_start.nanosec = 0;

    for (const auto &name : joint_names) {
      traj.joint_names.push_back(name);
      if (name == "gripper_l_joint1") {
        point.positions.push_back(gripper_l_pos_);
      } else if (name == "gripper_r_joint1") {
        point.positions.push_back(gripper_r_pos_);
      } else {
        int jnt_id = mj_name2id(m, mjOBJ_JOINT, name.c_str());
        if (jnt_id >= 0) {
          point.positions.push_back(d->qpos[m->jnt_qposadr[jnt_id]]);
        } else {
          point.positions.push_back(0.0);
        }
      }
      point.velocities.push_back(0.0);
    }

    static std::vector<double> prev_positions_l;
    static std::vector<double> prev_positions_r;
    std::vector<double> &prev_positions =
        (prefix == "l") ? prev_positions_l : prev_positions_r;

    bool changed = false;
    if (prev_positions.size() != point.positions.size()) {
      changed = true;
    } else {
      for (size_t i = 0; i < point.positions.size(); ++i) {
        if (std::abs(point.positions[i] - prev_positions[i]) > 1e-4) {
          changed = true;
          break;
        }
      }
    }

    if (!changed)
      return;
    prev_positions = point.positions;

    traj.points.push_back(point);
    if (prefix == "l")
      left_traj_pub_->publish(traj);
    else
      right_traj_pub_->publish(traj);
  }

  void publish_lift_trajectory(mjModel *m, mjData *d) {
    trajectory_msgs::msg::JointTrajectory traj;
    traj.header.stamp = rclcpp::Time(0); // instant execution

    traj.joint_names.push_back("lift_joint");

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.time_from_start.sec = 0;
    point.time_from_start.nanosec = 0;

    int jnt_id = mj_name2id(m, mjOBJ_JOINT, "lift_joint");
    if (jnt_id >= 0) {
      point.positions.push_back(d->qpos[m->jnt_qposadr[jnt_id]]);
    } else {
      point.positions.push_back(0.0);
    }
    point.velocities.push_back(0.0);

    traj.points.push_back(point);
    if (lift_traj_pub_) {
      lift_traj_pub_->publish(traj);
    }
  }

  void publish_head_trajectory(mjModel *m, mjData *d) {
    trajectory_msgs::msg::JointTrajectory traj;
    traj.header.stamp = rclcpp::Time(0); // instant execution

    std::vector<std::string> joint_names = {"head_joint1", "head_joint2"};

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.time_from_start.sec = 0;
    point.time_from_start.nanosec = 20000000; // 20 ms

    for (const auto &name : joint_names) {
      traj.joint_names.push_back(name);
      int jnt_id = mj_name2id(m, mjOBJ_JOINT, name.c_str());
      if (jnt_id >= 0) {
        point.positions.push_back(d->qpos[m->jnt_qposadr[jnt_id]]);
      } else {
        if (name == "head_joint1") {
          point.positions.push_back(latest_head_pos_[0]);
        } else {
          point.positions.push_back(latest_head_pos_[1]);
        }
      }
      point.velocities.push_back(0.0);
    }

    static std::vector<double> prev_head_positions;
    bool changed = false;
    if (prev_head_positions.size() != point.positions.size()) {
      changed = true;
    } else {
      for (size_t i = 0; i < point.positions.size(); ++i) {
        if (std::abs(point.positions[i] - prev_head_positions[i]) > 1e-4) {
          changed = true;
          break;
        }
      }
    }

    if (!changed)
      return;
    prev_head_positions = point.positions;

    traj.points.push_back(point);
    if (head_traj_pub_) {
      head_traj_pub_->publish(traj);
    }
  }

  void apply_hardware_sync(mjModel *m, mjData *d) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!hardware_sync_requested_)
      return;

    for (size_t i = 0; i < latest_real_joints_.name.size(); ++i) {
      std::string name = latest_real_joints_.name[i];
      if (name == "gripper_l_joint1") {
        gripper_l_pos_ = latest_real_joints_.position[i];
        continue;
      }
      if (name == "gripper_r_joint1") {
        gripper_r_pos_ = latest_real_joints_.position[i];
        continue;
      }
      if (name.find("gripper") != std::string::npos) {
        int jnt_id = mj_name2id(m, mjOBJ_JOINT, name.c_str());
        if (jnt_id < 0) {
          continue; // Skip grippers with no MuJoCo joint (BG2 model)
        }
      }

      int jnt_id = mj_name2id(m, mjOBJ_JOINT, name.c_str());
      if (jnt_id >= 0) {
        d->qpos[m->jnt_qposadr[jnt_id]] = latest_real_joints_.position[i];
      }
    }

    mj_fwdPosition(m, d);

    int left_id = mj_name2id(m, mjOBJ_SITE, "left_gripper_site");
    int right_id = mj_name2id(m, mjOBJ_SITE, "right_gripper_site");

    if (left_id >= 0) {
      initial_l_.translation() =
          Eigen::Vector3d::Map(d->site_xpos + 3 * left_id);
      initial_l_.linear() =
          Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
              d->site_xmat + 9 * left_id)
              .cast<double>();
      target_l_ = initial_l_;
      accum_l_trans_.setZero();
      accum_l_rot_.setIdentity();
      // Re-base the mapper's world-frame reference so its next delta starts
      // from the freshly-snapped pose (no phantom jump on mode switch).
      last_mapper_l_trans_ = target_l_.translation();
      last_mapper_l_rot_ = target_l_.linear();
    }
    if (right_id >= 0) {
      initial_r_.translation() =
          Eigen::Vector3d::Map(d->site_xpos + 3 * right_id);
      initial_r_.linear() =
          Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
              d->site_xmat + 9 * right_id)
              .cast<double>();
      target_r_ = initial_r_;
      accum_r_trans_.setZero();
      accum_r_rot_.setIdentity();
      last_mapper_r_trans_ = target_r_.translation();
      last_mapper_r_rot_ = target_r_.linear();
    }

    hardware_sync_requested_ = false;
    RCLCPP_INFO(this->get_logger(),
                "Hardware sync complete! Snapped MuJoCo to real robot.");
  }

  void apply_continuous_head_sync(mjModel *m, mjData *d) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    int h1 = mj_name2id(m, mjOBJ_JOINT, "head_joint1");
    int h2 = mj_name2id(m, mjOBJ_JOINT, "head_joint2");

    if (hardware_mode_ && joint_msg_count_ > 0) {
      for (size_t i = 0; i < latest_real_joints_.name.size(); ++i) {
        if (latest_real_joints_.name[i] == "head_joint1") {
          latest_head_pos_[0] = latest_real_joints_.position[i];
        } else if (latest_real_joints_.name[i] == "head_joint2") {
          latest_head_pos_[1] = latest_real_joints_.position[i];
        }
      }
    } else {
      latest_head_pos_[0] = head_target_pos_[0];
      latest_head_pos_[1] = head_target_pos_[1];
    }

    if (h1 >= 0) d->qpos[m->jnt_qposadr[h1]] = latest_head_pos_[0];
    if (h2 >= 0) d->qpos[m->jnt_qposadr[h2]] = latest_head_pos_[1];
  }

  // Qpos-rail mode (mode B): snap -> FK-adopt -> (re-clamp) -> clear for one
  // /qpos_rail tick. Returns true exactly when a fresh rail message was
  // applied this tick (false = hold — nothing moved between rail ticks).
  bool apply_rail_sync(mjModel *m, mjData *d, ffw_ik::IKSolver &solver,
                       const ffw_ik::SolverConfig &cfg,
                       const ffw_ik::CollisionCostConfig &col) {
    if (!rail_goal_source()) return false;

    sensor_msgs::msg::JointState msg;
    {
      std::lock_guard<std::mutex> lock(rail_mutex_);
      if (!rail_dirty_) return false;  // no fresh command -> hold
      msg = latest_rail_joints_;
      rail_dirty_ = false;  // one-shot: a rejected message WARNs once, not every tick
    }

    // Coverage rule: the message must name every joint the robot model
    // expects (solver.getJointNames()), and every name in the message must
    // be a recognized joint — or the gripper scalars, which (per
    // apply_hardware_sync) have no MuJoCo joint in this model and are simply
    // not applicable to a qpos rail. A single missing or unrecognized name
    // rejects the whole message; the external controller is responsible for
    // always sending a complete, matching set.
    std::map<std::string, double> rail_vals;
    for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
      rail_vals[msg.name[i]] = msg.position[i];
    }
    for (const auto &n : msg.name) {
      if (n == "gripper_l_joint1" || n == "gripper_r_joint1") continue;
      if (mj_name2id(m, mjOBJ_JOINT, n.c_str()) < 0) {
        RCLCPP_WARN(this->get_logger(),
                    "/qpos_rail: rejecting message - unrecognized joint '%s'",
                    n.c_str());
        return false;
      }
    }
    std::vector<std::string> expected = solver.getJointNames();
    for (const auto &jname : expected) {
      if (rail_vals.find(jname) == rail_vals.end()) {
        RCLCPP_WARN(this->get_logger(),
                    "/qpos_rail: rejecting message - missing joint '%s'",
                    jname.c_str());
        return false;
      }
    }

    // Build q_cmd from the current state so anything outside `expected`
    // (there is none on bg2 — no free joint) is left untouched.
    std::vector<mjtNum> q_cmd(m->nq);
    mju_copy(q_cmd.data(), d->qpos, m->nq);
    for (const auto &jname : expected) {
      int jid = mj_name2id(m, mjOBJ_JOINT, jname.c_str());
      int qadr = m->jnt_qposadr[jid];
      double v = rail_vals[jname];
      if (m->jnt_limited[jid]) {
        v = std::clamp(v, static_cast<double>(m->jnt_range[jid * 2]),
                       static_cast<double>(m->jnt_range[jid * 2 + 1]));
      }
      // Per-tick authority cap: a rotational joint may move at most
      // kRailMaxJointDeltaRad (~5 deg) from wherever it was when rail mode
      // was last engaged (on_rail_engage's snapshot) -- a bad/compromised
      // OverrideCmd stream can walk the arm no farther than that per
      // engagement without a fresh re-engage. Linear joints (lift_joint) have
      // no "degrees" equivalent, so only jnt_range above bounds them.
      if (m->jnt_type[jid] == mjJNT_HINGE &&
          qadr < static_cast<int>(rail_start_qpos_.size())) {
        double start = rail_start_qpos_[qadr];
        v = std::clamp(v, start - kRailMaxJointDeltaRad,
                       start + kRailMaxJointDeltaRad);
      }
      q_cmd[qadr] = v;
    }

    // Grippers: gripper_r_joint1 has a MuJoCo joint in this model (so the
    // loop above already writes its d->qpos) but that qpos is NOT what
    // drives the real actuator -- publish_arm_trajectory reads
    // gripper_l_pos_/gripper_r_pos_ instead (see update_grippers), same as
    // apply_hardware_sync's real-robot path. gripper_l_joint1 has no MuJoCo
    // joint at all, so without this it is silently dropped entirely. Map
    // both here, clamped to the same real-hardware bounds update_grippers
    // uses, so a rail command actually reaches the gripper.
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      auto gl = rail_vals.find("gripper_l_joint1");
      if (gl != rail_vals.end()) {
        gripper_l_pos_ = std::clamp(gl->second, kGripperLMin, kGripperLMax);
      }
      auto gr = rail_vals.find("gripper_r_joint1");
      if (gr != rail_vals.end()) {
        gripper_r_pos_ = std::clamp(gr->second, kGripperRMin, kGripperRMax);
      }
    }

    // The snap.
    mju_copy(d->qpos, q_cmd.data(), m->nq);
    mj_fwdPosition(m, d);

    // rail_free: the external controller is trusted to already be
    // collision-safe (e.g. a trained/validated policy) -- q_cmd is already
    // joint-range + kRailMaxJointDeltaRad clamped above, so skip the
    // contact query and clearToMargin correction entirely and land exactly
    // where commanded. rail (solve) mode keeps the correction below.
    if (!rail_free_mode()) {
      // Snapshot the last known-good state — the rollback / interpolation
      // fallback baseline below.
      std::vector<mjtNum> prev_qpos(m->nq);
      mju_copy(prev_qpos.data(), d->qpos, m->nq);
      // The pre-correction target is what we just snapped to above; re-snap
      // is a no-op here but keeps prev_qpos meaningful if a future edit
      // reorders this block.
      mju_copy(d->qpos, q_cmd.data(), m->nq);
      mj_fwdPosition(m, d);

      // Critical check over ALL contacts (not just top-k) — a 6th-closest
      // violator must not be invisible.
      ffw_ik::ContactResult all;
      solver.computeContacts(d, std::max(1, d->ncon), all);
      double min_dist = all.closest.empty() ? 0.30 : all.closest.front().dist;

      // col.collision_margin (0.155) is d_safe for solveStep's smooth
      // gradient cost -- it exists because the model's geoms declare a
      // global 0.30 detection margin (ffw_bg2_large_margin_no_gripper_joint.xml) so contacts appear
      // well before real touching, giving the optimizer room to shape a
      // gradient. It is not a real safety boundary. Gating the rail's
      // accept/reject on that same value rejects (and clearToMargin pushes
      // away from) any commanded pose that is legitimately close to
      // something but not actually touching it, so a rail stream could
      // never settle at its true final pose. The rail instead only corrects
      // on genuine geometric overlap (min_dist below ~0), same
      // mj_forward/computeContacts kinematic distance, just a real contact
      // threshold instead of the soft-cost one. kRailContactTol is a small
      // negative pad against numerical jitter exactly at the surface.
      if (all.closest.empty() || min_dist >= kRailContactTol) {
        // Safe as commanded — keep it verbatim, skip correction.
      } else {
        ffw_ik::SolverConfig clear_cfg = cfg;
        clear_cfg.nullspace_weight = 0.0;
        clear_cfg.inertia_weight = 0.0;
        clear_cfg.step_size = std::min(cfg.step_size, 0.05);  // land close to the boundary

        double final_min = 0.0;
        bool cleared = solver.clearToMargin(d, clear_cfg, col, 50, &final_min);

        if (!cleared) {
          // Interpolation fallback: walk from the (partially) corrected pose
          // back toward the last known-safe pose at decreasing fractions
          // (90%, 80%, ... 0%), taking the first (highest) fraction that
          // clears. Each candidate is one cheap mj_forward + contact check, no
          // QP. Always terminates at a provably safe pose (frac=0 ==
          // prev_qpos is always tested), instead of throwing away whatever
          // partial progress clearToMargin made.
          std::vector<mjtNum> corrected(m->nq);
          mju_copy(corrected.data(), d->qpos, m->nq);
          bool found_safe = false;
          for (int step = 9; step >= 0 && !found_safe; --step) {
            double frac = step / 10.0;
            for (int i = 0; i < m->nq; ++i)
              d->qpos[i] = prev_qpos[i] + frac * (corrected[i] - prev_qpos[i]);
            mj_fwdPosition(m, d);
            ffw_ik::ContactResult probe;
            solver.computeContacts(d, std::max(1, d->ncon), probe, &col);
            if (probe.closest.empty() || probe.closest.front().clearance() >= 0.0) {
              found_safe = true;
            }
          }
          if (!found_safe) {
            // Even prev_qpos (frac=0, already tested above) failed the check —
            // nothing better is available; hold it anyway, same as any other
            // rail failure mode.
            mju_copy(d->qpos, prev_qpos.data(), m->nq);
            mj_fwdPosition(m, d);
          }
          RCLCPP_WARN(this->get_logger(),
                      "/qpos_rail: correction did not fully converge "
                      "(final_min_dist=%.4f) - interpolated toward last-safe pose",
                      final_min);
        }
      }
    }

    // FK-adopt (same reads as apply_hardware_sync) — the snap updated the
    // goal, so any pending EE goal is ignored.
    std::lock_guard<std::mutex> lock(pose_mutex_);
    int left_id = mj_name2id(m, mjOBJ_SITE, "left_gripper_site");
    int right_id = mj_name2id(m, mjOBJ_SITE, "right_gripper_site");
    if (left_id >= 0) {
      initial_l_.translation() = Eigen::Vector3d::Map(d->site_xpos + 3 * left_id);
      initial_l_.linear() =
          Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
              d->site_xmat + 9 * left_id)
              .cast<double>();
      target_l_ = initial_l_;
      accum_l_trans_.setZero();
      accum_l_rot_.setIdentity();
      last_mapper_l_trans_ = target_l_.translation();
      last_mapper_l_rot_ = target_l_.linear();
      last_goal_from_quest_l_ = false;
    }
    if (right_id >= 0) {
      initial_r_.translation() = Eigen::Vector3d::Map(d->site_xpos + 3 * right_id);
      initial_r_.linear() =
          Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
              d->site_xmat + 9 * right_id)
              .cast<double>();
      target_r_ = initial_r_;
      accum_r_trans_.setZero();
      accum_r_rot_.setIdentity();
      last_mapper_r_trans_ = target_r_.translation();
      last_mapper_r_rot_ = target_r_.linear();
      last_goal_from_quest_r_ = false;
    }

    // Re-anchor kRailMaxJointDeltaRad to the pose we just landed at, not the
    // original EE -> rail engagement point: this is a per-tick rate limit
    // (each OverrideCmd may move a hinge joint at most ~5 deg further), not a
    // lifetime-of-engagement budget. Anchoring it to on_rail_engage's
    // snapshot alone would let a multi-step trajectory walk a joint 5 deg
    // from where rail *started* and then hard-block every further step
    // forever, however many increments the controller sends.
    rail_start_qpos_.assign(d->qpos, d->qpos + m->nq);

    return true;
  }

  bool get_obstacle_pose(Eigen::Vector3d& pos, Eigen::Quaterniond& quat) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!obstacle_pose_received_) return false;
    pos = Eigen::Vector3d(latest_obstacle_pose_.pose.position.x,
                          latest_obstacle_pose_.pose.position.y,
                          latest_obstacle_pose_.pose.position.z);
    quat = Eigen::Quaterniond(latest_obstacle_pose_.pose.orientation.w,
                              latest_obstacle_pose_.pose.orientation.x,
                              latest_obstacle_pose_.pose.orientation.y,
                              latest_obstacle_pose_.pose.orientation.z);
    return true;
  }

  std::vector<std::string> get_frozen_joints() {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    std::vector<std::string> frozen = frozen_joints_;
    if (!left_arm_enabled_) {
      if (std::find(frozen.begin(), frozen.end(), "arm_l") == frozen.end()) {
        frozen.push_back("arm_l");
      }
    }
    if (!right_arm_enabled_) {
      if (std::find(frozen.begin(), frozen.end(), "arm_r") == frozen.end()) {
        frozen.push_back("arm_r");
      }
    }
    if (!lift_enabled_) {
      if (std::find(frozen.begin(), frozen.end(), "lift") == frozen.end()) {
        frozen.push_back("lift");
      }
    }
    if (std::find(frozen.begin(), frozen.end(), "head") == frozen.end()) {
      frozen.push_back("head");
    }
    return frozen;
  }

  void apply_home_reset(mjModel *m, mjData *d) {
    (void)m;
    (void)d;
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!home_reset_requested_)
      return;

    // 1. Re-enable all joint groups so they can move
    left_arm_enabled_ = true;
    right_arm_enabled_ = true;
    lift_enabled_ = true;
    solving_to_home_ = true;
    homing_ticks_ = 0;

    // 2. Reset targets, reference frames and accumulators to pure XML home poses
    initial_l_ = xml_home_l_;
    target_l_ = xml_home_l_;
    accum_l_trans_.setZero();
    accum_l_rot_.setIdentity();
    first_msg_l_ = true;

    initial_r_ = xml_home_r_;
    target_r_ = xml_home_r_;
    accum_r_trans_.setZero();
    accum_r_rot_.setIdentity();
    first_msg_r_ = true;

    head_target_pos_ = {0.0, 0.0};

    // Publish a single trajectory message to move head to home slowly (1.5s)
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = {"head_joint1", "head_joint2"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {0.0, 0.0};
    point.velocities = {0.0, 0.0};
    point.time_from_start.sec = 1;
    point.time_from_start.nanosec = 500000000; // 1.5s
    traj.points.push_back(point);
    if (head_traj_pub_) {
      head_traj_pub_->publish(traj);
    }

    home_reset_requested_ = false;
    RCLCPP_INFO(this->get_logger(), "Home reset triggered: re-enabled all groups and solving back to XML home posture safely!");
  }

  void apply_pose_load(mjModel *m, mjData *d) {
    (void)m;
    (void)d;
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!pose_load_requested_)
      return;

    // 1. Re-enable all joint groups so they can move
    left_arm_enabled_ = true;
    right_arm_enabled_ = true;
    lift_enabled_ = true;
    solving_to_home_ = true;
    homing_ticks_ = 0;

    // 2. Set targets to the loaded pose
    Eigen::Isometry3d loaded_l = Eigen::Isometry3d::Identity();
    loaded_l.translation() = target_to_load_.target_l_pos;
    loaded_l.linear() = target_to_load_.target_l_rot;

    Eigen::Isometry3d loaded_r = Eigen::Isometry3d::Identity();
    loaded_r.translation() = target_to_load_.target_r_pos;
    loaded_r.linear() = target_to_load_.target_r_rot;

    initial_l_ = loaded_l;
    target_l_ = loaded_l;
    accum_l_trans_.setZero();
    accum_l_rot_.setIdentity();
    first_msg_l_ = true;

    initial_r_ = loaded_r;
    target_r_ = loaded_r;
    accum_r_trans_.setZero();
    accum_r_rot_.setIdentity();
    first_msg_r_ = true;

    gripper_l_pos_ = target_to_load_.gripper_l_pos;
    gripper_r_pos_ = target_to_load_.gripper_r_pos;

    head_target_pos_[0] = target_to_load_.head_joint1_pos;
    head_target_pos_[1] = target_to_load_.head_joint2_pos;

    // Publish a single trajectory message to move head to loaded pose slowly (1.5s)
    trajectory_msgs::msg::JointTrajectory traj;
    traj.joint_names = {"head_joint1", "head_joint2"};
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = {target_to_load_.head_joint1_pos, target_to_load_.head_joint2_pos};
    point.velocities = {0.0, 0.0};
    point.time_from_start.sec = 1;
    point.time_from_start.nanosec = 500000000; // 1.5s
    traj.points.push_back(point);
    if (head_traj_pub_) {
      head_traj_pub_->publish(traj);
    }

    pose_load_requested_ = false;
    RCLCPP_INFO(this->get_logger(), "Loaded pose '%s' safely! Homing solver started.", active_pose_name_.c_str());
  }

  void apply_gripper_sync(mjModel *m, mjData *d) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    
    // Left gripper bodies
    int gl_r1 = mj_name2id(m, mjOBJ_BODY, "gripper_l_rh_p12_rn_r1");
    int gl_r2 = mj_name2id(m, mjOBJ_BODY, "gripper_l_rh_p12_rn_r2");
    int gl_l1 = mj_name2id(m, mjOBJ_BODY, "gripper_l_rh_p12_rn_l1");
    int gl_l2 = mj_name2id(m, mjOBJ_BODY, "gripper_l_rh_p12_rn_l2");

    Eigen::Quaterniond q0(0.0, 0.0, 1.0, 0.0); // Default quat [0, 0, 1, 0]

    if (gl_r1 >= 0) {
      Eigen::Quaterniond q_local(Eigen::AngleAxisd(gripper_l_pos_, Eigen::Vector3d::UnitX()));
      Eigen::Quaterniond q = q0 * q_local;
      m->body_quat[4 * gl_r1 + 0] = q.w();
      m->body_quat[4 * gl_r1 + 1] = q.x();
      m->body_quat[4 * gl_r1 + 2] = q.y();
      m->body_quat[4 * gl_r1 + 3] = q.z();
    }
    if (gl_r2 >= 0) {
      Eigen::Quaterniond q = Eigen::Quaterniond(Eigen::AngleAxisd(-gripper_l_pos_, Eigen::Vector3d::UnitX()));
      m->body_quat[4 * gl_r2 + 0] = q.w();
      m->body_quat[4 * gl_r2 + 1] = q.x();
      m->body_quat[4 * gl_r2 + 2] = q.y();
      m->body_quat[4 * gl_r2 + 3] = q.z();
    }
    if (gl_l1 >= 0) {
      Eigen::Quaterniond q_local(Eigen::AngleAxisd(-gripper_l_pos_, Eigen::Vector3d::UnitX()));
      Eigen::Quaterniond q = q0 * q_local;
      m->body_quat[4 * gl_l1 + 0] = q.w();
      m->body_quat[4 * gl_l1 + 1] = q.x();
      m->body_quat[4 * gl_l1 + 2] = q.y();
      m->body_quat[4 * gl_l1 + 3] = q.z();
    }
    if (gl_l2 >= 0) {
      Eigen::Quaterniond q = Eigen::Quaterniond(Eigen::AngleAxisd(gripper_l_pos_, Eigen::Vector3d::UnitX()));
      m->body_quat[4 * gl_l2 + 0] = q.w();
      m->body_quat[4 * gl_l2 + 1] = q.x();
      m->body_quat[4 * gl_l2 + 2] = q.y();
      m->body_quat[4 * gl_l2 + 3] = q.z();
    }

    // Right gripper bodies
    int gr_r1 = mj_name2id(m, mjOBJ_BODY, "gripper_r_rh_p12_rn_r1");
    int gr_r2 = mj_name2id(m, mjOBJ_BODY, "gripper_r_rh_p12_rn_r2");
    int gr_l1 = mj_name2id(m, mjOBJ_BODY, "gripper_r_rh_p12_rn_l1");
    int gr_l2 = mj_name2id(m, mjOBJ_BODY, "gripper_r_rh_p12_rn_l2");

    if (gr_r1 >= 0) {
      Eigen::Quaterniond q_local(Eigen::AngleAxisd(gripper_r_pos_, Eigen::Vector3d::UnitX()));
      Eigen::Quaterniond q = q0 * q_local;
      m->body_quat[4 * gr_r1 + 0] = q.w();
      m->body_quat[4 * gr_r1 + 1] = q.x();
      m->body_quat[4 * gr_r1 + 2] = q.y();
      m->body_quat[4 * gr_r1 + 3] = q.z();
    }
    if (gr_r2 >= 0) {
      Eigen::Quaterniond q = Eigen::Quaterniond(Eigen::AngleAxisd(-gripper_r_pos_, Eigen::Vector3d::UnitX()));
      m->body_quat[4 * gr_r2 + 0] = q.w();
      m->body_quat[4 * gr_r2 + 1] = q.x();
      m->body_quat[4 * gr_r2 + 2] = q.y();
      m->body_quat[4 * gr_r2 + 3] = q.z();
    }
    if (gr_l1 >= 0) {
      Eigen::Quaterniond q_local(Eigen::AngleAxisd(-gripper_r_pos_, Eigen::Vector3d::UnitX()));
      Eigen::Quaterniond q = q0 * q_local;
      m->body_quat[4 * gr_l1 + 0] = q.w();
      m->body_quat[4 * gr_l1 + 1] = q.x();
      m->body_quat[4 * gr_l1 + 2] = q.y();
      m->body_quat[4 * gr_l1 + 3] = q.z();
    }
    if (gr_l2 >= 0) {
      Eigen::Quaterniond q = Eigen::Quaterniond(Eigen::AngleAxisd(gripper_r_pos_, Eigen::Vector3d::UnitX()));
      m->body_quat[4 * gr_l2 + 0] = q.w();
      m->body_quat[4 * gr_l2 + 1] = q.x();
      m->body_quat[4 * gr_l2 + 2] = q.y();
      m->body_quat[4 * gr_l2 + 3] = q.z();
    }

    // Right gripper joint (XM430-W350) - directly set qpos if joint exists
    // in the MuJoCo model (SMTM variant only; BG2 returns -1 harmlessly)
    int gr_jnt = mj_name2id(m, mjOBJ_JOINT, "gripper_r_joint1");
    if (gr_jnt >= 0) {
      d->qpos[m->jnt_qposadr[gr_jnt]] = gripper_r_pos_;
    }
  }

  // ── Viewer menu actions (same topics/messages as ik_solver_cli.py) ──────

  // EE yaw/roll/pitch soft locks live in joy_hand (/ik_solver/ee_lock), for
  // both arms at once, exactly like ik_solver_cli.py. The state here is the
  // menu's own record of what it last sent (the CLI keeps its own the same way).
  bool ee_axis_locked(const std::string &axis) const {
    auto it = ee_locks_.find(axis);
    return it != ee_locks_.end() && it->second;
  }
  std::string toggle_ee_lock(const std::string &axis) {
    bool locked = !ee_axis_locked(axis);
    ee_locks_[axis] = locked;
    for (const char *arm : {"l", "r"}) {
      std_msgs::msg::String m;
      m.data = std::string(locked ? "lock " : "unlock ") + axis + "_" + arm;
      ee_lock_pub_->publish(m);
    }
    return "EE " + axis + " lock: " + (locked ? "LOCKED" : "UNLOCKED") + " (both arms)";
  }

  // Limit profiles: config/limit_profiles.txt, same format and messages as
  // ik_solver_cli.py ([name] sections of `set <arm> <12 bounds>` lines; a
  // global section adds `type global` + `frame <tf frame>` and is sent as
  // `setg <arm> <frame> <12 bounds>`).
  struct LimitProfileSection {
    std::string name;
    bool global = false;
    std::string frame;
    std::vector<std::string> set_lines;
  };
  std::vector<LimitProfileSection> read_limit_profiles() {
    std::vector<LimitProfileSection> out;
    std::ifstream in(kLimitProfileFile);
    std::string line;
    while (std::getline(in, line)) {
      if (line.size() >= 2 && line.front() == '[' && line.back() == ']') {
        out.push_back({line.substr(1, line.size() - 2), false, "", {}});
      } else if (!out.empty()) {
        if (line.rfind("set ", 0) == 0) out.back().set_lines.push_back(line);
        else if (line == "type global") out.back().global = true;
        else if (line.rfind("frame ", 0) == 0) out.back().frame = line.substr(6);
      }
    }
    return out;
  }
  std::string load_limit_profile(const std::string &name) {
    for (const auto &sec : read_limit_profiles()) {
      if (sec.name != name) continue;
      if (sec.set_lines.empty()) return "Profile '" + name + "' has no set lines.";
      if (sec.global && sec.frame.empty()) return "Global profile '" + name + "' has no frame line.";
      for (const auto &l : sec.set_lines) {
        std_msgs::msg::String m;
        // "set <arm> <bounds>" -> global: "setg <arm> <frame> <bounds>"
        m.data = sec.global ? "setg " + l.substr(4, 1) + " " + sec.frame + l.substr(5) : l;
        limit_profile_pub_->publish(m);
      }
      return std::string(sec.global ? "Global" : "Local") + " limit profile '" + name + "' loaded.";
    }
    return "Profile '" + name + "' not found.";
  }
  std::string clear_limit_profile(bool global) {
    for (const char *arm : {"l", "r"}) {
      std_msgs::msg::String m;
      m.data = std::string(global ? "clearg " : "clear ") + arm;
      limit_profile_pub_->publish(m);
    }
    return std::string(global ? "Global" : "Local") + " limit profile cleared (both arms).";
  }

  void toggle_frozen_joint(const std::string& jname) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    // We treat the jname as an exact prefix or string to toggle
    auto it = std::find(frozen_joints_.begin(), frozen_joints_.end(), jname);
    if (it != frozen_joints_.end()) {
        frozen_joints_.erase(it);
    } else {
        frozen_joints_.push_back(jname);
    }
    if (std::find(frozen_joints_.begin(), frozen_joints_.end(), "head") == frozen_joints_.end()) {
        frozen_joints_.push_back("head");
    }
  }

  void register_callbacks(std::function<std::string()> tree_cb, std::function<std::string()> list_cb) {
    tree_cb_ = tree_cb;
    list_cb_ = list_cb;
    tree_srv_ = this->create_service<std_srvs::srv::Trigger>("/ik_solver/get_tree",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            if (tree_cb_) {
                res->success = true;
                res->message = "\n" + tree_cb_();
            }
        });
    list_srv_ = this->create_service<std_srvs::srv::Trigger>("/ik_solver/list_joints",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            if (list_cb_) {
                res->success = true;
                res->message = "\n" + list_cb_();
            }
        });
  }

private:
  std::map<std::string, PoseState> read_poses_from_file() {
    std::map<std::string, PoseState> file_poses;
    std::string filepath = "/home/lys/robotis_ws/src/ai_worker/ffw_collision_checker/config/poses.txt";
    std::ifstream in(filepath);
    if (!in.is_open()) {
      return file_poses;
    }
    std::string line;
    std::string current_pose_name = "";
    PoseState current_pose;
    bool has_pose = false;

    while (std::getline(in, line)) {
      if (line.empty()) continue;
      if (line[0] == '[' && line[line.size() - 1] == ']') {
        if (has_pose && !current_pose_name.empty()) {
          file_poses[current_pose_name] = current_pose;
        }
        current_pose_name = line.substr(1, line.size() - 2);
        current_pose = PoseState();
        has_pose = true;
      } else {
        std::stringstream ss(line);
        std::string key;
        ss >> key;
        if (key == "target_l_pos") {
          double x, y, z;
          if (ss >> x >> y >> z) {
            current_pose.target_l_pos = Eigen::Vector3d(x, y, z);
          }
        } else if (key == "target_l_rot") {
          for (int i = 0; i < 9; ++i) {
            ss >> current_pose.target_l_rot.data()[i];
          }
        } else if (key == "target_r_pos") {
          double x, y, z;
          if (ss >> x >> y >> z) {
            current_pose.target_r_pos = Eigen::Vector3d(x, y, z);
          }
        } else if (key == "target_r_rot") {
          for (int i = 0; i < 9; ++i) {
            ss >> current_pose.target_r_rot.data()[i];
          }
        } else if (key == "gripper_l_pos") {
          ss >> current_pose.gripper_l_pos;
        } else if (key == "gripper_r_pos") {
          ss >> current_pose.gripper_r_pos;
        } else if (key == "head_joint1_pos") {
          ss >> current_pose.head_joint1_pos;
        } else if (key == "head_joint2_pos") {
          ss >> current_pose.head_joint2_pos;
        }
      }
    }
    if (has_pose && !current_pose_name.empty()) {
      file_poses[current_pose_name] = current_pose;
    }
    in.close();
    return file_poses;
  }

  bool write_poses_to_file(const std::map<std::string, PoseState> &file_poses) {
    std::string filepath = "/home/lys/robotis_ws/src/ai_worker/ffw_collision_checker/config/poses.txt";
    try {
      std::filesystem::path p(filepath);
      if (p.has_parent_path()) {
        std::filesystem::create_directories(p.parent_path());
      }
      std::ofstream out(filepath);
      if (!out.is_open()) {
        return false;
      }
      for (const auto &[name, pose] : file_poses) {
        out << "[" << name << "]\n";
        out << "target_l_pos " << pose.target_l_pos.x() << " " << pose.target_l_pos.y() << " " << pose.target_l_pos.z() << "\n";
        out << "target_l_rot";
        for (int i = 0; i < 9; ++i) out << " " << pose.target_l_rot.data()[i];
        out << "\n";
        out << "target_r_pos " << pose.target_r_pos.x() << " " << pose.target_r_pos.y() << " " << pose.target_r_pos.z() << "\n";
        out << "target_r_rot";
        for (int i = 0; i < 9; ++i) out << " " << pose.target_r_rot.data()[i];
        out << "\n";
        out << "gripper_l_pos " << pose.gripper_l_pos << "\n";
        out << "gripper_r_pos " << pose.gripper_r_pos << "\n";
        out << "head_joint1_pos " << pose.head_joint1_pos << "\n";
        out << "head_joint2_pos " << pose.head_joint2_pos << "\n\n";
      }
      out.close();
      return true;
    } catch (...) {
      return false;
    }
  }
  void update_goal_delta_l(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (solving_to_home_ || rail_goal_source()) {
      return; // rail mode owns the tick — ignore any EE goal
    }
    Eigen::Vector3d trans(msg->pose.position.x, msg->pose.position.y,
                          msg->pose.position.z);
    Eigen::Quaterniond rot(msg->pose.orientation.w, msg->pose.orientation.x,
                           msg->pose.orientation.y, msg->pose.orientation.z);
    Eigen::Matrix3d rot_mat = rot.toRotationMatrix();

    last_goal_from_quest_l_ = false;

    // auto-unstick: the mapper's goals are not commands while a plan plays / until it has re-based
    if (unstick_hold_msg(0, trans, rot_mat, last_mapper_l_trans_, last_mapper_l_rot_, initial_l_,
                         accum_l_trans_, accum_l_rot_, target_l_, raw_target_l_)) {
      first_msg_l_ = false;
      return;
    }

    if (first_msg_l_) {
      last_mapper_l_trans_ = trans;
      last_mapper_l_rot_ = rot_mat;
      first_msg_l_ = false;
    }

    Eigen::Vector3d delta_trans = trans - last_mapper_l_trans_;
    Eigen::Matrix3d delta_rot = rot_mat * last_mapper_l_rot_.transpose();

    // Re-base detection: a single SpaceMouse tick moves the goal by at most
    // ~7.5mm / ~3° (pos_step × sensitivity, cubic-scaled), so a larger jump
    // means the mapper re-anchored ee_goal_ onto a new achieved pose (pose
    // load / home reset / engage). Treat it as a new baseline instead of a
    // command — otherwise the arm lurches by the full pose displacement.
    Eigen::AngleAxisd jump_aa(delta_rot);
    if (delta_trans.norm() > kMapperRebaseDist ||
        std::abs(jump_aa.angle()) > kMapperRebaseAng) {
      // Re-base: the mapper re-anchored ee_goal_ onto a new achieved pose (ARM
      // switch / override release / resync / pose load — the mapper always
      // re-bases onto achieved, never into free space). Adopt the fresh pose as
      // the new target too: leaving the old leashed target stale would park the
      // arm off by the quest→delta residual and effectively shift the limit box.
      // Safe to adopt — the arm is already at the pose the mapper re-based onto.
      last_mapper_l_trans_ = trans;
      last_mapper_l_rot_ = rot_mat;
      initial_l_.translation() = trans;
      initial_l_.linear() = rot_mat;
      accum_l_trans_ = Eigen::Vector3d::Zero();
      accum_l_rot_ = Eigen::Quaterniond::Identity();
      target_l_.translation() = trans;
      target_l_.linear() = rot_mat;
      raw_target_l_ = target_l_;  // §10: pre-clip target for quest slow->fast debug
      return; // re-base adopted as the new target
    }

    last_mapper_l_trans_ = trans;
    last_mapper_l_rot_ = rot_mat;

    accum_l_trans_ += delta_trans;
    accum_l_rot_ = delta_rot * accum_l_rot_;
    target_l_.translation() = initial_l_.translation() + accum_l_trans_;
    target_l_.linear() = accum_l_rot_ * initial_l_.linear();
    clamp_target_angle(target_l_, initial_l_, accum_l_rot_);
    raw_target_l_ = target_l_;  // §10: pre-clip target for quest slow->fast debug
  }

  void update_goal_delta_r(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (solving_to_home_ || rail_goal_source()) {
      return; // rail mode owns the tick — ignore any EE goal
    }
    Eigen::Vector3d trans(msg->pose.position.x, msg->pose.position.y,
                          msg->pose.position.z);
    Eigen::Quaterniond rot(msg->pose.orientation.w, msg->pose.orientation.x,
                           msg->pose.orientation.y, msg->pose.orientation.z);
    Eigen::Matrix3d rot_mat = rot.toRotationMatrix();

    last_goal_from_quest_r_ = false;

    // auto-unstick: the mapper's goals are not commands while a plan plays / until it has re-based
    if (unstick_hold_msg(1, trans, rot_mat, last_mapper_r_trans_, last_mapper_r_rot_, initial_r_,
                         accum_r_trans_, accum_r_rot_, target_r_, raw_target_r_)) {
      first_msg_r_ = false;
      return;
    }

    if (first_msg_r_) {
      last_mapper_r_trans_ = trans;
      last_mapper_r_rot_ = rot_mat;
      first_msg_r_ = false;
    }

    Eigen::Vector3d delta_trans = trans - last_mapper_r_trans_;
    Eigen::Matrix3d delta_rot = rot_mat * last_mapper_r_rot_.transpose();

    // Re-base detection: see update_goal_delta_l — a goal jump larger than any
    // single SpaceMouse tick means the mapper re-anchored ee_goal_ onto a new
    // achieved pose; treat it as a new baseline, never as a command.
    Eigen::AngleAxisd jump_aa(delta_rot);
    if (delta_trans.norm() > kMapperRebaseDist ||
        std::abs(jump_aa.angle()) > kMapperRebaseAng) {
      // Re-base: the mapper re-anchored ee_goal_ onto a new achieved pose (ARM
      // switch / override release / resync / pose load — the mapper always
      // re-bases onto achieved, never into free space). Adopt the fresh pose as
      // the new target too: leaving the old leashed target stale would park the
      // arm off by the quest→delta residual and effectively shift the limit box.
      // Safe to adopt — the arm is already at the pose the mapper re-based onto.
      last_mapper_r_trans_ = trans;
      last_mapper_r_rot_ = rot_mat;
      initial_r_.translation() = trans;
      initial_r_.linear() = rot_mat;
      accum_r_trans_ = Eigen::Vector3d::Zero();
      accum_r_rot_ = Eigen::Quaterniond::Identity();
      target_r_.translation() = trans;
      target_r_.linear() = rot_mat;
      raw_target_r_ = target_r_;  // §10: pre-clip target for quest slow->fast debug
      return; // re-base adopted as the new target
    }

    last_mapper_r_trans_ = trans;
    last_mapper_r_rot_ = rot_mat;

    accum_r_trans_ += delta_trans;
    accum_r_rot_ = delta_rot * accum_r_rot_;
    target_r_.translation() = initial_r_.translation() + accum_r_trans_;
    target_r_.linear() = accum_r_rot_ * initial_r_.linear();
    clamp_target_angle(target_r_, initial_r_, accum_r_rot_);
    raw_target_r_ = target_r_;  // §10: pre-clip target for quest slow->fast debug
  }

  // Quest state machine mirror, fed by joy_hand's /quest/<arm>/state (published
  // on every transition). Declared here so the callbacks below can use it as a
  // return/parameter type; CTRL also means "quest not active".
  enum class QuestState { CTRL, APPROACH, TRACK };

  // Per-arm quest state feed (§8b): joy_hand publishes /quest/<arm>/state on
  // every transition. Reads under pose_mutex_ like the pose callbacks.
  void quest_state_cb_l(const std_msgs::msg::String::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    quest_state_l_ = parse_quest_state(msg->data);
  }
  void quest_state_cb_r(const std_msgs::msg::String::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    quest_state_r_ = parse_quest_state(msg->data);
  }
  static QuestState parse_quest_state(const std::string &s) {
    if (s == "APPROACH") return QuestState::APPROACH;
    if (s == "TRACK") return QuestState::TRACK;
    return QuestState::CTRL;
  }

  // §11: live per-arm trigger feed (joy_hand publishes every active quest tick).
  // Only consumed in TRACK; the held trigger during APPROACH is ignored so the
  // 4-way engage hold never moves the gripper.
  void quest_trigger_cb_l(const std_msgs::msg::Float32::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    quest_trigger_l_ = msg->data;
  }
  void quest_trigger_cb_r(const std_msgs::msg::Float32::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    quest_trigger_r_ = msg->data;
  }

  // Left Meta Quest controller override: thumbstick Y -> right gripper
  // velocity (update_grippers). See ffw_spacemouse_msgs/LeftControlOverride.
  void left_ctrl_cb(const ffw_spacemouse_msgs::msg::LeftControlOverride::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    left_ctrl_gripper_vel_ = msg->gripper_vel;
  }

  // Quest absolute-goal path: the mapper's interpolated ee_goal_ IS the target,
  // no accum/rebase/delta chain. The goal is leashed against the stored achieved
  // pose (achieved + per-state leash) so a far or unreachable goal still yields a
  // bounded per-tick velocity — the main-loop clip_target alone would be defeated
  // here because the next quest message overwrites its snap each tick. The
  // mapper's absolute orientation is authoritative, so clamp_target_angle is NOT
  // applied. last_mapper_* is parked on the applied (leashed) target — not the
  // raw goal — so the first spacemouse delta after a quest→delta handoff starts
  // from the pose the solver actually holds, with no leash-slack residual.
  void update_goal_pose_l(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (solving_to_home_ || rail_goal_source()) {
      return; // rail mode owns the tick — ignore any EE goal
    }
    Eigen::Vector3d trans(msg->pose.position.x, msg->pose.position.y,
                          msg->pose.position.z);
    Eigen::Quaterniond rot(msg->pose.orientation.w, msg->pose.orientation.x,
                           msg->pose.orientation.y, msg->pose.orientation.z);
    Eigen::Matrix3d rot_mat = rot.toRotationMatrix();

    first_msg_l_ = false;
    last_goal_from_quest_l_ = true;

    target_l_.translation() = trans;
    target_l_.linear() = rot_mat;
    if (achieved_valid_l_) {
      const double leash_l = quest_leash(quest_state_l_);   // 1.5cm APPROACH, 6cm TRACK
      Eigen::Vector3d err_l = trans - achieved_l_.translation();
      if (err_l.norm() > leash_l) {
        target_l_.translation() =
            achieved_l_.translation() + err_l.normalized() * leash_l;
      }
      Eigen::AngleAxisd err_rot_l(target_l_.linear() *
                                  achieved_l_.linear().transpose());
      if (std::abs(err_rot_l.angle()) > kGoalMaxAngle) {
        Eigen::AngleAxisd clamped_rot_l(
            kGoalMaxAngle * (err_rot_l.angle() > 0 ? 1 : -1),
            err_rot_l.axis());
        target_l_.linear() =
            clamped_rot_l.toRotationMatrix() * achieved_l_.linear();
      }
    }

    // Quest → delta handoff: same re-anchor as _r — the quest path never writes
    // accum/initial, so park the delta baseline on the applied target so a resume
    // continues from the quest pose instead of a stale pre-quest one.
    initial_l_.translation() = target_l_.translation();
    initial_l_.linear() = target_l_.linear();
    accum_l_trans_ = Eigen::Vector3d::Zero();
    accum_l_rot_ = Eigen::Quaterniond::Identity();

    // last_mapper tracks the APPLIED (leashed) target, not the raw quest goal —
    // at the quest→delta handoff the first mapper delta is compared against this
    // baseline, so leaving it on the raw goal would inject the leash slack as a
    // phantom residual (or, if over kMapperRebaseDist, a stale parked target).
    last_mapper_l_trans_ = target_l_.translation();
    last_mapper_l_rot_ = target_l_.linear();

    raw_target_l_ = target_l_;  // §10: pre-clip (leashed) target for quest slow->fast debug
  }

  void update_goal_pose_r(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (solving_to_home_ || rail_goal_source()) {
      return; // rail mode owns the tick — ignore any EE goal
    }
    Eigen::Vector3d trans(msg->pose.position.x, msg->pose.position.y,
                          msg->pose.position.z);
    Eigen::Quaterniond rot(msg->pose.orientation.w, msg->pose.orientation.x,
                           msg->pose.orientation.y, msg->pose.orientation.z);
    Eigen::Matrix3d rot_mat = rot.toRotationMatrix();

    first_msg_r_ = false;
    last_goal_from_quest_r_ = true;

    target_r_.translation() = trans;
    target_r_.linear() = rot_mat;
    if (achieved_valid_r_) {
      const double leash_r = quest_leash(quest_state_r_);   // 1.5cm APPROACH, 6cm TRACK
      Eigen::Vector3d err_r = trans - achieved_r_.translation();
      if (err_r.norm() > leash_r) {
        target_r_.translation() =
            achieved_r_.translation() + err_r.normalized() * leash_r;
      }
      Eigen::AngleAxisd err_rot_r(target_r_.linear() *
                                  achieved_r_.linear().transpose());
      if (std::abs(err_rot_r.angle()) > kGoalMaxAngle) {
        Eigen::AngleAxisd clamped_rot_r(
            kGoalMaxAngle * (err_rot_r.angle() > 0 ? 1 : -1),
            err_rot_r.axis());
        target_r_.linear() =
            clamped_rot_r.toRotationMatrix() * achieved_r_.linear();
      }
    }

    // Quest → delta handoff: the quest path writes target but never accum/initial,
    // so on resume update_goal_delta_r would rebuild a stale pre-quest baseline.
    // Re-anchor the delta integrator onto the applied (leashed) target here — one
    // quest message now updates BOTH the absolute target AND the delta baseline,
    // so no stale record is left for the switch-back to resurrect.
    initial_r_.translation() = target_r_.translation();
    initial_r_.linear() = target_r_.linear();
    accum_r_trans_ = Eigen::Vector3d::Zero();
    accum_r_rot_ = Eigen::Quaterniond::Identity();

    // last_mapper tracks the APPLIED (leashed) target, not the raw quest goal —
    // at the quest→delta handoff the first mapper delta is compared against this
    // baseline, so leaving it on the raw goal would inject the leash slack as a
    // phantom residual (or, if over kMapperRebaseDist, a stale parked target).
    last_mapper_r_trans_ = target_r_.translation();
    last_mapper_r_rot_ = target_r_.linear();

    raw_target_r_ = target_r_;  // §10: pre-clip (leashed) target for quest slow->fast debug
  }

  void joy_callback_l(const sensor_msgs::msg::Joy::SharedPtr msg) {
    if (msg->buttons.empty())
      return;
    double now = this->now().seconds();

    bool new_btn0 = (msg->buttons[0] == 1);
    if (new_btn0 && !left_btn0_)
      left_btn0_press_time_ = now;
    left_btn0_ = new_btn0;

    bool new_btn1 = false;
    for (size_t i = 1; i < msg->buttons.size(); ++i) {
      if (msg->buttons[i] == 1)
        new_btn1 = true;
    }
    if (new_btn1 && !left_btn1_)
      left_btn1_press_time_ = now;
    left_btn1_ = new_btn1;

    if (joy_lift_ && current_mode_ == "BASE" && msg->axes.size() > 2) {
      // In BASE mode, left mouse Z axis controls synchronized lift of both IK
      // targets
      double z = msg->axes[2];
      if (std::abs(z) > 0.01) {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        // Speed: 0.005 per tick at 100Hz. Apply cubic scaling and 0.2
        // multiplier.
        double z_cubed = z * z * z;
        double z_delta = z_cubed * 0.005 * 0.2;

        accum_l_trans_.z() += z_delta;
        accum_r_trans_.z() += z_delta;

        target_l_.translation() = initial_l_.translation() + accum_l_trans_;
        target_r_.translation() = initial_r_.translation() + accum_r_trans_;
      }
    }
  }

  void joy_callback_r(const sensor_msgs::msg::Joy::SharedPtr msg) {
    if (msg->buttons.empty())
      return;
    double now = this->now().seconds();

    bool new_btn0 = (msg->buttons[0] == 1);
    if (new_btn0 && !right_btn0_)
      right_btn0_press_time_ = now;
    right_btn0_ = new_btn0;

    bool new_btn1 = false;
    for (size_t i = 1; i < msg->buttons.size(); ++i) {
      if (msg->buttons[i] == 1)
        new_btn1 = true;
    }
    if (new_btn1 && !right_btn1_)
      right_btn1_press_time_ = now;
    right_btn1_ = new_btn1;
  }

  void clamp_target_angle(Eigen::Isometry3d &target, Eigen::Isometry3d &initial,
                          Eigen::Matrix3d &accum) {
    // 1. Find the absolute rotation from the World Identity frame to the target
    // pose Since the reference is Identity, the relative rotation is just
    // target.linear()
    Eigen::Matrix3d abs_rot = target.linear();

    // 2. Convert to Angle-Axis to get the pure 3D rotation angle from World
    // Identity
    Eigen::AngleAxisd angle_axis(abs_rot);
    double angle = angle_axis.angle();

    // Eigen AngleAxisd returns an angle in [0, pi].
    // If the absolute angle from World Identity exceeds pi/2 (90 degrees),
    // scale it back!
    double limit = M_PI / 2.0;
    if (angle > limit) {
      Eigen::AngleAxisd clamped_abs_rot(limit, angle_axis.axis());

      // Reconstruct the target using the clamped absolute rotation
      target.linear() = clamped_abs_rot.toRotationMatrix();

      // Update the accumulator so the teleop doesn't wind up while clamped
      accum = target.linear() * initial.linear().transpose();
    }
  }

  Eigen::Isometry3d initial_l_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d initial_r_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d target_l_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d target_r_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d xml_home_l_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d xml_home_r_ = Eigen::Isometry3d::Identity();
  std::mutex pose_mutex_;

  std::map<std::string, PoseState> memory_poses_;
  std::atomic<bool> pose_load_requested_{false};
  PoseState target_to_load_;
  std::string active_pose_name_;

  bool first_msg_l_ = true;
  bool first_msg_r_ = true;
  Eigen::Vector3d last_mapper_l_trans_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d last_mapper_l_rot_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d last_mapper_r_trans_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d last_mapper_r_rot_ = Eigen::Matrix3d::Identity();

  Eigen::Vector3d accum_l_trans_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d accum_l_rot_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d accum_r_trans_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d accum_r_rot_ = Eigen::Matrix3d::Identity();

  // §10 quest slow->fast debug: pre-clip target as last seen by the pose callback
  // (before clip_target's leash and before any solveStep-side modifications).
  Eigen::Isometry3d raw_target_l_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d raw_target_r_ = Eigen::Isometry3d::Identity();

  // Two goal-update paths: true when the last goal came from /quest/<arm>/ee_target_pose
  // (pose path), false when it came from /spacemouse/<arm>/ee_target_pose (delta
  // path). Used to keep clip_target's accum rebases out of the pose path.
  bool last_goal_from_quest_l_ = false;
  bool last_goal_from_quest_r_ = false;

  // Stored achieved EE pose for the pose path's per-state leash (1.5cm APPROACH,
  // 6cm TRACK).
  // The main loop reads site_xpos every tick and pushes it here under pose_mutex_
  // so update_goal_pose_* can clamp the absolute goal even though the next quest
  // message overwrites the target before the loop's clip_target would run.
  Eigen::Isometry3d achieved_l_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d achieved_r_ = Eigen::Isometry3d::Identity();
  bool achieved_valid_l_ = false;
  bool achieved_valid_r_ = false;
  // Per-path, per-state translation leash. The spacemouse delta path keeps the
  // tight 1cm clamp; the quest pose path is state-dependent: 1.5cm during
  // APPROACH (before the triggers release, so the arm previews slowly) and 6cm
  // once TRACK begins. A bigger leash means a bigger QP error and thus lower
  // adaptive damping, so the arm chases the accumulator faster and lags less (§6).
  // [TEST] 3cm -> 6cm: is the leash binding the TRACK chase? If the ~1s tail
  // survives the doubled clip, the leash was never the limiter — the tail is
  // the lead decay / solver response instead (revert or tune from there).
  static constexpr double kSpaceMouseMaxDist = 0.01;      // 1cm — matches clip_target default
  static constexpr double kQuestApproachMaxDist = 0.015;  // 1.5cm — before trigger release
  static constexpr double kQuestMaxDist = 0.06;           // 6cm — after release (TRACK) [TEST]
  static constexpr double kGoalMaxAngle = 0.1;            // ~5.7°, both paths

  // Goal-jump thresholds for the delta-path re-base detection: a single
  // SpaceMouse tick moves the goal by at most ~7.5mm / ~3°, so anything
  // larger is a mapper re-anchor (pose load / home reset / engage) and must
  // be treated as a new baseline, never as a commanded motion.
  static constexpr double kMapperRebaseDist = 0.03;  // 3cm
  static constexpr double kMapperRebaseAng = 0.1;    // ~5.7°

  // Quest state mirrors (see enum above); used to pick the per-state leash.
  QuestState quest_state_l_ {QuestState::CTRL};
  QuestState quest_state_r_ {QuestState::CTRL};

  // §11: latest /quest/<arm>/trigger analog — absolute gripper command in TRACK.
  double quest_trigger_l_ = 0.0;
  double quest_trigger_r_ = 0.0;

  // Left Meta Quest controller override: thumbstick Y, -1..1 (see
  // update_grippers / kLeftCtrlGripperGain). Guarded by pose_mutex_.
  double left_ctrl_gripper_vel_ = 0.0;
  static constexpr double kLeftCtrlGripperGain = 0.01;  // rad per tick at full deflection

  double quest_leash(QuestState st) const {
    return st == QuestState::APPROACH ? kQuestApproachMaxDist : kQuestMaxDist;
  }

  bool left_btn0_ = false, left_btn1_ = false;
  bool right_btn0_ = false, right_btn1_ = false;

  double left_btn0_press_time_ = 0.0;
  double left_btn1_press_time_ = 0.0;
  double right_btn0_press_time_ = 0.0;
  double right_btn1_press_time_ = 0.0;

  // Gripper position ranges — larger = closed. Left RH-P12-RN-A, right XM430
  // (MinPosLimit 130 ≈ 0.199 rad, floor 0.175). Used by the button increments
  // and the §11 quest-trigger absolute mapping.
  static constexpr double kGripperLMin = 0.0;
  static constexpr double kGripperLMax = 1.2;
  static constexpr double kGripperRMin = 0.0;
  static constexpr double kGripperRMax = 1.2;

  double gripper_l_pos_ = 1.1;
  double gripper_r_pos_ = 1.1;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_l_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_r_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr quest_pose_sub_l_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr quest_pose_sub_r_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr quest_state_sub_l_;  // /quest/left/state (§8b)
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr quest_state_sub_r_;  // /quest/right/state (§8b)
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr quest_trigger_sub_l_;  // /quest/left/trigger (§11)
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr quest_trigger_sub_r_;  // /quest/right/trigger (§11)
  rclcpp::Subscription<ffw_spacemouse_msgs::msg::LeftControlOverride>::SharedPtr left_ctrl_sub_;  // /quest/left/control_override
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_l_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_r_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr real_joint_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr resync_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr locks_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr head_traj_sub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr tree_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr list_srv_;
  rclcpp::Service<ffw_collision_checker::srv::ToggleJointGroup>::SharedPtr toggle_group_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_to_home_srv_;
  rclcpp::Service<ffw_collision_checker::srv::SaveLoadPose>::SharedPtr save_pose_srv_;
  rclcpp::Service<ffw_collision_checker::srv::SaveLoadPose>::SharedPtr load_pose_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr list_saved_poses_srv_;
  std::function<std::string()> tree_cb_;
  std::function<std::string()> list_cb_;

  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr
      left_traj_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr
      right_traj_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pose_changed_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr
      lift_traj_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr
      head_traj_pub_;
  rclcpp::Publisher<ffw_collision_checker::msg::CollisionDebug>::SharedPtr collision_debug_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr achieved_pose_pub_l_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr achieved_pose_pub_r_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_pub_l_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pose_pub_r_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr real_ee_error_pub_l_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr real_ee_error_pub_r_;
  rclcpp::Publisher<ffw_collision_checker::msg::SolverLiveState>::SharedPtr live_state_pub_;
  rclcpp::TimerBase::SharedPtr live_state_timer_;
  ffw_collision_checker::msg::SolverLiveState last_live_state_;
  bool live_state_published_ = false;

  bool hardware_mode_ = true;
  std::string robot_model_ = "smtm";
  std::atomic<bool> hardware_sync_requested_{false};
  std::string current_mode_ = "BASE";
  bool joy_lift_ = true;
  sensor_msgs::msg::JointState latest_real_joints_;
  int joint_msg_count_ = 0;
  // Set on the first /joint_states and never reset (joint_msg_count_ IS reset
  // during the hardware startup wait); gates the real-EE FK metric.
  bool joint_state_seen_ = false;

  std::atomic<bool> home_reset_requested_{false};
  rclcpp::Publisher<ffw_collision_checker::msg::SolverDebug>::SharedPtr debug_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ee_lock_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr limit_profile_pub_;
  std::map<std::string, bool> ee_locks_;  // menu thread only
  static constexpr const char *kLimitProfileFile =
      "/home/lys/robotis_ws/src/ai_worker/ffw_collision_checker/config/limit_profiles.txt";
  std::atomic<bool> solving_to_home_{false};
  std::atomic<int> homing_ticks_{0};
  bool left_arm_enabled_ = true;
  bool right_arm_enabled_ = true;
  bool lift_enabled_ = true;
  bool collision_debug_ = true;
  bool quest_debug_solver_ = false;
  bool ee_sleep_debug_ = false;
  double ee_wake_pos_threshold_m_ = 1e-3;
  double ee_wake_rot_threshold_rad_ = 5e-3;
  bool disable_idle_sleep_ = false;
  double clip_leash_max_dist_m_ = 0.01;
  double clip_leash_max_angle_rad_ = 0.1;
  std::atomic<double> collision_scale_{0.5};
  bool adaptive_step_ = false;
  double step_near_ = 1.0;
  double step_near_m_ = 0.002;
  double step_far_m_ = 0.02;
  double step_rot_near_rad_ = 0.035;
  double step_rot_far_rad_ = 0.35;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;

  std::vector<std::string> frozen_joints_{"head"};

  geometry_msgs::msg::PoseStamped latest_obstacle_pose_;
  bool obstacle_pose_received_{false};
  std::vector<double> latest_head_pos_{0.0, 0.0};
  std::vector<double> head_target_pos_{0.0, 0.0};

  // ----------------------------------------------------------
  // Qpos-rail mode (goal_source == RAIL): an external controller streams a
  // desired qpos every tick; the FK-of-qpos goal replaces the EE goal each
  // tick. goal_source_ is atomic (read from EE-callback threads without
  // locking); everything else the /qpos_rail callback touches is a separate
  // rail_mutex_ (not pose_mutex_, which is already heavily contended) since
  // it's written on the ROS spin thread and read on the main-loop thread.
  // ----------------------------------------------------------
  // RAIL_SOLVE: current behavior -- snap then run the collision correction
  // (clearToMargin + interpolation fallback) below.
  // RAIL_FREE: the external controller is trusted to already be
  // collision-safe -- snap straight through (still joint-range and
  // kRailMaxJointDeltaRad clamped), no contact query, no correction.
  // Both consume the same /qpos_rail topic/message; only apply_rail_sync's
  // internal behavior differs, and rail_goal_source() treats them the same
  // everywhere else (does rail own the tick).
  enum class GoalSource { EE, RAIL_SOLVE, RAIL_FREE };
  std::atomic<GoalSource> goal_source_{GoalSource::EE};

  // "ee" | "rail" (-> RAIL_SOLVE, kept for backward compat) | "rail_free".
  // Shared by the launch parameter, dynamic param callback, and
  // /teleop_goal_source topic so the three string values only need to be
  // spelled out once.
  static bool parse_goal_source(const std::string &v, GoalSource &out) {
    if (v == "ee") { out = GoalSource::EE; return true; }
    if (v == "rail") { out = GoalSource::RAIL_SOLVE; return true; }
    if (v == "rail_free") { out = GoalSource::RAIL_FREE; return true; }
    return false;
  }

  // Inverse of parse_goal_source: RAIL_SOLVE maps back to "rail" (the two
  // rail submodes share one wire string; rail_free_mode() distinguishes them
  // for anyone who needs the finer distinction).
  static const char *goal_source_name(GoalSource gs) {
    switch (gs) {
      case GoalSource::EE: return "ee";
      case GoalSource::RAIL_SOLVE: return "rail";
      case GoalSource::RAIL_FREE: return "rail_free";
    }
    return "ee";
  }

  // Echo the ACTUAL current goal_source (not just what was last commanded --
  // it can also change via `ros2 param set goal_source`) so a listener (the
  // ZMQ gateway's Priv relay) can observe ground truth rather than mirroring
  // its own last SetMode send. Same idea as joy_hand.cpp's quest_state_pub_
  // (publishes /quest/<arm>/state on every transition): publish on every
  // transition here too, from whichever path caused it (param callback,
  // topic callback, or the initial value at startup).
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr goal_source_state_pub_;
  void publish_goal_source_state() {
    if (!goal_source_state_pub_) return;
    std_msgs::msg::String msg;
    msg.data = goal_source_name(goal_source_.load());
    goal_source_state_pub_->publish(msg);
  }

  std::mutex rail_mutex_;
  sensor_msgs::msg::JointState latest_rail_joints_;
  bool rail_seen_ = false;   // at least one /qpos_rail message ever received
  bool rail_dirty_ = false;  // a fresh message is waiting to be consumed
  rclcpp::Time rail_stamp_;  // receipt time of latest_rail_joints_
  static constexpr double kRailTimeout = 0.5;  // seconds
  // Per-tick authority cap (apply_rail_sync): a hinge joint may move at most
  // this far from rail_start_qpos_ (main-loop thread only). Re-anchored to
  // the just-applied qpos at the end of every successful apply_rail_sync
  // tick -- a per-step rate limit, not a lifetime-of-engagement budget -- so
  // a multi-step trajectory can walk a joint arbitrarily far over many
  // OverrideCmd messages; on_rail_engage seeds it once for the first tick.
  static constexpr double kRailMaxJointDeltaRad = 5.0 * M_PI / 180.0;  // ~5 deg
  std::vector<mjtNum> rail_start_qpos_;
  // Real-contact threshold for apply_rail_sync's correction gate -- NOT
  // col.collision_margin (that is solveStep's soft d_safe, inflated by the
  // model's 0.30 geom margin for gradient shaping, not an actual boundary).
  // Small negative pad against float jitter exactly at the surface.
  static constexpr double kRailContactTol = -0.002;  // 2 mm

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr qpos_rail_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr goal_source_sub_;

  // mode only: which branch owns the tick (either rail submode).
  bool rail_goal_source() const {
    GoalSource gs = goal_source_.load();
    return gs == GoalSource::RAIL_SOLVE || gs == GoalSource::RAIL_FREE;
  }
  // apply_rail_sync only: skip the contact query + correction entirely.
  bool rail_free_mode() const { return goal_source_.load() == GoalSource::RAIL_FREE; }
  // mode AND freshness: gates the mapper-affecting reads / stale-rail hold.
  bool rail_active() {
    if (!rail_goal_source()) return false;
    std::lock_guard<std::mutex> lock(rail_mutex_);
    if (!rail_seen_) return false;
    return (this->now() - rail_stamp_).seconds() < kRailTimeout;
  }

  // ── tuning + auto-unstick state ──
  double ik_tolerance_ = -1.0, fine_step_ = 0.0, fine_radius_ = 0.005, accel_limit_ = 0.0;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr push_sub_[2];
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr unstick_event_pub_, unstick_status_pub_;
  std::string last_unstick_status_;
  std::mutex push_mutex_;
  Eigen::Vector3d push_[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  bool push_prec_[2] = {false, false};
  std::chrono::steady_clock::time_point push_t_[2];
  bool unstick_hold_[2] = {false, false}, unstick_hold_released_[2] = {false, false};
  Eigen::Isometry3d unstick_hold_pose_[2] = {Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity()};
  std::chrono::steady_clock::time_point unstick_hold_t0_[2];
  // Mapper goal while held (pose_mutex_ held). Returns true = consumed (not a command). When released and the
  // mapper has re-based (or 0.5 s passed), adopt the hold pose as the fresh baseline for the delta path.
  bool unstick_hold_msg(int a, const Eigen::Vector3d &trans, const Eigen::Matrix3d &rot, Eigen::Vector3d &last_t,
                        Eigen::Matrix3d &last_r, Eigen::Isometry3d &initial, Eigen::Vector3d &accum_t,
                        Eigen::Matrix3d &accum_r, Eigen::Isometry3d &target, Eigen::Isometry3d &raw) {
    if (!unstick_hold_[a]) return false;
    last_t = trans;
    last_r = rot;
    if (!unstick_hold_released_[a]) return true;
    const bool acked = (trans - unstick_hold_pose_[a].translation()).norm() < 3e-3;
    const bool timeout = std::chrono::steady_clock::now() - unstick_hold_t0_[a] > std::chrono::milliseconds(500);
    if (!acked && !timeout) return true;
    initial = unstick_hold_pose_[a];
    accum_t.setZero();
    accum_r.setIdentity();
    target = initial;
    raw = initial;
    unstick_hold_[a] = false;
    unstick_hold_released_[a] = false;
    RCLCPP_INFO(this->get_logger(), "[unstick] %s mapper %s: teleop resumes", a ? "right" : "left",
                acked ? "re-based" : "re-base timeout (baseline re-anchored)");
    return true;
  }

public:
  bool is_hardware_mode() const { return hardware_mode_; }
  bool quest_debug_solver() const { return quest_debug_solver_; }
  bool ee_sleep_debug() const { return ee_sleep_debug_; }
  double ee_wake_pos_threshold_m() const { return ee_wake_pos_threshold_m_; }
  double ee_wake_rot_threshold_rad() const { return ee_wake_rot_threshold_rad_; }
  bool disable_idle_sleep() const { return disable_idle_sleep_; }
  double clip_leash_max_dist_m() const { return clip_leash_max_dist_m_; }
  double clip_leash_max_angle_rad() const { return clip_leash_max_angle_rad_; }
  double collision_scale() const { return collision_scale_.load(); }
  // Per-tick step size for a target this far (m / rad) from the achieved pose;
  // `far` (the config step_size) when adaptive_step is off.
  double adaptive_step_size(double pos_err, double rot_err, double far) const {
    if (!adaptive_step_) return far;
    auto ramp = [&](double e, double e_near, double e_far) {
      if (e <= e_near) return step_near_;
      if (e >= e_far || e_far <= e_near) return far;
      double u = (e - e_near) / (e_far - e_near);
      return step_near_ + u * (far - step_near_);
    };
    return std::min(ramp(pos_err, step_near_m_, step_far_m_),
                    ramp(rot_err, step_rot_near_rad_, step_rot_far_rad_));
  }
  double ik_tolerance(double dflt) const { return ik_tolerance_ >= 0.0 ? ik_tolerance_ : dflt; }
  double fine_step() const { return fine_step_; }
  double fine_radius() const { return fine_radius_; }
  double accel_limit() const { return accel_limit_; }
  // latest push of arm a (zero when stale > 0.2 s, e.g. mapper silent)
  Eigen::Vector3d push(int a, bool &precision) {
    std::lock_guard<std::mutex> lk(push_mutex_);
    precision = push_prec_[a];
    if (std::chrono::steady_clock::now() - push_t_[a] > std::chrono::milliseconds(200)) return Eigen::Vector3d::Zero();
    return push_[a];
  }
  bool goal_from_quest(int a) {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    return a ? last_goal_from_quest_r_ : last_goal_from_quest_l_;
  }
  // A plan starts playing: both arms ignore mapper goals (the solver is not stepped, the other arm holds).
  void unstick_begin_hold() {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    for (int a = 0; a < 2; ++a) {
      unstick_hold_[a] = true;
      unstick_hold_released_[a] = false;
    }
  }
  // Handback: both targets = the achieved poses now; mapper goals stay ignored until the mapper has re-based
  // (its goal arrives within 3 mm of that pose) or 0.5 s passed, so the arm never chases a stale goal.
  void unstick_end_hold(const Eigen::Isometry3d &al, const Eigen::Isometry3d &ar) {
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      const Eigen::Isometry3d *ach[2] = {&al, &ar};
      Eigen::Isometry3d *tgt[2] = {&target_l_, &target_r_}, *raw[2] = {&raw_target_l_, &raw_target_r_};
      for (int a = 0; a < 2; ++a) {
        unstick_hold_pose_[a] = *ach[a];
        *tgt[a] = *ach[a];
        *raw[a] = *ach[a];
        unstick_hold_released_[a] = true;
        unstick_hold_t0_[a] = std::chrono::steady_clock::now();
      }
    }
    publish_pose_changed();  // the mappers re-base ee_goal_ onto the achieved poses
  }
  void publish_unstick_event(const std::string &s) {
    std_msgs::msg::String m;
    m.data = s;
    unstick_event_pub_->publish(m);
  }
  void publish_unstick_status(const std::string &s) {
    if (s == last_unstick_status_) return;
    last_unstick_status_ = s;
    std_msgs::msg::String m;
    m.data = s;
    unstick_status_pub_->publish(m);
  }
  bool is_sync_requested() const { return hardware_sync_requested_; }
  const std::string &get_robot_model() const { return robot_model_; }
  void request_hardware_sync() { hardware_sync_requested_ = true; }
  // Tell joy_hand the arm settled at a new pose (pose load / home reset) so it
  // re-bases ee_goal_ onto the achieved pose before the next mapper delta.
  void publish_pose_changed() {
    std_msgs::msg::Empty msg;
    pose_changed_pub_->publish(msg);
  }
  bool is_solving_to_home() const { return solving_to_home_; }
  std::string get_mode() {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    return current_mode_;
  }
  void publish_solver_debug(ffw_collision_checker::msg::SolverDebug &msg) {
    msg.header.stamp = this->now();
    msg.header.frame_id = "world";
    debug_pub_->publish(msg);
  }
  void stop_solving_to_home() { solving_to_home_ = false; }
  int get_homing_ticks() const { return homing_ticks_; }
  void increment_homing_ticks() { homing_ticks_++; }
  void reset_homing_ticks() { homing_ticks_ = 0; }

  bool is_rail_mode() const { return rail_goal_source(); }
  // EE -> rail transition: a pending hardware-sync/homing must not fight the
  // rail's snap this tick.
  void on_rail_engage(mjModel *m, mjData *d) {
    hardware_sync_requested_ = false;
    stop_solving_to_home();
    // Anchor for apply_rail_sync's kRailMaxJointDeltaRad cap -- re-anchored
    // on every fresh EE -> rail engagement, not a fixed global reference, so
    // a real teleop session can still move the arm across many engagements.
    rail_start_qpos_.assign(d->qpos, d->qpos + m->nq);
  }

  bool is_left_arm_enabled() {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    return left_arm_enabled_;
  }
  bool is_right_arm_enabled() {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    return right_arm_enabled_;
  }

  bool is_collision_debug_enabled() {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    return collision_debug_;
  }

  void publish_collision_debug(const ffw_collision_checker::msg::CollisionDebug &msg) {
    collision_debug_pub_->publish(msg);
  }

  // Publish each arm's achieved EE pose (MuJoCo site pose) in map frame, so
  // the SpaceMouse mapper can re-base its world-frame accumulation onto the
  // real pose at engage/switch time (see quest_teleop_plan.md §11).
  void publish_achieved_poses(const Eigen::Isometry3d &achieved_l,
                              const Eigen::Isometry3d &achieved_r,
                              bool publish_l, bool publish_r) {
    if (publish_l) publish_map_pose(achieved_pose_pub_l_, achieved_l);
    if (publish_r) publish_map_pose(achieved_pose_pub_r_, achieved_r);
  }

  void publish_target_poses(const Eigen::Isometry3d &target_l,
                            const Eigen::Isometry3d &target_r) {
    publish_map_pose(target_pose_pub_l_, target_l);
    publish_map_pose(target_pose_pub_r_, target_r);
  }

  void publish_map_pose(const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr &pub,
                        const Eigen::Isometry3d &pose) {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = rclcpp::Clock(RCL_ROS_TIME).now();
    msg.header.frame_id = "map";
    msg.pose.position.x = pose.translation().x();
    msg.pose.position.y = pose.translation().y();
    msg.pose.position.z = pose.translation().z();
    Eigen::Quaterniond q(pose.linear());
    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();
    pub->publish(msg);
  }

  // Forward-kinematics of the newest /joint_states onto a scratch mjData,
  // seeded from the live sim qpos so joints not in the message keep their
  // current values (same assumption as apply_hardware_sync). Runs once per
  // main-loop tick on the sim thread — never call from a ROS callback. Returns
  // false until the first /joint_states arrives (valids left false); fills
  // real_l/real_r only when the corresponding gripper site exists.
  bool fk_latest_real_ee(mjModel *m, mjData *d_sim, mjData *real_d,
                         Eigen::Isometry3d &real_l, Eigen::Isometry3d &real_r,
                         bool &valid_l, bool &valid_r) {
    valid_l = false;
    valid_r = false;
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!joint_state_seen_)
      return false;

    // qpos is the only input mj_forward needs to fill site_xpos/xmat, so
    // seeding the scratch data from the live sim qpos suffices (mj_copyData is
    // not required).
    mju_copy(real_d->qpos, d_sim->qpos, m->nq);
    for (size_t i = 0; i < latest_real_joints_.name.size(); ++i) {
      int jnt_id = mj_name2id(m, mjOBJ_JOINT,
                              latest_real_joints_.name[i].c_str());
      if (jnt_id >= 0) {
        real_d->qpos[m->jnt_qposadr[jnt_id]] = latest_real_joints_.position[i];
      }
    }
    mj_fwdPosition(m, real_d);

    int left_id = mj_name2id(m, mjOBJ_SITE, "left_gripper_site");
    int right_id = mj_name2id(m, mjOBJ_SITE, "right_gripper_site");
    if (left_id >= 0) {
      real_l.translation() =
          Eigen::Vector3d::Map(real_d->site_xpos + 3 * left_id);
      real_l.linear() =
          Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
              real_d->site_xmat + 9 * left_id)
              .cast<double>();
      valid_l = true;
    }
    if (right_id >= 0) {
      real_r.translation() =
          Eigen::Vector3d::Map(real_d->site_xpos + 3 * right_id);
      real_r.linear() =
          Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
              real_d->site_xmat + 9 * right_id)
              .cast<double>();
      valid_r = true;
    }
    return true;
  }

  // Per-arm real-vs-IK EE error (m), published each control tick from the main
  // thread. NaN until the first /joint_states (sim-only mode stays NaN).
  void publish_real_ee_error(double err_l, double err_r, bool valid_l,
                             bool valid_r) {
    std_msgs::msg::Float32 msg_l;
    msg_l.data = valid_l ? static_cast<float>(err_l)
                         : std::numeric_limits<float>::quiet_NaN();
    real_ee_error_pub_l_->publish(msg_l);
    std_msgs::msg::Float32 msg_r;
    msg_r.data = valid_r ? static_cast<float>(err_r)
                         : std::numeric_limits<float>::quiet_NaN();
    real_ee_error_pub_r_->publish(msg_r);
  }

  int get_and_reset_joint_msg_count() {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    int count = joint_msg_count_;
    joint_msg_count_ = 0;
    return count;
  }

  std::string get_current_mode() const { return current_mode_; }
  void update_grippers(mjModel *m, mjData *d) {
    if (current_mode_ != "ARM")
      return;

    double now = this->now().seconds();
    auto get_step = [now](bool is_pressed, double press_time) {
      if (!is_pressed)
        return 0.0;
      double hold_time = now - press_time;
      if (hold_time <= 0.0)
        return 0.004;
      // increase up to x3.0 after 2 seconds (base doubled vs 0.002)
      double mult = 1.0 + (hold_time / 2.0) * 2.0;
      return 0.004 * std::min(mult, 3.0);
    };

    // Quest TRACK (§11): the released trigger is repurposed as an absolute
    // gripper command — 1 → close, 0 → open. Only TRACK obeys it: the 4-way
    // engage hold keeps the trigger pulled during APPROACH, so obeying it there
    // would slam the gripper closed. Thumbs release → CTRL → spacemouse buttons
    // resume; trigger grip re-arms only on the next engage → release cycle.
    // Reads under pose_mutex_ (writers: quest state/trigger callbacks).
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      if (quest_state_l_ == QuestState::TRACK) {
        gripper_l_pos_ = std::clamp(quest_trigger_l_, 0.0, 1.0) * kGripperLMax;
      } else {
        gripper_l_pos_ += 2.0 * get_step(left_btn0_, left_btn0_press_time_); // close (2x per user request)
        gripper_l_pos_ -= get_step(left_btn1_, left_btn1_press_time_); // open
        gripper_l_pos_ = std::clamp(gripper_l_pos_, kGripperLMin, kGripperLMax);
      }
      if (quest_state_r_ == QuestState::TRACK) {
        gripper_r_pos_ = kGripperRMin +
            std::clamp(quest_trigger_r_, 0.0, 1.0) * (kGripperRMax - kGripperRMin);
      } else {
        gripper_r_pos_ += 2.0 * get_step(right_btn0_, right_btn0_press_time_); // close (2x per user request)
        gripper_r_pos_ -= get_step(right_btn1_, right_btn1_press_time_); // open
        gripper_r_pos_ += left_ctrl_gripper_vel_ * kLeftCtrlGripperGain; // left-quest thumbstick override
        gripper_r_pos_ = std::clamp(gripper_r_pos_, kGripperRMin, kGripperRMax);  // XM430 MinPosLimit=130
      }
    }

    static int log_counter = 0;
    if ((left_btn0_ || left_btn1_ || right_btn0_ || right_btn1_) &&
        log_counter++ % 50 == 0) {
      RCLCPP_DEBUG(this->get_logger(),
                   "Grippers -> L: %.2f (btns: %d, %d) | R: %.2f (btns: %d, %d)",
                  gripper_l_pos_, left_btn0_, left_btn1_, gripper_r_pos_,
                  right_btn0_, right_btn1_);
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TeleopNode>();

  using ament_index_cpp::get_package_share_directory;
  // One MuJoCo model for the physical sg2, whatever robot_model says:
  // scene_inverse_kinematic.xml -> ffw_bg2_large_margin_no_gripper_joint.xml.
  // (The separate SMTM scene/MJCF was removed; the same model is used for
  // gravity calibration and the excitation recorder's safety checks.)
  const std::string xml_path =
      get_package_share_directory("ffw_collision_checker") +
      "/3rd_party/robotis_ffw/" + node->get_parameter("ik_scene").as_string();
  RCLCPP_INFO(node->get_logger(), "IK scene: %s", xml_path.c_str());

  char error[1000];
  mjModel *m = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
  if (!m) {
    std::cerr << "MuJoCo load error: " << error << "\n";
    return 1;
  }
  mjData *d = mj_makeData(m);
  // Scratch data for per-tick FK of the newest /joint_states (real robot).
  mjData *real_d = mj_makeData(m);

  // Restored original robot alpha (no longer forcing transparency)
  mju_zero(d->qpos, m->nq);
  mju_zero(d->qvel, m->nv);
  if (m->nq >= 7 && m->jnt_type[0] == mjJNT_FREE)
    d->qpos[3] = 1.0;
  mj_fwdPosition(m, d);

  int left_id = mj_name2id(m, mjOBJ_SITE, "left_gripper_site");
  int right_id = mj_name2id(m, mjOBJ_SITE, "right_gripper_site");

  Eigen::Isometry3d init_l = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d init_r = Eigen::Isometry3d::Identity();
  if (left_id >= 0) {
    init_l.translation() = Eigen::Vector3d::Map(d->site_xpos + 3 * left_id);
    init_l.linear() =
        Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
            d->site_xmat + 9 * left_id)
            .cast<double>();
  }
  if (right_id >= 0) {
    init_r.translation() = Eigen::Vector3d::Map(d->site_xpos + 3 * right_id);
    init_r.linear() =
        Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
            d->site_xmat + 9 * right_id)
            .cast<double>();
  }
  node->set_initial_poses(init_l, init_r);

  // Shared with ffw_ik_shadow_solver (teleop_solver_config.hpp).
  ffw_ik::SolverConfig solver_cfg = ffw_ik::teleopSolverConfig();
  const ffw_ik::CollisionCostConfig col_base = ffw_ik::teleopCollisionConfig();
  ffw_ik::CollisionCostConfig col_cfg = col_base;
  double applied_collision_scale = 1.0;
  // d_safe x collision_scale (global margin + every pair margin)
  auto apply_collision_scale = [&](double sc) {
    col_cfg = col_base;
    col_cfg.collision_margin = col_base.collision_margin * sc;
    for (auto &pm : col_cfg.pair_margins) pm.margin *= sc;
    applied_collision_scale = sc;
    RCLCPP_INFO(node->get_logger(), "collision d_safe x %.2f: global %.3f m, %zu pair margin(s)",
                sc, col_cfg.collision_margin, col_cfg.pair_margins.size());
  };
  apply_collision_scale(node->collision_scale());

  ffw_ik::IKSolver solver(m);
  SimpleViewer viewer(m);

  // Optional static wall (scene_inverse_kinematic_right_wall.xml). Arm side of
  // a body = which of arm_l_link1 / arm_r_link1 it hangs under.
  const int wall_geom = mj_name2id(m, mjOBJ_GEOM, "right_wall");
  const int arm_root_l = mj_name2id(m, mjOBJ_BODY, "arm_l_link1");
  const int arm_root_r = mj_name2id(m, mjOBJ_BODY, "arm_r_link1");
  auto arm_side = [&](int body) {
    for (int b = body; b > 0; b = m->body_parentid[b]) {
      if (b == arm_root_l) return 0;
      if (b == arm_root_r) return 1;
    }
    return -1;
  };
  if (wall_geom >= 0)
    RCLCPP_INFO(node->get_logger(), "right_wall present: drawing virtual wall force "
                "(param wall_force_k, N/m)");

  std::deque<double> err_hist, dist_hist;

  // Start ROS thread
  std::thread ros_thread([&node]() { rclcpp::spin(node); });

  node->register_callbacks(
    [&solver, d]() { return solver.getKinematicTree(d); },
    [&solver, node_ptr = node.get()]() {
       auto joints = solver.getJointNames();
       auto frozen = node_ptr->get_frozen_joints();
       std::stringstream ss;
       ss << "=== Joints ===\n";
       for (size_t i = 0; i < joints.size(); ++i) {
          bool is_frozen = false;
          for (const auto& f : frozen) {
             if (joints[i].find(f) != std::string::npos) is_frozen = true;
          }
          std::string status = is_frozen ? "[LOCKED] " : "[      ] ";
          ss << "[" << (i+1) << "] " << status << joints[i] << "\n";
       }
       ss << "\nLOCKED = hard-frozen in the IK solve (group toggle or /teleop_locks)";
       ss << "\nTo toggle a joint, publish its name to /teleop_locks";
       return ss.str();
    }
  );

  // Viewer dropdown: joint locks, EE RPY locks, EE range limits.
  viewer.setMenuProvider([&solver, node_ptr = node.get()](const std::string &page) {
    std::vector<MenuItem> items;
    if (page == "root") {
      items.push_back({"Joint locks  >", 0, "joints", nullptr});
      items.push_back({"EE RPY locks  >", 0, "ee", nullptr});
      items.push_back({"EE range limits  >", 0, "range", nullptr});
    } else if (page == "joints") {
      const auto frozen = node_ptr->get_frozen_joints();
      for (const auto &j : solver.getJointNames()) {
        if (j.find("head") != std::string::npos) continue;  // always frozen
        bool locked = false;
        for (const auto &f : frozen)
          if (j.find(f) != std::string::npos) locked = true;
        items.push_back({std::string(locked ? "LOCKED   " : "free     ") + j, locked ? 2 : 1, "",
                         [node_ptr, j]() {
                           node_ptr->toggle_frozen_joint(j);
                           return "Toggled lock: " + j;
                         }});
      }
    } else if (page == "ee") {
      for (const char *axis : {"yaw", "roll", "pitch"}) {
        bool locked = node_ptr->ee_axis_locked(axis);
        std::string a(axis);
        items.push_back({"EE " + a + (locked ? "   LOCKED" : "   unlocked"), locked ? 2 : 1, "",
                         [node_ptr, a]() { return node_ptr->toggle_ee_lock(a); }});
      }
    } else if (page == "range") {
      for (const auto &sec : node_ptr->read_limit_profiles()) {
        std::string n = sec.name;
        items.push_back({"Load  " + n + (sec.global ? "  (global)" : "  (local)"), 0, "",
                         [node_ptr, n]() { return node_ptr->load_limit_profile(n); }});
      }
      items.push_back({"Clear local limits", 0, "",
                       [node_ptr]() { return node_ptr->clear_limit_profile(false); }});
      items.push_back({"Clear global limits", 0, "",
                       [node_ptr]() { return node_ptr->clear_limit_profile(true); }});
    }
    return items;
  });

  if (node->is_hardware_mode()) {
    RCLCPP_INFO(
        node->get_logger(),
        "Waiting up to 30s for stable /joint_states (>=95Hz for 1s)...");
    auto wait_start = std::chrono::steady_clock::now();
    auto window_start = wait_start;
    node->get_and_reset_joint_msg_count();
    bool stable = false;

    while (rclcpp::ok() && !stable && viewer.enabled()) {
      auto now = std::chrono::steady_clock::now();
      if (std::chrono::duration_cast<std::chrono::seconds>(now - wait_start)
              .count() > 30) {
        RCLCPP_WARN(
            node->get_logger(),
            "Timeout waiting for stable /joint_states! Starting anyway.");
        break;
      }
      if (std::chrono::duration_cast<std::chrono::milliseconds>(now -
                                                                window_start)
              .count() >= 1000) {
        int count = node->get_and_reset_joint_msg_count();
        RCLCPP_INFO(node->get_logger(), "/joint_states rate: %d Hz", count);
        if (count >= 95) {
          RCLCPP_INFO(
              node->get_logger(),
              "Stable /joint_states achieved! Performing initial sync...");
          stable = true;
          node->request_hardware_sync();
        }
        window_start = now;
      }

      // Render the viewer so the OS doesn't kill the unresponsive window
      viewer.render(d);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Wait for sync to actually complete
    while (rclcpp::ok() && node->is_sync_requested() && viewer.enabled()) {
      node->apply_hardware_sync(m, d);
      viewer.render(d);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Update targets to reflect the synced state
    node->get_targets(init_l, init_r);
  }

  // Main interaction loop
  int step_counter = 0;
  Eigen::Isometry3d prev_target_l = init_l;
  Eigen::Isometry3d prev_target_r = init_r;
  bool prev_rail_gs = node->is_rail_mode();
  // EE-mode idle sleep (see the solve dispatch below): false once a target is
  // converged/stalled and nothing new has arrived since -- the gradient step
  // is skipped entirely rather than re-chasing an already-met goal.
  bool ee_settled = false;
  // Last tick's achieved EE pose (map frame): what the arm was actually doing
  // when it last went to sleep. Used only by the idle-sleep wake-guard below
  // (NOT applied every tick -- see there for why).
  Eigen::Isometry3d prev_achieved_l = init_l;
  Eigen::Isometry3d prev_achieved_r = init_r;
  // Per-arm wake-ramp state: true while that arm's post-wake target is still
  // being leashed toward its (continuously updating) achieved pose, one tick
  // at a time, instead of a single clamp-then-fully-release. See the leash
  // block below for why this replaced the old one-shot wake-guard.
  bool ee_waking_l = false;
  bool ee_waking_r = false;
  int ee_wake_ramp_ticks_l = 0;
  // Previous tick's RAW (pre-clip) target: used ONLY for wake detection (see
  // below) -- NOT the clipped current_target_l/r used everywhere else.
  Eigen::Isometry3d prev_raw_target_l = init_l;
  Eigen::Isometry3d prev_raw_target_r = init_r;
  int ee_wake_ramp_ticks_r = 0;
  constexpr int kMaxWakeRampTicks = 100;  // ~1s at the 100Hz control rate: safety cutoff only
  // Ticks since the raw target last moved (either arm) beyond the wake
  // threshold -- i.e. how long ago the operator was last actively
  // commanding motion. Confirmed empirically (disable_idle_sleep test) that
  // idle-sleep is the cause of a reported "stuck then jump" symptom even
  // with wake detection already fixed to use the raw (unleashed) target:
  // res.stalled is a plateau heuristic on error-improvement RATE, which can
  // read as flat even under continuous operator input once clip_target's
  // leash keeps the tracked error small and roughly constant tick to tick
  // (see clip_target's own comment). So res.stalled alone was letting the
  // solver fall asleep mid-teleop, and each subsequent wake -- even though
  // correctly detected and correctly ramped -- was a perceptible hitch. Only
  // let stalled count as "settled" once the operator has ALSO been inactive
  // for a short window; still-active input never sleeps, no matter how flat
  // the error-improvement rate reads.
  int ticks_since_raw_move = 1'000'000;  // start "long inactive" so genuine idle can still sleep
  constexpr int kRecentActivityTicks = 15;  // ~150ms at 100Hz

  // /ik_solver/debug bookkeeping
  uint64_t debug_tick = 0;
  auto prev_tick_start = std::chrono::steady_clock::now();
  std::vector<std::string> dbg_joint_names(m->nq);
  for (int j = 0; j < m->njnt; ++j) {
    const char *jn = mj_id2name(m, mjOBJ_JOINT, j);
    int adr = m->jnt_qposadr[j];
    int n = (m->jnt_type[j] == mjJNT_FREE) ? 7 : (m->jnt_type[j] == mjJNT_BALL) ? 4 : 1;
    for (int k = 0; k < n && adr + k < m->nq; ++k)
      dbg_joint_names[adr + k] = std::string(jn ? jn : "?") + (n > 1 ? "_" + std::to_string(k) : "");
  }

  // ── auto-unstick + acceleration cap setup ──
  int adr14[14];
  for (int i = 0; i < 14; ++i) {
    const std::string n = std::string("arm_") + (i < 7 ? "l" : "r") + "_joint" + std::to_string(i % 7 + 1);
    adr14[i] = m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, n.c_str())];
  }
  const int lift_jid = mj_name2id(m, mjOBJ_JOINT, "lift_joint");
  const int adr_lift = lift_jid >= 0 ? m->jnt_qposadr[lift_jid] : -1;
  auto q14_now = [&]() {
    Eigen::Matrix<double, 14, 1> q;
    for (int i = 0; i < 14; ++i) q[i] = d->qpos[adr14[i]];
    return q;
  };
  std::unique_ptr<ffw_unstick::Planner> planner;
  if (node->get_parameter("unstick_enabled").as_bool()) {
    ffw_unstick::Options uo;
    uo.threads = std::max<int>(1, node->get_parameter("unstick_threads").as_int());
    planner = std::make_unique<ffw_unstick::Planner>(m, col_cfg, uo);  // plans respect the current d_safe
    planner->setLimits(node->get_parameter("unstick_max_vel").as_double(),
                       node->get_parameter("unstick_max_acc").as_double());
    planner->setBaseQpos(d->qpos);
    RCLCPP_INFO(node->get_logger(), "[unstick] native planner ready (%d threads)", uo.threads);
  }
  ffw_teleop::AutoUnstick au[2] = {ffw_teleop::AutoUnstick(planner.get(), 'l'),
                                   ffw_teleop::AutoUnstick(planner.get(), 'r')};
  ffw_teleop::Vec7 unstick_qprev[2] = {q14_now().head<7>(), q14_now().tail<7>()};
  int unstick_drawn[2] = {-1, -1};
  mjData *dk = mj_makeData(m);  // scratch data for drawing the planned gripper paths
  const auto unstick_t0 = std::chrono::steady_clock::now();
  Eigen::Matrix<double, 14, 1> cmd_q = q14_now(), cmd_v = Eigen::Matrix<double, 14, 1>::Zero();
  bool cmd_valid = false;

  // Fixed 100 Hz clock (absolute deadlines: work + render time does not add to the period). If a tick overruns by
  // more than 50 ms the clock re-anchors instead of bursting to catch up.
  auto next_tick = std::chrono::steady_clock::now();
  while (viewer.enabled() && rclcpp::ok()) {
    const auto tick_start = std::chrono::steady_clock::now();
    const double unstick_now = std::chrono::duration<double>(tick_start - unstick_t0).count();
    if (planner) planner->setBaseQpos(d->qpos);  // head etc. for the next plan
    const Eigen::Matrix<double, 14, 1> q14_tick_start = q14_now();
    if (cmd_valid && (q14_tick_start - cmd_q).cwiseAbs().maxCoeff() > 1e-9) cmd_valid = false;  // moved elsewhere
    const double loop_dt = std::chrono::duration<double>(tick_start - prev_tick_start).count();
    prev_tick_start = tick_start;
    bool solved_this_tick = false;
    double solve_time = 0.0;
    Eigen::Isometry3d dbg_target_l = Eigen::Isometry3d::Identity(), dbg_target_r = Eigen::Isometry3d::Identity();
    if (node->collision_scale() != applied_collision_scale) {
      apply_collision_scale(node->collision_scale());
    }
    // Rail mode owns the tick: read once, gate everything below on it.
    bool rail_gs = node->is_rail_mode();
    if (rail_gs != prev_rail_gs) {
      if (rail_gs) {
        node->on_rail_engage(m, d);  // EE -> rail: don't let a pending sync/homing fight the snap
      } else {
        if (node->is_hardware_mode()) {
          node->request_hardware_sync();  // rail -> EE: resume synced to the real robot
        }
        // The arm just settled wherever the rail left it; the mapper
        // (joy_hand) knows nothing about that move. Same notification a pose
        // load / home reset already sends it (see the homing block below):
        // re-base ee_goal_ onto the achieved pose, or the next mapper delta /
        // quest goal picks up from the stale pre-rail pose and lurches back
        // toward it -- this is what pulled the arm after the last rail test.
        // This is a resync, not a command: it must not itself wake the
        // solve -- target_l_/r_ already equal the achieved pose (FK-adopt),
        // so there is nothing to chase. Only a genuinely new EE move (caught
        // by target_moved below) sets ee_settled = false.
        node->publish_pose_changed();
      }
      prev_rail_gs = rail_gs;
    }

    solver_cfg.frozen_joints = node->get_frozen_joints();
    solver_cfg.left_weight_scale = node->is_left_arm_enabled() ? 1.0 : 0.0;
    solver_cfg.right_weight_scale = node->is_right_arm_enabled() ? 1.0 : 0.0;

    Eigen::Vector3d obs_pos;
    Eigen::Quaterniond obs_quat;
    if (node->get_obstacle_pose(obs_pos, obs_quat)) {
      int body_id = mj_name2id(m, mjOBJ_BODY, "dynamic_obstacle");
      if (body_id >= 0) {
        int mocap_id = m->body_mocapid[body_id];
        if (mocap_id >= 0) {
          d->mocap_pos[3 * mocap_id + 0] = obs_pos.x();
          d->mocap_pos[3 * mocap_id + 1] = obs_pos.y();
          d->mocap_pos[3 * mocap_id + 2] = obs_pos.z();
          
          double q_norm = obs_quat.norm();
          if (std::abs(q_norm - 1.0) < 0.1) {
            d->mocap_quat[4 * mocap_id + 0] = obs_quat.w();
            d->mocap_quat[4 * mocap_id + 1] = obs_quat.x();
            d->mocap_quat[4 * mocap_id + 2] = obs_quat.y();
            d->mocap_quat[4 * mocap_id + 3] = obs_quat.z();
          } else {
            d->mocap_quat[4 * mocap_id + 0] = 1.0;
            d->mocap_quat[4 * mocap_id + 1] = 0.0;
            d->mocap_quat[4 * mocap_id + 2] = 0.0;
            d->mocap_quat[4 * mocap_id + 3] = 0.0;
          }
        }
      }
    }

    // A real /joint_states-driven head snap must not fight the rail.
    if (!rail_gs) node->apply_continuous_head_sync(m, d);

    Eigen::Isometry3d current_target_l, current_target_r;
    node->get_targets(current_target_l, current_target_r);

    // Clear early-stopping history if the target has moved
    if (!current_target_l.isApprox(prev_target_l, 1e-6) ||
        !current_target_r.isApprox(prev_target_r, 1e-6)) {
      err_hist.clear();
    }
    // Coarser than the isApprox check above (which also fires on float noise,
    // fine for an err_hist reset): waking the idle-sleep gate below needs an
    // actually-new goal, not sensor jitter re-asserting an unchanged target.
    // Thresholds are tunable params (ee_wake_pos_threshold_m/
    // ee_wake_rot_threshold_rad), not hardcoded, so they can be dialed down
    // live to catch a genuinely small/gentle input that joy_hand.cpp's cubic
    // response curve has heavily attenuated, without requiring the operator
    // to push hard enough to "break through" a fixed threshold.
    auto target_moved = [&node](const Eigen::Isometry3d &a, const Eigen::Isometry3d &b) {
      if ((a.translation() - b.translation()).norm() > node->ee_wake_pos_threshold_m()) return true;
      Eigen::AngleAxisd aa(a.rotation() * b.rotation().transpose());
      return std::abs(aa.angle()) > node->ee_wake_rot_threshold_rad();
    };
    // Wake detection uses the RAW (pre-clip) target, NOT current_target_l/r.
    // clip_target() runs unconditionally every tick (even while "asleep"),
    // continuously re-pinning target_l_/r_ to within ~1cm of a frozen
    // achieved pose -- so while asleep, the CLIPPED target barely moves
    // tick-to-tick even though the operator keeps commanding motion and the
    // underlying raw/accumulated goal keeps drifting further away
    // underneath (accum_l_trans_/accum_r_trans_ are deliberately never
    // leashed -- see clip_target's comment). Comparing clipped-target deltas
    // for the wake check meant the solver could stay "asleep" indefinitely
    // under continuous input, only waking once the clip-pinned value
    // happened to jump far enough -- at which point it resumed chasing the
    // ENTIRE unclamped backlog in one jump. Raw isn't leash-suppressed, so
    // it correctly reflects live operator intent on both the mapper/
    // SpaceMouse delta path (raw_target_l_/r_ = the true unclamped
    // accumulated goal) and the quest path (raw_target_l_/r_ = quest's own
    // continuously-updating leashed target, which still moves every active
    // tick) -- see the raw_target_l_/r_ assignments throughout this file.
    Eigen::Isometry3d raw_target_l, raw_target_r;
    node->get_raw_targets(raw_target_l, raw_target_r);
    // Snapshot pre-wake state for the ee_sleep_debug log below: was the
    // solver asleep going into this tick, and did this tick's target
    // actually cross the wake threshold (vs. is_solving_to_home forcing a
    // solve regardless)?
    bool ee_settled_before_check = ee_settled;
    bool woke_l = target_moved(raw_target_l, prev_raw_target_l);
    bool woke_r = target_moved(raw_target_r, prev_raw_target_r);
    bool woke_this_tick = woke_l || woke_r;
    if (woke_this_tick) {
      ee_settled = false;
      ticks_since_raw_move = 0;
    } else if (ticks_since_raw_move < 1'000'000) {
      ++ticks_since_raw_move;
    }
    if (ee_settled_before_check && woke_l && !ee_waking_l) {
      ee_waking_l = true;
      ee_wake_ramp_ticks_l = 0;
    }
    if (ee_settled_before_check && woke_r && !ee_waking_r) {
      ee_waking_r = true;
      ee_wake_ramp_ticks_r = 0;
    }
    if (node->ee_sleep_debug() && ee_settled_before_check && woke_this_tick) {
      RCLCPP_INFO(node->get_logger(),
        "[EE_SLEEP] wake: |dL_raw|=%.4fm |dR_raw|=%.4fm (raw target crossed "
        "the %.4fm/%.4frad wake threshold)",
        (raw_target_l.translation() - prev_raw_target_l.translation()).norm(),
        (raw_target_r.translation() - prev_raw_target_r.translation()).norm(),
        node->ee_wake_pos_threshold_m(), node->ee_wake_rot_threshold_rad());
    }
    prev_raw_target_l = raw_target_l;
    prev_raw_target_r = raw_target_r;
    // Wake-ramp: while an arm is "waking" (ee_waking_l/r), bound EVERY tick's
    // target to the same leash clip_target() applies everywhere else,
    // pulling it at most kMaxDist/kMaxAngle closer to that arm's own
    // continuously-updating prev_achieved_l/r each tick -- a smooth,
    // bounded-velocity catch-up toward wherever the operator is currently
    // commanding, instead of the old single-tick clamp immediately followed
    // by a fully unclamped jump to the raw target. This is local to
    // current_target_l/r for this tick only; it does NOT touch target_l_/r_,
    // so normal per-tick tracking speed is unaffected once the ramp ends.
    // Without leashing at all here, target_l_/r_ can sit at whatever raw,
    // un-leashed value the mapper's ROS-thread callback last wrote during the
    // idle gap (clip_target() only re-clamps it at the end of THIS loop, i.e.
    // one tick too late), so the first resumed solveStep() would chase that
    // raw target directly -- an oversized step right after the "asleep"
    // delay. A tighter, always-on leash (clip before every solveStep,
    // unconditionally) was tried instead and reverted: it capped ordinary
    // tracking speed to the leash rate on every tick, not just the wake
    // transient, and made all motion several times slower -- this leash
    // must stay scoped to ee_waking_l/r, never applied outside a wake ramp.
    auto leash_local = [](Eigen::Isometry3d &target,
                          const Eigen::Isometry3d &achieved) -> bool {
      constexpr double kMaxDist = 0.01;   // mirrors clip_target's default
      constexpr double kMaxAngle = 0.1;
      bool clamped = false;
      Eigen::Vector3d err = target.translation() - achieved.translation();
      if (err.norm() > kMaxDist) {
        target.translation() =
            achieved.translation() + err.normalized() * kMaxDist;
        clamped = true;
      }
      Eigen::AngleAxisd err_rot(target.linear() *
                                achieved.linear().transpose());
      if (std::abs(err_rot.angle()) > kMaxAngle) {
        Eigen::AngleAxisd clamped_rot(kMaxAngle * (err_rot.angle() > 0 ? 1 : -1),
                                      err_rot.axis());
        target.linear() = clamped_rot.toRotationMatrix() * achieved.linear();
        clamped = true;
      }
      return clamped;
    };
    if (ee_waking_l) {
      bool still_clamping = leash_local(current_target_l, prev_achieved_l);
      ++ee_wake_ramp_ticks_l;
      if (!still_clamping || ee_wake_ramp_ticks_l > kMaxWakeRampTicks) {
        if (node->ee_sleep_debug()) {
          RCLCPP_INFO(node->get_logger(),
            "[EE_SLEEP] wake-ramp end (L): ticks=%d converged=%d",
            ee_wake_ramp_ticks_l, still_clamping ? 0 : 1);
        }
        ee_waking_l = false;
        ee_wake_ramp_ticks_l = 0;
      }
    }
    if (ee_waking_r) {
      bool still_clamping = leash_local(current_target_r, prev_achieved_r);
      ++ee_wake_ramp_ticks_r;
      if (!still_clamping || ee_wake_ramp_ticks_r > kMaxWakeRampTicks) {
        if (node->ee_sleep_debug()) {
          RCLCPP_INFO(node->get_logger(),
            "[EE_SLEEP] wake-ramp end (R): ticks=%d converged=%d",
            ee_wake_ramp_ticks_r, still_clamping ? 0 : 1);
        }
        ee_waking_r = false;
        ee_wake_ramp_ticks_r = 0;
      }
    }
    prev_target_l = current_target_l;
    prev_target_r = current_target_r;

    // Run one gradient step continuously in ALL modes.
    // In BASE mode, targets are stationary except for synchronized Z movement.
    ffw_ik::SolverConfig active_cfg = solver_cfg;
    active_cfg.tolerance = node->ik_tolerance(solver_cfg.tolerance);
    if (node->is_solving_to_home()) {
      active_cfg.joint_vel_limit = 0.5; // limit to 0.5 rad/s for slow/safe homing/solving
    } else {
      // adaptive_step: step fraction from the larger of the two arms' target-vs-achieved gap
      auto gap = [](const Eigen::Isometry3d &tgt, const Eigen::Isometry3d &ach, double &dp, double &dr) {
        dp = (tgt.translation() - ach.translation()).norm();
        dr = std::abs(Eigen::AngleAxisd(tgt.rotation() * ach.rotation().transpose()).angle());
      };
      double pl, rl, pr, rr;
      gap(current_target_l, prev_achieved_l, pl, rl);
      gap(current_target_r, prev_achieved_r, pr, rr);
      if (node->fine_step() > 0.0) {
        // continuous: fine_step at zero error decaying to step_size, from the larger arm's weighted pose error
        const double e = std::max(std::hypot(pl, solver_cfg.ori_weight * rl), std::hypot(pr, solver_cfg.ori_weight * rr));
        active_cfg.step_size = solver_cfg.step_size +
                               (node->fine_step() - solver_cfg.step_size) * std::exp(-e / node->fine_radius());
      } else {
        active_cfg.step_size = node->adaptive_step_size(std::max(pl, pr), std::max(rl, rr), solver_cfg.step_size);
      }
    }

    ffw_ik::StepResult res;
    // auto-unstick gate: spacemouse ARM teleop only (no rail, homing, sync, quest goal)
    const bool unstick_allowed = planner && node->get_mode() == "ARM" && !rail_gs && !node->is_solving_to_home() &&
                                 !node->is_sync_requested();
    int unstick_playing = -1, unstick_done = -1;
    for (int a = 0; a < 2; ++a)
      if (au[a].state() == ffw_teleop::AutoUnstick::PLAYING) unstick_playing = a;
    if (unstick_playing >= 0 && !unstick_allowed) {
      au[unstick_playing].abort(rail_gs ? "rail mode" : node->is_solving_to_home() ? "homing" : "mode / sync");
      unstick_done = unstick_playing;
    } else if (unstick_playing >= 0) {
      // the plan drives this arm: no solveStep, the other arm holds still (the plan assumes it does)
      const int a = unstick_playing;
      bool prec = false, done = false;
      const ffw_teleop::Vec7 x = au[a].play(node->push(a, prec), done);
      for (int i = 0; i < 7; ++i) d->qpos[adr14[7 * a + i]] = x[i];
      if (done) unstick_done = a;
      ee_settled = false;
    }
    if (unstick_playing >= 0) {
      mj_fwdPosition(m, d);
      solver.computeContacts(d, active_cfg.topk_contacts, res.contacts, &col_cfg);
      res.min_dist = res.contacts.closest.empty() ? 0.30 : res.contacts.closest.front().dist;
      res.converged = true;
    } else if (!rail_gs) {
      // Idle sleep: once the target is converged/stalled and nothing new has
      // arrived (target_moved above), skip the gradient step entirely and
      // hold the current qpos -- mirrors apply_rail_sync's own rail_dirty_
      // hold-on-stale-tick. A real EE command re-arms this; OverrideCmd
      // already drives its own cadence through the rail branch below.
      // res.stalled DOES count as settled -- but ONLY once the operator has
      // also been inactive for a short window (ticks_since_raw_move). An
      // earlier attempt to exclude stalled entirely (only sleep on
      // res.converged/early_converged) regressed normal teleop -- the hard
      // tolerance check (solveStep's `error < cfg.tolerance`) is a tight
      // bound that a damped/regularized gradient step approaches
      // asymptotically, so ordinary tracking routinely stalls (rate below
      // ee_improvement_rate) well before crossing it. Without stalled
      // counting as settled AT ALL, every release of the input made the arm
      // visibly creep toward the target for several seconds (chasing the
      // last few mm) before finally sleeping.
      //
      // But unconditionally letting stalled count as settled regressed the
      // opposite way: confirmed via disable_idle_sleep isolation testing
      // that idle-sleep itself was the cause of a reported "stuck then jump"
      // symptom during ACTIVE, continuous teleop -- res.stalled's plateau
      // heuristic (error-improvement rate over a window) can read as flat
      // even while the operator keeps commanding motion, because
      // clip_target's leash keeps the tracked error small and roughly
      // constant tick to tick. That put the solver to sleep mid-teleop, and
      // every subsequent wake -- even correctly detected and correctly
      // ramped -- was a perceptible hitch. Gating stalled on recent operator
      // inactivity keeps the fast-settle-on-release behavior (nothing here
      // changes once ticks_since_raw_move crosses the window) while never
      // sleeping mid-input.
      bool operator_recently_active = ticks_since_raw_move < kRecentActivityTicks;
      if (!ee_settled || node->is_solving_to_home() || node->disable_idle_sleep()) {
        const auto solve_t0 = std::chrono::steady_clock::now();
        res = solver.solveStep(d, current_target_l, current_target_r, active_cfg,
                               col_cfg, err_hist, dist_hist);
        if (node->accel_limit() > 0.0 && cmd_valid && !node->is_solving_to_home()) {
          // one factor a in [0,1] for all arm joints: |a*vd - v| <= A*dt per joint (direction kept)
          const double dt = 0.01, dvm = node->accel_limit() * dt;
          double hi = 1.0;
          for (int i = 0; i < 14; ++i) {
            const double vd = (d->qpos[adr14[i]] - cmd_q[i]) / dt;
            if (std::abs(vd) < 1e-12) continue;
            hi = std::min(hi, std::max((cmd_v[i] + dvm) / vd, (cmd_v[i] - dvm) / vd));
          }
          const double ac = std::clamp(hi, 0.0, 1.0);
          if (ac < 1.0)
            for (int i = 0; i < 14; ++i) d->qpos[adr14[i]] = cmd_q[i] + ac * (d->qpos[adr14[i]] - cmd_q[i]);
        }
        solve_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - solve_t0).count();
        solved_this_tick = true;
        dbg_target_l = current_target_l;
        dbg_target_r = current_target_r;
        ee_settled = res.converged || res.early_converged ||
                    (res.stalled && !operator_recently_active);
        if (node->ee_sleep_debug() && ee_settled && !ee_settled_before_check) {
          RCLCPP_INFO(node->get_logger(),
            "[EE_SLEEP] sleep: converged=%d early=%d stalled=%d "
            "recently_active=%d err=%.4f",
            res.converged, res.early_converged, res.stalled,
            operator_recently_active, res.error);
        }
      } else {
        solver.computeContacts(d, active_cfg.topk_contacts, res.contacts, &col_cfg);
        res.min_dist = res.contacts.closest.empty() ? 0.30 : res.contacts.closest.front().dist;
        res.converged = true;
      }
    } else {
      // Rail mode owns the tick: apply_rail_sync's correction (function B,
      // exits on its own critical check) *is* this tick's solve — never
      // stack solveStep's equilibrium chase on top of it. apply_rail_sync
      // gates itself on rail_dirty_ (hold on a stale tick, nothing moves).
      // Still refresh contacts for the viewer/collision-debug code below.
      node->apply_rail_sync(m, d, solver, active_cfg, col_cfg);
      solver.computeContacts(d, active_cfg.topk_contacts, res.contacts, &col_cfg);
      res.min_dist = res.contacts.closest.empty() ? 0.30 : res.contacts.closest.front().dist;
    }

    if (node->is_solving_to_home()) {
      node->increment_homing_ticks();
      bool arrived = (res.error < 2.0 * active_cfg.tolerance);

      static int stall_counter = 0;
      if (res.stalled) {
        stall_counter++;
      } else {
        stall_counter = 0;
      }

      bool timeout = (node->get_homing_ticks() > 500); // 5 seconds timeout
      bool stalled = (stall_counter > 50); // 0.5s solver stall/stagnation limit

      if (arrived || timeout || stalled) {
        node->stop_solving_to_home();
        stall_counter = 0;
        // The arm just settled at a loaded pose / home-reset posture that the
        // mapper knows nothing about: tell joy_hand to re-base its ee_goal_
        // onto the new achieved pose, or the limit profile clamps the stale
        // pre-load goal and the effective range shifts by the displacement.
        node->publish_pose_changed();
        if (arrived) {
          RCLCPP_INFO(node->get_logger(), "Robot has successfully arrived at target posture. Teleop resumed.");
        } else if (timeout) {
          RCLCPP_WARN(node->get_logger(), "Homing/Target-seeking timed out (5s limit). Resuming teleop at current state.");
        } else {
          RCLCPP_WARN(node->get_logger(), "Homing/Target-seeking stagnated/stalled. Resuming teleop at current state.");
        }
      }
    }

    viewer.setCollisions(res.contacts.closest);

    if (node->is_collision_debug_enabled()) {
      ffw_collision_checker::msg::CollisionDebug debug_msg;
      bool found_close_contact = false;
      for (const auto &c : res.contacts.closest) {
        if (c.dist < c.margin * 1.5 && c.dist > -0.3) {
          found_close_contact = true;
          const char *g1_name = mj_id2name(m, mjOBJ_GEOM, c.geom1);
          const char *g2_name = mj_id2name(m, mjOBJ_GEOM, c.geom2);
          const char *b1_name = mj_id2name(m, mjOBJ_BODY, c.body1);
          const char *b2_name = mj_id2name(m, mjOBJ_BODY, c.body2);
          
          debug_msg.geom1_names.push_back(g1_name ? g1_name : "unnamed");
          debug_msg.geom2_names.push_back(g2_name ? g2_name : "unnamed");
          debug_msg.body1_names.push_back(b1_name ? b1_name : "unnamed");
          debug_msg.body2_names.push_back(b2_name ? b2_name : "unnamed");
          debug_msg.distances.push_back(c.dist);
          debug_msg.p1_x.push_back(c.p1.x());
          debug_msg.p1_y.push_back(c.p1.y());
          debug_msg.p1_z.push_back(c.p1.z());
          debug_msg.p2_x.push_back(c.p2.x());
          debug_msg.p2_y.push_back(c.p2.y());
          debug_msg.p2_z.push_back(c.p2.z());
        }
      }
      if (found_close_contact) {
        node->publish_collision_debug(debug_msg);
      }
    }

    // Print solver status every 20 ticks or if stalled
    if (++step_counter % 20 == 0 || res.stalled) {
      // Reduced verbosity
    }

    // Rail owns the gripper too while it's driving (apply_rail_sync maps
    // gripper_l/r_joint1 straight into gripper_l_pos_/gripper_r_pos_ above);
    // without this gate, a quest in TRACK state would overwrite that on the
    // very next line every tick, fighting the rail's gripper command.
    if (!rail_gs) node->update_grippers(m, d);

    // A homing trigger or a real /joint_states snapshot must not fight the
    // rail; a request made during rail mode stays pending and is processed
    // once rail mode is exited.
    if (!rail_gs) {
      node->apply_home_reset(m, d);
      node->apply_pose_load(m, d);

      // Process any hardware sync requests before mj_fwdPosition
      node->apply_hardware_sync(m, d);
    }

    // Sync grippers and mimics to MuJoCo qpos
    node->apply_gripper_sync(m, d);

    // Refresh poses + contacts for the leash and rendering. Position stage
    // only: nothing here reads forces/accelerations, and the full mj_forward
    // contact-force solve grew ~3x with newer MuJoCo's contact counts.
    mj_fwdPosition(m, d);

    // Dynamic error-bounding clamp (Leash)
    Eigen::Isometry3d achieved_l = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d achieved_r = Eigen::Isometry3d::Identity();
    if (left_id >= 0) {
      achieved_l.translation() =
          Eigen::Vector3d::Map(d->site_xpos + 3 * left_id);
      achieved_l.linear() =
          Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
              d->site_xmat + 9 * left_id)
              .cast<double>();
    }
    if (right_id >= 0) {
      achieved_r.translation() =
          Eigen::Vector3d::Map(d->site_xpos + 3 * right_id);
      achieved_r.linear() =
          Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>>(
              d->site_xmat + 9 * right_id)
              .cast<double>();
    }
    // ── auto-unstick: handback, or one stall detector per arm ──
    if (unstick_done >= 0) {
      const int a = unstick_done;
      node->unstick_end_hold(achieved_l, achieved_r);
      au[a].handback(unstick_now);
      node->publish_unstick_event(std::string("handback ") + (a ? "right" : "left"));
      err_hist.clear();
      dist_hist.clear();
      ee_settled = false;
      prev_target_l = achieved_l;
      prev_target_r = achieved_r;
      prev_raw_target_l = achieved_l;
      prev_raw_target_r = achieved_r;
    } else if (unstick_playing < 0) {
      for (int a = 0; a < 2; ++a) {
        bool prec = false;
        const Eigen::Vector3d push = node->push(a, prec);
        if (!unstick_allowed || node->goal_from_quest(a)) {
          au[a].pause();
          continue;
        }
        const Eigen::Matrix<double, 14, 1> q14 = q14_now();
        if (au[a].tick(unstick_now, push, prec, (a ? achieved_r : achieved_l).translation(), q14,
                       adr_lift >= 0 ? d->qpos[adr_lift] : 0.0)) {
          au[a].startPlayback(q14.segment<7>(7 * a), unstick_qprev[a]);
          au[1 - a].pause();
          node->unstick_begin_hold();
          node->publish_unstick_event(std::string("start ") + (a ? "right" : "left"));
          break;
        }
      }
    }
    unstick_qprev[0] = q14_tick_start.head<7>();
    unstick_qprev[1] = q14_tick_start.tail<7>();
    if (planner) {
      for (int a = 0; a < 2; ++a) {
        if (au[a].version() != unstick_drawn[a]) {  // (re)compute the planned gripper path for the viewer
          unstick_drawn[a] = au[a].version();
          std::vector<Eigen::Vector3d> path;
          const auto &P = au[a].shownPlan();
          const int site = a ? right_id : left_id;
          mju_copy(dk->qpos, d->qpos, m->nq);
          for (size_t i = 0; site >= 0 && i < P.size(); i += 5) {
            for (int j = 0; j < 7; ++j) dk->qpos[adr14[7 * a + j]] = P[i][j];
            mj_kinematics(m, dk);
            path.emplace_back(dk->site_xpos[3 * site], dk->site_xpos[3 * site + 1], dk->site_xpos[3 * site + 2]);
          }
          viewer.setUnstickPath(a, path);
        }
        const bool pl = au[a].state() == ffw_teleop::AutoUnstick::PLAYING;
        const std::string st = au[a].status();
        viewer.setUnstickGauge(a, std::string(a ? "RIGHT: " : "LEFT: ") + st,
                               pl ? au[a].progress() : au[a].stuckTime() / 2.0, pl);
      }
      node->publish_unstick_status("L: " + au[0].status() + " | R: " + au[1].status());
    }

    // Feed the achieved pose to the quest pose callbacks (ROS thread) so they
    // can leash the absolute goal against it.
    node->set_achieved_poses(achieved_l, achieved_r, left_id >= 0, right_id >= 0);
    // §10 quest slow->fast debug: ground truth on why APPROACH error never
    // falls below threshold. raw target = pre-clip (as the mapper delta
    // landed), current target = what solveStep chased this tick, achieved =
    // MuJoCo site. Throttled to 0.2s.
    if (node->quest_debug_solver()) {
      static auto last_qs_print = std::chrono::steady_clock::now();
      auto qs_now = std::chrono::steady_clock::now();
      if (std::chrono::duration<double>(qs_now - last_qs_print).count() >= 0.2) {
        last_qs_print = qs_now;
        Eigen::Isometry3d raw_l, raw_r;
        node->get_raw_targets(raw_l, raw_r);
        RCLCPP_INFO(
            node->get_logger(),
            "[SOLVER] L tgt=(%.3f %.3f %.3f) raw=(%.3f %.3f %.3f) ach=(%.3f %.3f %.3f) |clip-ach|L=%.4f |raw-ach|L=%.4f |raw-clip|L=%.4f | R tgt=(%.3f %.3f %.3f) raw=(%.3f %.3f %.3f) ach=(%.3f %.3f %.3f) |clip-ach|R=%.4f |raw-ach|R=%.4f err=%.4f conv=%d stalled=%d dist=%.4f nC=%d",
            current_target_l.translation().x(), current_target_l.translation().y(),
            current_target_l.translation().z(), raw_l.translation().x(),
            raw_l.translation().y(), raw_l.translation().z(),
            achieved_l.translation().x(), achieved_l.translation().y(),
            achieved_l.translation().z(),
            (current_target_l.translation() - achieved_l.translation()).norm(),
            (raw_l.translation() - achieved_l.translation()).norm(),
            (raw_l.translation() - current_target_l.translation()).norm(),
            current_target_r.translation().x(), current_target_r.translation().y(),
            current_target_r.translation().z(), raw_r.translation().x(),
            raw_r.translation().y(), raw_r.translation().z(),
            achieved_r.translation().x(), achieved_r.translation().y(),
            achieved_r.translation().z(),
            (current_target_r.translation() - achieved_r.translation()).norm(),
            (raw_r.translation() - achieved_r.translation()).norm(),
            res.error, res.converged, res.stalled, res.min_dist,
            res.contacts.total_contacts);
        // §10 CBF wall: the body pair at the closest contact and how many CBF
        // rows the QP enforced (contacts within collision_margin). dist is the
        // same closest gap as above; the names discriminate a central
        // torso/head wall from a self-collision or the opposite arm.
        int n_within = 0;
        for (const auto &c : res.contacts.closest) {
          if (c.clearance() > 0.0) break;
          ++n_within;
        }
        const char *b1 = nullptr, *b2 = nullptr;
        double cdist = res.min_dist;
        if (!res.contacts.closest.empty()) {
          const auto &c0 = res.contacts.closest.front();
          b1 = mj_id2name(m, mjOBJ_BODY, c0.body1);
          b2 = mj_id2name(m, mjOBJ_BODY, c0.body2);
          cdist = c0.dist;
        }
        RCLCPP_INFO(node->get_logger(),
          "[SOLVER] wall dist=%.4f within=%d block=%s<->%s",
          cdist, n_within,
          b1 ? b1 : "?", b2 ? b2 : "?");
      }
    }

    // Publish the achieved EE pose in map frame (not the commanded target —
    // the setpoint can lag the site after clipping/IK).
    node->publish_achieved_poses(achieved_l, achieved_r,
                                 left_id >= 0, right_id >= 0);
    // Real-robot EE vs IK-achieved EE (m, L1), per arm: FK the newest
    // /joint_states on the scratch real_d (never the live sim data), then
    // measure against the achieved site. NaN / "--" until the first
    // /joint_states arrives.
    Eigen::Isometry3d real_l = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d real_r = Eigen::Isometry3d::Identity();
    bool valid_real_l = false, valid_real_r = false;
    bool real_seen = node->fk_latest_real_ee(m, d, real_d, real_l, real_r,
                                             valid_real_l, valid_real_r);
    double real_err_l = (real_seen && valid_real_l)
        ? (real_l.translation() - achieved_l.translation()).cwiseAbs().sum()
        : std::numeric_limits<double>::quiet_NaN();
    double real_err_r = (real_seen && valid_real_r)
        ? (real_r.translation() - achieved_r.translation()).cwiseAbs().sum()
        : std::numeric_limits<double>::quiet_NaN();
    viewer.setRealEEError(real_err_l, real_err_r, real_seen && valid_real_l,
                          real_seen && valid_real_r);
    node->publish_real_ee_error(real_err_l, real_err_r,
                                real_seen && valid_real_l,
                                real_seen && valid_real_r);
    node->clip_target(achieved_l, achieved_r,
                      node->clip_leash_max_dist_m(), node->clip_leash_max_angle_rad());

    // Update target variables so the viewer spheres reflect the clipped target
    node->get_targets(current_target_l, current_target_r);
    node->publish_target_poses(current_target_l, current_target_r);

    {
      auto toPose = [](const Eigen::Isometry3d &T) {
        geometry_msgs::msg::Pose p;
        p.position.x = T.translation().x();
        p.position.y = T.translation().y();
        p.position.z = T.translation().z();
        Eigen::Quaterniond q(T.rotation());
        p.orientation.w = q.w();
        p.orientation.x = q.x();
        p.orientation.y = q.y();
        p.orientation.z = q.z();
        return p;
      };
      ffw_collision_checker::msg::SolverDebug dbg;
      dbg.tick = debug_tick++;
      dbg.loop_dt = loop_dt;
      dbg.solve_time = solve_time;
      dbg.mode = node->get_mode();
      dbg.rail_mode = rail_gs;
      dbg.solving_to_home = node->is_solving_to_home();
      dbg.solved = solved_this_tick;
      dbg.ee_settled = ee_settled;
      dbg.operator_recently_active = ticks_since_raw_move < kRecentActivityTicks;
      dbg.ticks_since_raw_move = std::min(ticks_since_raw_move, 1'000'000);
      dbg.step_size = active_cfg.step_size;
      dbg.converged = res.converged;
      dbg.early_converged = res.early_converged;
      dbg.stalled = res.stalled;
      dbg.error = res.error;
      dbg.min_dist = res.min_dist;
      dbg.min_clearance = res.min_clearance;
      dbg.objective_total = res.objective_total;
      dbg.nullspace_weight = solved_this_tick ? solver.getLastActiveNullSpaceWeight() : 0.0;
      dbg.fold_leak = solved_this_tick ? solver.getLastFoldLeak() : 0.0;
      Eigen::Isometry3d raw_l, raw_r;
      node->get_raw_targets(raw_l, raw_r);
      dbg.raw_target_l = toPose(raw_l);
      dbg.raw_target_r = toPose(raw_r);
      dbg.target_l = toPose(dbg_target_l);
      dbg.target_r = toPose(dbg_target_r);
      dbg.frozen_joints = active_cfg.frozen_joints;
      dbg.joint_names = dbg_joint_names;
      dbg.qpos.assign(d->qpos, d->qpos + m->nq);
      const Eigen::VectorXd &dq = solver.getLastDq();
      if (solved_this_tick && dq.size() == m->nv) dbg.dq.assign(dq.data(), dq.data() + dq.size());
      node->publish_solver_debug(dbg);
    }

    // Carry this tick's achieved pose forward: it's what the wake-guard above
    // uses next time the solver has to resume from idle-sleep.
    prev_achieved_l = achieved_l;
    prev_achieved_r = achieved_r;

    if (wall_geom >= 0) {
      // Virtual wall force: the IK keeps each arm >= d_safe off the wall, so
      // there is no physical contact. When an arm is held at the wall (within
      // d_safe + 1 cm), F = K * (clipped target - achieved EE) . (into wall),
      // i.e. how hard the operator pushes the goal past where the arm stopped.
      const double k = node->get_parameter("wall_force_k").as_double();
      SimpleViewer::WallForce wf[2];
      double best[2] = {std::numeric_limits<double>::infinity(),
                        std::numeric_limits<double>::infinity()};
      for (int i = 0; i < d->ncon; ++i) {
        const mjContact &c = d->contact[i];
        if (c.geom1 != wall_geom && c.geom2 != wall_geom) continue;
        const int other = (c.geom1 == wall_geom) ? c.geom2 : c.geom1;
        const int side = arm_side(m->geom_bodyid[other]);
        if (side < 0 || c.dist >= best[side]) continue;
        best[side] = c.dist;
        const Eigen::Vector3d n(c.frame[0], c.frame[1], c.frame[2]);  // geom1 -> geom2
        const Eigen::Vector3d n_out = (c.geom1 == wall_geom) ? n : -n; // wall -> arm
        const Eigen::Vector3d pos(c.pos[0], c.pos[1], c.pos[2]);
        wf[side].at = pos - 0.5 * c.dist * n_out;
        wf[side].dir = -n_out;
        wf[side].dist = c.dist;
      }
      const Eigen::Isometry3d *tgt[2] = {&current_target_l, &current_target_r};
      const Eigen::Isometry3d *ach[2] = {&achieved_l, &achieved_r};
      for (int s = 0; s < 2; ++s) {
        if (!std::isfinite(best[s]) || best[s] > col_cfg.collision_margin + 0.01) continue;
        wf[s].active = true;
        const double push =
            (tgt[s]->translation() - ach[s]->translation()).dot(wf[s].dir);
        wf[s].force_n = k * std::max(0.0, push);
      }
      viewer.setWallForces(true, wf[0], wf[1], k);
    }

    viewer.setGoalPose(current_target_l, current_target_r,
                       solver_cfg.track_orientation);
    if (!viewer.render(d)) {
      rclcpp::shutdown();
      break;
    }

    {
      const Eigen::Matrix<double, 14, 1> q = q14_now();
      const bool cont = cmd_valid && !rail_gs && !node->is_solving_to_home() &&
                        (q - cmd_q).cwiseAbs().maxCoeff() < 0.05;  // a jump = sync / pose load: restart
      cmd_v = cont ? Eigen::Matrix<double, 14, 1>((q - cmd_q) / 0.01) : Eigen::Matrix<double, 14, 1>::Zero();
      cmd_q = q;
      cmd_valid = !rail_gs && !node->is_solving_to_home();
    }
    node->publish_joints(m, d);
    next_tick += std::chrono::milliseconds(10);  // 100 Hz simulation/render loop
    std::this_thread::sleep_until(next_tick);
    if (std::chrono::steady_clock::now() > next_tick + std::chrono::milliseconds(50))
      next_tick = std::chrono::steady_clock::now();
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  ros_thread.join();
  planner.reset();  // stops the planner process (and its workers)
  mj_deleteData(dk);

  mj_deleteData(d);
  mj_deleteData(real_d);
  mj_deleteModel(m);
  return 0;
}