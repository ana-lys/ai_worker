#pragma once
// Live SMTM parts in the teleop viewer. The detection system (smmt_live_bundle live_ekf.py) gives part poses two ways,
// both feed setPose() (thread-safe):
//   ROS (the teleop node subscribes): /detection/live/<key>/pose          PoseStamped, frame camera_r_color_optical_frame
//                                     /detection/live/mujoco/<key>/pose   PoseStamped, frame world
//   shared memory (same PC): /dev/shm/<name>_out, shm_io.py OutWriter (header f64 [seq, odd while writing; length],
//                            then JSON {"cam": {key: [x,y,z,qx,qy,qz,qw]}, "mujoco": {...}, ...}); poll() reads it.
// update() places the visual-only mocap bodies of smtm_parts_live.xml (generate_smtm_parts.py, included by
// scene_inverse_kinematic_smtm.xml):
//
//   cam pose = part pose in the wrist D405 colour-camera frame (OpenCV axes: x right, y down, z forward), metres
//   world = T_world_cam (FK of wrist_cam_r on the calibrated model, MuJoCo -> OpenCV axes = diag(1,-1,-1))
//           * T_cam_part * T_offset (detection frame -> MuJoCo body origin, <numeric smtm_live_offset_*>)
//           * R_cad_part (detection / CAD axes -> the bodies' x forward, y left, z up; <numeric smtm_live_cad_to_part_quat>)
// The world poses ("mujoco") are already body origins in CAD axes: only R_cad_part applies.
// Aiming rods: two rays from the male's front face along its +x (<numeric smtm_live_guide_rays>) against the part
// geoms (group 2, male excluded); live_hit_1 / live_hit_2 mark where they hit a female / latch.
//
// frame = "mujoco" uses the world poses (the detector's own EKF-corrected camera) instead.
// Keys: "male", "female/F<i>", "latch/F<i>" (i = 1..smtm_live_n_female). A part with no pose for `timeout` s is parked
// out of sight.

#include <mujoco/mujoco.h>

#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <map>
#include <mutex>
#include <nlohmann/json.hpp>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace ffw_teleop {

class SmtmPartsLive {
 public:
  SmtmPartsLive(const mjModel *m, std::string shm_name, std::string frame, double timeout)
      : path_(shm_name.empty() ? "" : "/dev/shm/" + shm_name + "_out"), use_world_(frame == "mujoco"), timeout_(timeout) {
    cam_ = mj_name2id(m, mjOBJ_CAMERA, "wrist_cam_r");
    const int qid = mj_name2id(m, mjOBJ_NUMERIC, "smtm_live_cad_to_part_quat");
    if (qid >= 0 && m->numeric_size[qid] >= 4) {
      const double *q = m->numeric_data + m->numeric_adr[qid];
      cad_to_part_ = Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized();
    }
    male_body_ = mj_name2id(m, mjOBJ_BODY, "live_male");
    const int rid = mj_name2id(m, mjOBJ_NUMERIC, "smtm_live_guide_rays");
    if (rid >= 0 && m->numeric_size[rid] >= 7) {
      const double *r = m->numeric_data + m->numeric_adr[rid];
      ray_o_[0] = Eigen::Vector3d(r[0], r[1], r[2]);
      ray_o_[1] = Eigen::Vector3d(r[3], r[4], r[5]);
      ray_len_ = r[6];
    }
    for (int k = 0; k < 2; ++k) {
      const int b = mj_name2id(m, mjOBJ_BODY, ("live_hit_" + std::to_string(k + 1)).c_str());
      hit_mocap_[k] = b >= 0 ? m->body_mocapid[b] : -1;
    }
    auto offset = [&](const char *n) {
      const int id = mj_name2id(m, mjOBJ_NUMERIC, n);
      return id >= 0 && m->numeric_size[id] >= 3 ? Eigen::Vector3d(m->numeric_data + m->numeric_adr[id])
                                                 : Eigen::Vector3d::Zero();
    };
    const int nid = mj_name2id(m, mjOBJ_NUMERIC, "smtm_live_n_female");
    const int nf = nid >= 0 ? static_cast<int>(m->numeric_data[m->numeric_adr[nid]]) : 0;
    add(m, "male", "live_male", offset("smtm_live_offset_male"));
    for (int i = 1; i <= nf; ++i) {
      add(m, "female/F" + std::to_string(i), "live_F" + std::to_string(i) + "_base", offset("smtm_live_offset_female"));
      add(m, "latch/F" + std::to_string(i), "live_F" + std::to_string(i) + "_latch", offset("smtm_live_offset_latch"));
    }
  }
  ~SmtmPartsLive() { unmap(); }

  bool available() const { return !slots_.empty() && (use_world_ || cam_ >= 0); }
  bool useWorld() const { return use_world_; }
  std::vector<std::string> keys() const {
    std::vector<std::string> k;
    for (const auto &s : slots_) k.push_back(s.key);
    return k;
  }
  // a new pose for key (camera frame, or world if useWorld()), from any thread
  void setPose(const std::string &key, const Eigen::Isometry3d &T) {
    std::lock_guard<std::mutex> lk(mu_);
    poses_[key] = {T, std::chrono::steady_clock::now()};
    ++n_results_;
  }
  // Same, but the pose is given in the PART frame (x forward = insertion, y left, z up), which is what the
  // viewer's bodies use. The model expresses world poses in the detection / CAD axes, so undo R_cad_part.
  // Used by the simulated rack (smtm_sim, ffw_ik_solver_teleop main).
  void setPosePartFrame(const std::string &key, const Eigen::Isometry3d &T) {
    Eigen::Isometry3d R_cp = Eigen::Isometry3d::Identity();
    R_cp.linear() = cad_to_part_.toRotationMatrix().transpose();
    setPose(key, T * R_cp);
  }
  int shown() const { return shown_; }
  // "key x y z qw qx qy qz" per shown part (world pose of the MuJoCo body), for logs / tests
  std::string describe(const mjData *d) const {
    std::string out;
    char buf[200];
    for (const auto &s : slots_) {
      const double *p = d->mocap_pos + 3 * s.mocap, *q = d->mocap_quat + 4 * s.mocap;
      if (p[2] < -5) continue;
      std::snprintf(buf, sizeof(buf), "\n  %-10s %.5f %.5f %.5f  %.5f %.5f %.5f %.5f", s.key.c_str(), p[0], p[1], p[2], q[0],
                    q[1], q[2], q[3]);
      out += buf;
    }
    return out;
  }
  long results() const {
    std::lock_guard<std::mutex> lk(mu_);
    return n_results_;
  }

  // Call once per tick before rendering; d must hold the current robot qpos. Runs mj_kinematics on d (a pure
  // function of qpos + mocap) so the camera FK and the moved mocap bodies are current for the viewer.
  void update(const mjModel *m, mjData *d) {
    if (!available()) return;
    if (!path_.empty()) poll();
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lk(mu_);
    mj_kinematics(m, d);
    Eigen::Isometry3d Twc = Eigen::Isometry3d::Identity();
    if (!use_world_) {
      mj_camlight(m, d);
      Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>> R(d->cam_xmat + 9 * cam_);
      Twc.linear() = R * Eigen::Vector3d(1, -1, -1).asDiagonal();  // MuJoCo camera axes -> OpenCV optical axes
      Twc.translation() = Eigen::Vector3d(d->cam_xpos + 3 * cam_);
    }
    shown_ = 0;
    for (auto &s : slots_) {
      auto it = poses_.find(s.key);
      if (it != poses_.end() && std::chrono::duration<double>(now - it->second.t).count() > timeout_) it = poses_.end();
      double *p = d->mocap_pos + 3 * s.mocap, *q = d->mocap_quat + 4 * s.mocap;
      if (it == poses_.end()) {  // park
        p[0] = p[1] = 0;
        p[2] = -10;
        q[0] = 1;
        q[1] = q[2] = q[3] = 0;
        continue;
      }
      const Eigen::Isometry3d T =
          (use_world_ ? it->second.T : Twc * it->second.T * Eigen::Translation3d(s.offset)) * cad_to_part_;
      const Eigen::Quaterniond qq(T.linear());
      for (int k = 0; k < 3; ++k) p[k] = T.translation()[k];
      q[0] = qq.w(), q[1] = qq.x(), q[2] = qq.y(), q[3] = qq.z();
      ++shown_;
    }
    mj_kinematics(m, d);
    // aiming rods -> red balls where they hit a female / latch
    bool hit_moved = false;
    for (int k = 0; k < 2; ++k) {
      if (hit_mocap_[k] < 0) continue;
      double *hp = d->mocap_pos + 3 * hit_mocap_[k];
      Eigen::Vector3d at(0, 0, -10);
      if (male_body_ >= 0 && ray_len_ > 0 && d->xpos[3 * male_body_ + 2] > -5) {
        Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>> Rm(d->xmat + 9 * male_body_);
        const Eigen::Vector3d o = Eigen::Vector3d(d->xpos + 3 * male_body_) + Rm * ray_o_[k];
        const Eigen::Vector3d v = Rm.col(0);  // male forward
        const mjtByte groups[mjNGROUP] = {0, 0, 1, 0, 0, 0};
        int gid = -1;
        const mjtNum dist = mj_ray(m, d, o.data(), v.data(), groups, 1, male_body_, &gid, nullptr);
        if (gid >= 0 && dist >= 0 && dist <= ray_len_) at = o + dist * v;
      }
      if ((Eigen::Vector3d(hp) - at).squaredNorm() > 0) hit_moved = true;
      for (int i = 0; i < 3; ++i) hp[i] = at[i];
    }
    if (hit_moved) mj_kinematics(m, d);
    // green line: a fan of rays in the plane of the two rods (left -> right), where it meets the female / latch
    laser_.assign(kFan, Eigen::Vector3d::Constant(std::nan("")));
    if (male_body_ >= 0 && ray_len_ > 0 && d->xpos[3 * male_body_ + 2] > -5) {
      Eigen::Map<const Eigen::Matrix<mjtNum, 3, 3, Eigen::RowMajor>> Rm(d->xmat + 9 * male_body_);
      const Eigen::Vector3d p0(d->xpos + 3 * male_body_), v = Rm.col(0);
      const mjtByte groups[mjNGROUP] = {0, 0, 1, 0, 0, 0};
      for (int i = 0; i < kFan; ++i) {
        const double u = static_cast<double>(i) / (kFan - 1);
        const Eigen::Vector3d o = p0 + Rm * ((1 - u) * ray_o_[0] + u * ray_o_[1]);
        int gid = -1;
        const mjtNum dist = mj_ray(m, d, o.data(), v.data(), groups, 1, male_body_, &gid, nullptr);
        if (gid >= 0 && dist >= 0 && dist <= ray_len_) laser_[i] = o + dist * v;
      }
    }
    mj_camlight(m, d);  // cameras current after the mocap move
  }

 private:
  struct Slot {
    std::string key;
    int mocap;
    Eigen::Vector3d offset;
  };
  void add(const mjModel *m, const std::string &key, const std::string &body, const Eigen::Vector3d &off) {
    const int b = mj_name2id(m, mjOBJ_BODY, body.c_str());
    if (b >= 0 && m->body_mocapid[b] >= 0) slots_.push_back({key, m->body_mocapid[b], off});
  }
  void unmap() {
    if (map_) munmap(const_cast<char *>(map_), map_len_);
    map_ = nullptr;
  }
  // seqlock read of the newest result (shm_io.py OutReader.poll)
  void poll() {
    struct stat st;
    if (stat(path_.c_str(), &st) != 0) {
      unmap();
      return;
    }
    if (map_ && (st.st_ino != ino_ || static_cast<size_t>(st.st_size) != map_len_)) unmap();  // writer restarted
    if (!map_) {
      if (st.st_size < 16) return;
      const int fd = open(path_.c_str(), O_RDONLY);
      if (fd < 0) return;
      void *a = mmap(nullptr, st.st_size, PROT_READ, MAP_SHARED, fd, 0);
      close(fd);
      if (a == MAP_FAILED) return;
      map_ = static_cast<const char *>(a);
      map_len_ = st.st_size;
      ino_ = st.st_ino;
      last_seq_ = -1;
    }
    const volatile double *hdr = reinterpret_cast<const volatile double *>(map_);
    const double seq = hdr[0];
    if (seq == last_seq_ || static_cast<long>(seq) % 2 != 0 || seq <= 0) return;
    const size_t n = static_cast<size_t>(hdr[1]);
    if (n == 0 || n > map_len_ - 16) return;
    std::string buf(map_ + 16, n);
    __sync_synchronize();
    if (hdr[0] != seq) return;  // written meanwhile: next tick
    last_seq_ = seq;
    const auto j = nlohmann::json::parse(buf, nullptr, false);
    if (j.is_discarded() || !j.is_object()) return;
    const char *frame = use_world_ ? "mujoco" : "cam";
    if (!j.contains(frame) || !j[frame].is_object()) return;
    for (auto it = j[frame].begin(); it != j[frame].end(); ++it) {
      const auto &v = it.value();
      if (!v.is_array() || v.size() != 7) continue;
      double a[7];
      bool ok = true;
      for (int k = 0; k < 7; ++k) {
        ok = ok && v[k].is_number();
        if (ok) a[k] = v[k].get<double>();
      }
      if (!ok) continue;
      Eigen::Quaterniond qq(a[6], a[3], a[4], a[5]);  // json is x y z w (scipy)
      if (qq.norm() < 0.5) continue;
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.linear() = qq.normalized().toRotationMatrix();
      T.translation() = Eigen::Vector3d(a[0], a[1], a[2]);
      setPose(it.key(), T);
    }
  }

  std::string path_;
  bool use_world_;
  double timeout_;
  int cam_ = -1;
  Eigen::Quaterniond cad_to_part_ = Eigen::Quaterniond::Identity();
  int male_body_ = -1;
  Eigen::Vector3d ray_o_[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  double ray_len_ = 0;
  int hit_mocap_[2] = {-1, -1};
  static constexpr int kFan = 41;
  std::vector<Eigen::Vector3d> laser_;  // fan hits (NaN = miss)

 public:
  const std::vector<Eigen::Vector3d> &laser() const { return laser_; }

 private:
  std::vector<Slot> slots_;
  struct Stamped {
    Eigen::Isometry3d T;
    std::chrono::steady_clock::time_point t;
  };
  mutable std::mutex mu_;
  std::map<std::string, Stamped> poses_;
  const char *map_ = nullptr;
  size_t map_len_ = 0;
  ino_t ino_ = 0;
  double last_seq_ = -1;
  long n_results_ = 0;
  int shown_ = 0;
};

}  // namespace ffw_teleop
