// udp_depth_ir_streamer.cpp
//
// For each connected RealSense camera:
//   - Opens Depth + IR(1) streams (D405) or RGB-only (D435).
//   - Depth (default --depth-codec zstd): raw 16-bit Z16, delta/byte-plane
//     filter + zstd-1, lossless,
//     over plain UDP (include/ffw_stream/depth_udp.hpp) -- exact sensor
//     values, ~1 ms encode. --depth-codec raw sends Z16 uncompressed (62 Mbps
//     for both D405s: too much for the robot's 100 Mbps eth0).
//   - --depth-codec mjpeg8: legacy video path; maps depth to 8 bits with the
//     nonlinear curve in
//     ffw_stream/depth_curve.hpp (default 7 cm..1 m, 80% of the codes below
//     30 cm, exponential step growth -- very fine close up, coarse far). The receiver decodes
//     it back to meters with the same header.
//   - IR frames are already 8-bit (Y8), copied out respecting row stride.
//   - Encodes via GStreamer appsrc → x264enc (software libx264, ultrafast +
//     zerolatency) → rtph264pay → udpsink. In-process, no subprocess overhead.
//
// NOTE on depth=0: the RealSense SDK uses raw value 0 to mean "no valid
// depth". It is sent as code 0; valid depth starts at code 4 (codes 1-3 are a
// guard band so MJPEG ringing around holes is not read as near-range depth).
//
// Usage:
//   realsense_udp_streamer <dest_ip> <base_port> [width=480] [height=270]
//   [fps=30] [max_depth_m=1.0] [--depth-min <m>] [--depth-knee <m>]
//   [--depth-knee-frac <0..1>] [--depth-codec zstd|raw|mjpeg8] [--depth-zstd-level <n>]
//   [--enable-d405s|--disable-d405s]
//   [--d435-rgb|--no-d435-rgb] [--dual-rgb-no-depth] [--disable-left-d405]
//   [--color-exposure <microseconds>] [--d435-fps <n>]
//   [--no-d435-imu] [--d435-imu-gyro-hz <n>] [--d435-imu-accel-hz <n>]
//   [--d435-calib <opencv yaml>]  (head RGB K/D instead of the factory calibration)
//
// A D435i also publishes its IMU (gyro 200 Hz, accel 250 Hz by default; the
// nearest rates the unit offers) on /d435/{imu,gyro/sample,accel/sample}, in
// the color optical frame -- see start_d435_imu. --no-d435-imu turns it off.
//
// The head D435/D435i is identified by USB product ID (or model name), not
// serial, so any unit works; it always streams 1280x720 RGB at --d435-fps
// (default: the shared fps; the D435 color sensor accepts 6/15/30).
//
// Port mapping (per camera index i, 0-based):
//   depth -> base_port + i*2   (unused when --dual-rgb-no-depth)
//   ir    -> base_port + i*2 + 1   (RGB for both D405s under --dual-rgb-no-depth)
//
// Build: colcon build --packages-select ffw_stream

#include <algorithm>
#include <cmath>
#include <atomic>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <librealsense2/rs.hpp>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>
#include <iomanip>

#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>

#include <condition_variable>
#include <map>
#include <memory>

// GStreamer appsrc-based H264 encoding
#include <gst/gst.h>
#include <gst/app/gstappsrc.h>
#include <gst/rtp/gstrtpbuffer.h>

// ROS node so this executable can publish the D435 intrinsics with zero-latency
// (transient_local) QoS — same pattern as the OAK-D streamer's /oakd/camera_info.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>

// AprilTag 25h9 board-pose tap on the D435 head stream (own thread).
#include "ffw_stream/board_pose_detector.hpp"
#include "ffw_stream/depth_curve.hpp"
#include "ffw_stream/depth_udp.hpp"

std::mutex cout_mutex;
std::atomic<bool> g_running{true};

// Monitor variables
// Keys are inserted in main() BEFORE the camera threads start; threads only
// touch existing entries (concurrent std::map insertion is a data race).
std::map<std::string, std::atomic<int>> frames_captured;
// Camera bring-up (pipe.start + option writes + restart) is serialized: with
// three RealSense devices initializing in parallel, librealsense's RS-USB
// backend deadlocked on its global USB lock (lock_singleton) with a control
// transfer hung -- every camera thread blocked forever, nothing streamed and
// nothing was logged (2026-10-08, D435 + 2x D405).
std::mutex g_rs_init_mutex;
std::mutex timestamp_mutex;
std::map<std::string, double> latest_timestamps;
bool phase_delta_printed = false;

void log(const std::string &msg) {
  std::lock_guard<std::mutex> lock(cout_mutex);
  std::cout << msg << std::endl;
}

void on_sigint(int) { g_running = false; }

// ── GStreamer appsrc-based H264 encoding ────────────────────────────

// Running mean/max of a latency in ms (shared with a GStreamer probe thread).
struct LatAcc {
  std::mutex m;
  double sum = 0.0, max = 0.0;
  uint64_t n = 0;
  void add(double ms) {
    std::lock_guard<std::mutex> l(m);
    sum += ms; max = std::max(max, ms); ++n;
  }
  // "mean/max ms" and reset; "-" when empty.
  std::string take() {
    std::lock_guard<std::mutex> l(m);
    std::ostringstream os;
    if (n) os << std::fixed << std::setprecision(1) << sum / n << "/" << max;
    else os << "-";
    sum = max = 0.0; n = 0;
    return os.str();
  }
};

inline uint64_t sys_now_ns() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
}

struct GstEncoder {
  // capture -> last RTP packet of the frame handed to udpsink (encode included)
  std::shared_ptr<LatAcc> sent_lat = std::make_shared<LatAcc>();
  GstElement *pipeline = nullptr;
  GstElement *appsrc    = nullptr;
  uint64_t    pts_counter = 0;
  bool        mjpeg     = false;   // MJPEG pipeline → stamp real ns PTS for jpegenc
  uint64_t    frame_interval_ns = 0;
  uint64_t    last_pts  = 0;       // capture-time PTS is kept strictly increasing
};

// Capture time of a RealSense frame in system-clock (epoch) ns. GLOBAL/SYSTEM
// timestamps are host epoch ms; any other domain falls back to now (arrival).
// This is what goes on the wire as the frame's RTP timestamp (see
// create_gst_stream) and as the Z16 depth stamp_ns -- the receiver turns it
// back into header.stamp. Valid on the PC because the robot follows the PC
// clock (chrony).
uint64_t rs_capture_ns(const rs2::frame &f) {
  auto dom = f.get_frame_timestamp_domain();
  if (dom == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME || dom == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME)
    return static_cast<uint64_t>(f.get_timestamp() * 1e6);
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
}

// Build an appsrc-based encoding + UDP streaming pipeline.
// rgb_mode=true → RGB24 input; false → GRAY8 input.
// mjpeg=true → jpegenc q90 (intra-only zero-latency); false → x264enc
// ultrafast/zerolatency H264. Shared videoconvert→I420 stage feeds both.
// bitrate_kbps > 0 sets x264's target; 0 leaves x264's 2048 kbps default
// (fine for the 480x270 D405 streams, far too low for 720p -- it is what made
// the D435 head stream blocky).
GstEncoder create_gst_stream(const std::string &ip, int port, int width, int height,
                            int fps, bool rgb_mode, bool mjpeg, int bitrate_kbps = 0) {
  GstEncoder enc;
  enc.mjpeg = mjpeg;
  enc.frame_interval_ns = GST_SECOND / fps;
  std::string fmt = rgb_mode ? "RGB" : "GRAY8";
  std::ostringstream caps;
  caps << "video/x-raw,format=" << fmt
       << ",width=" << width << ",height=" << height
       << ",framerate=" << fps << "/1";

  std::ostringstream pipe;
  pipe << "appsrc name=src is-live=true format=3 do-timestamp=false block=false "
       << "caps=\"" << caps.str() << "\" ! "
       << "videoconvert ! "
       // MJPEG/JFIF is full-range YCbCr. Without colorimetry=1:4:0:0 the HD
       // default (limited 16-235) went into jpegenc and every decoder read it
       // back as full range: black 0 -> 15, white 255 -> 234, so no true
       // black anywhere. H264 signals its range in the VUI and is unaffected.
       << (mjpeg ? "video/x-raw,format=I420,colorimetry=1:4:0:0 ! "
                 : "video/x-raw,format=I420 ! ");
  if (mjpeg) {
    // Intra-only frames → no GOP/reorder delay, instant decode, per-frame loss recovery
    pipe << "jpegenc quality=90 ! "
         // timestamp-offset=0: RTP timestamp = capture time (PTS) in 90 kHz
         // ticks mod 2^32; the receiver unwraps it against its own clock.
         << "rtpjpegpay timestamp-offset=0 ! "
         << "udpsink name=out host=" << ip << " port=" << port << " sync=false async=false";
  } else {
    pipe << "x264enc speed-preset=ultrafast tune=zerolatency key-int-max=" << fps;
    if (bitrate_kbps > 0) pipe << " bitrate=" << bitrate_kbps;
    // buffer-size: ask for a 4 MB socket send buffer so a keyframe burst is not
    // dropped at the socket (Udp SndbufErrors). The kernel clamps it to
    // net.core.wmem_max (208 KB stock) -- raise that on the robot to benefit.
    pipe << " ! h264parse config-interval=-1 ! "
         << "rtph264pay pt=96 timestamp-offset=0 ! "
         << "udpsink name=out host=" << ip << " port=" << port
         << " sync=false async=false buffer-size=4194304";
  }

  GError *error = nullptr;
  enc.pipeline = gst_parse_launch(pipe.str().c_str(), &error);
  if (error) {
    log("GStreamer error: " + std::string(error->message));
    g_error_free(error);
    return enc;
  }

  enc.appsrc = gst_bin_get_by_name(GST_BIN(enc.pipeline), "src");
  // Latency probe: PTS = capture time (epoch ns) when pushed with capture_ns;
  // measured on the frame's last RTP packet (marker bit) entering udpsink.
  if (GstElement *out = gst_bin_get_by_name(GST_BIN(enc.pipeline), "out")) {
    GstPad *pad = gst_element_get_static_pad(out, "sink");
    auto *acc = new std::shared_ptr<LatAcc>(enc.sent_lat);
    // Payloaders push buffer lists: look at the list's last packet.
    gst_pad_add_probe(
        pad, static_cast<GstPadProbeType>(GST_PAD_PROBE_TYPE_BUFFER | GST_PAD_PROBE_TYPE_BUFFER_LIST),
        [](GstPad *, GstPadProbeInfo *info, gpointer ud) -> GstPadProbeReturn {
          GstBuffer *b = nullptr;
          if (info->type & GST_PAD_PROBE_TYPE_BUFFER_LIST) {
            GstBufferList *l = GST_PAD_PROBE_INFO_BUFFER_LIST(info);
            const guint n = l ? gst_buffer_list_length(l) : 0;
            if (n) b = gst_buffer_list_get(l, n - 1);
          } else {
            b = GST_PAD_PROBE_INFO_BUFFER(info);
          }
          if (!b) return GST_PAD_PROBE_OK;
          const GstClockTime pts = GST_BUFFER_PTS(b);
          if (!GST_CLOCK_TIME_IS_VALID(pts) || pts < 1000000000ull * GST_SECOND) return GST_PAD_PROBE_OK;
          GstRTPBuffer rtp = GST_RTP_BUFFER_INIT;
          if (gst_rtp_buffer_map(b, GST_MAP_READ, &rtp)) {
            const bool last = gst_rtp_buffer_get_marker(&rtp);
            gst_rtp_buffer_unmap(&rtp);
            if (last)
              (*static_cast<std::shared_ptr<LatAcc> *>(ud))->add((double(sys_now_ns()) - double(pts)) / 1e6);
          }
          return GST_PAD_PROBE_OK;
        },
        acc, [](gpointer ud) { delete static_cast<std::shared_ptr<LatAcc> *>(ud); });
    gst_object_unref(pad);
    gst_object_unref(out);
  }
  gst_element_set_state(enc.pipeline, GST_STATE_PLAYING);
  return enc;
}

// Push a raw frame (GRAY8 or RGB24) into a GstEncoder pipeline.
// capture_ns > 0 (epoch ns, rs_capture_ns) becomes the PTS and so the RTP
// timestamp; 0 keeps the old synthetic frame-counter PTS.
bool gst_encoder_push_frame(GstEncoder &enc, const uint8_t *data, size_t size,
                            uint64_t capture_ns = 0) {
  if (!enc.pipeline || !enc.appsrc) return false;

  GstBuffer *buffer = gst_buffer_new_allocate(nullptr, size, nullptr);
  GstMapInfo map;
  if (gst_buffer_map(buffer, &map, GST_MAP_WRITE)) {
    std::memcpy(map.data, data, size);
    gst_buffer_unmap(buffer, &map);
  }

  if (capture_ns > 0) {
    enc.last_pts = std::max(capture_ns, enc.last_pts + 1);
    GST_BUFFER_PTS(buffer)      = enc.last_pts;
    GST_BUFFER_DURATION(buffer) = enc.frame_interval_ns;
  } else if (enc.mjpeg) {
    // Proper monotonic PTS in ns. jpegenc/rtpjpegpay stamp the RTP timeline from the
    // 90 kHz clock; a raw frame-index counter (µs-scale "ns") would collapse to ~0.
    // H264 path keeps the frame-index behavior exactly as before.
    GST_BUFFER_PTS(buffer)      = enc.pts_counter * enc.frame_interval_ns;
    enc.pts_counter++;
    GST_BUFFER_DURATION(buffer) = enc.frame_interval_ns;
  } else {
    GST_BUFFER_PTS(buffer)      = enc.pts_counter++;
    GST_BUFFER_DURATION(buffer) = GST_SECOND / 30;
  }

  GstFlowReturn ret = gst_app_src_push_buffer(GST_APP_SRC(enc.appsrc), buffer);
  return ret == GST_FLOW_OK;
}

// Stop and free a GstEncoder pipeline.
void destroy_gst_stream(GstEncoder &enc) {
  if (enc.pipeline) {
    gst_element_set_state(enc.pipeline, GST_STATE_NULL);
    gst_object_unref(enc.appsrc);
    gst_object_unref(enc.pipeline);
    enc.pipeline = nullptr;
    enc.appsrc   = nullptr;
  }
}

// ── D435i IMU (BMI055) ──────────────────────────────────────────────
//
// The motion sensor is opened through the sensor API with its own callback,
// independent of the color pipeline (a pipeline mixing 200 Hz motion frames
// into the color wait_for_frames loop would hand it framesets with no color).
// Samples are rotated into the COLOR optical frame "d435_camera" (the frame
// of /d435/camera_info and /head_camera/marker_board_pose_camera_frame) with
// the factory accel/gyro -> color extrinsics, so gravity can be compared with
// the board pose directly. Units: m/s^2, rad/s (librealsense native).
//   /d435/accel/sample  sensor_msgs/Imu, linear_acceleration only
//   /d435/gyro/sample   sensor_msgs/Imu, angular_velocity only
//   /d435/imu           at the gyro rate, newest accel copied in
// (field covariance[0] = -1 marks a field the message does not carry, as
// realsense2_camera does). SensorDataQoS (best effort).
struct D435Imu {
  rs2::sensor sensor;
  bool running = false;
};

static rs2::stream_profile pick_motion_profile(const std::vector<rs2::stream_profile> &all,
                                               rs2_stream type, int want_hz) {
  rs2::stream_profile best;
  int best_err = 1 << 30;
  for (const auto &p : all) {
    if (p.stream_type() != type || p.format() != RS2_FORMAT_MOTION_XYZ32F) continue;
    int err = std::abs(p.fps() - want_hz);
    if (err < best_err) { best = p; best_err = err; }
  }
  return best;
}

std::unique_ptr<D435Imu> start_d435_imu(const std::string &serial, rs2::device dev,
                                        const rs2::stream_profile &color_profile,
                                        rclcpp::Node::SharedPtr node,
                                        int gyro_hz, int accel_hz) {
  rs2::sensor motion;
  for (auto &s : dev.query_sensors()) {
    if (s.is<rs2::motion_sensor>()) { motion = s; break; }
  }
  if (!motion) {
    log("CAM RGB " + serial + " : no motion sensor (plain D435, not D435i) -- IMU off");
    return nullptr;
  }
  auto all = motion.get_stream_profiles();
  rs2::stream_profile gp = pick_motion_profile(all, RS2_STREAM_GYRO, gyro_hz);
  rs2::stream_profile ap = pick_motion_profile(all, RS2_STREAM_ACCEL, accel_hz);
  if (!gp || !ap) {
    log("CAM RGB " + serial + " : motion sensor has no gyro/accel XYZ32F profile -- IMU off");
    return nullptr;
  }

  // Rotation only (a direction/rate vector has no translation part).
  // rs2_extrinsics.rotation is column-major, as rs2_transform_point_to_point.
  struct Rot { float r[9]; };
  auto rot_to_color = [&](const rs2::stream_profile &p) {
    Rot R;
    rs2_extrinsics e = p.get_extrinsics_to(color_profile);
    std::copy(e.rotation, e.rotation + 9, R.r);
    return R;
  };
  const Rot Rg = rot_to_color(gp), Ra = rot_to_color(ap);
  auto apply = [](const Rot &R, const rs2_vector &v, double out[3]) {
    out[0] = R.r[0] * v.x + R.r[3] * v.y + R.r[6] * v.z;
    out[1] = R.r[1] * v.x + R.r[4] * v.y + R.r[7] * v.z;
    out[2] = R.r[2] * v.x + R.r[5] * v.y + R.r[8] * v.z;
  };

  auto qos = rclcpp::SensorDataQoS();
  auto pub_g = node->create_publisher<sensor_msgs::msg::Imu>("/d435/gyro/sample", qos);
  auto pub_a = node->create_publisher<sensor_msgs::msg::Imu>("/d435/accel/sample", qos);
  auto pub_i = node->create_publisher<sensor_msgs::msg::Imu>("/d435/imu", qos);

  auto blank = [](sensor_msgs::msg::Imu &m) {
    m.header.frame_id = "d435_camera";
    m.orientation_covariance[0] = -1.0;     // no orientation estimate, ever
  };
  // Capture time on the system clock: GLOBAL/SYSTEM-domain timestamps are
  // host epoch ms; any other domain falls back to arrival (as the color tap).
  auto stamp_of = [node](const rs2::frame &f) {
    auto dom = f.get_frame_timestamp_domain();
    if (dom == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME || dom == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME) {
      int64_t ns = static_cast<int64_t>(f.get_timestamp() * 1e6);
      return rclcpp::Time(ns, RCL_SYSTEM_TIME);
    }
    return node->now();
  };

  auto accel_mtx = std::make_shared<std::mutex>();
  auto last_accel = std::make_shared<std::array<double, 3>>();
  auto have_accel = std::make_shared<std::atomic<bool>>(false);

  auto imu = std::make_unique<D435Imu>();
  imu->sensor = motion;
  motion.open({gp, ap});
  motion.start([=](rs2::frame f) {
    auto mf = f.as<rs2::motion_frame>();
    if (!mf) return;
    double v[3];
    sensor_msgs::msg::Imu m;
    blank(m);
    m.header.stamp = stamp_of(f);
    if (mf.get_profile().stream_type() == RS2_STREAM_ACCEL) {
      apply(Ra, mf.get_motion_data(), v);
      {
        std::lock_guard<std::mutex> l(*accel_mtx);
        std::copy(v, v + 3, last_accel->begin());
      }
      have_accel->store(true);
      m.linear_acceleration.x = v[0]; m.linear_acceleration.y = v[1]; m.linear_acceleration.z = v[2];
      m.angular_velocity_covariance[0] = -1.0;
      pub_a->publish(m);
      return;
    }
    apply(Rg, mf.get_motion_data(), v);
    m.angular_velocity.x = v[0]; m.angular_velocity.y = v[1]; m.angular_velocity.z = v[2];
    sensor_msgs::msg::Imu g = m;
    g.linear_acceleration_covariance[0] = -1.0;
    pub_g->publish(g);
    if (!have_accel->load()) return;
    {
      std::lock_guard<std::mutex> l(*accel_mtx);
      m.linear_acceleration.x = (*last_accel)[0];
      m.linear_acceleration.y = (*last_accel)[1];
      m.linear_acceleration.z = (*last_accel)[2];
    }
    pub_i->publish(m);
  });
  imu->running = true;
  log("CAM RGB " + serial + " : D435i IMU on, gyro " + std::to_string(gp.fps()) + " Hz, accel " +
      std::to_string(ap.fps()) + " Hz -> /d435/{imu,gyro/sample,accel/sample} (frame d435_camera)");
  return imu;
}

void stop_d435_imu(std::unique_ptr<D435Imu> &imu) {
  if (!imu || !imu->running) return;
  try {
    imu->sensor.stop();
    imu->sensor.close();
  } catch (const rs2::error &e) {
    log("D435i IMU stop: " + std::string(e.what()));
  }
  imu->running = false;
}

// Replace the factory K/D in `ci` with an OpenCV FileStorage calibration
// (camera_matrix 3x3, distortion_coefficients 1xN: 5 = plumb_bob, 8 =
// rational_polynomial). Keeps the factory values if the file is missing,
// unreadable or for another resolution. Everything downstream (camera_info
// topics, the board pose detector) reads K/D from `ci`.
void apply_calib_file(const std::string &path, const std::string &serial,
                      sensor_msgs::msg::CameraInfo &ci) {
  try {
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) throw std::runtime_error("cannot open");
    cv::Mat K, D;
    fs["camera_matrix"] >> K;
    fs["distortion_coefficients"] >> D;
    int w = 0, h = 0;
    fs["image_width"] >> w;
    fs["image_height"] >> h;
    if (K.rows != 3 || K.cols != 3) throw std::runtime_error("camera_matrix is not 3x3");
    const int n = static_cast<int>(D.total());
    if (n != 5 && n != 8) throw std::runtime_error("need 5 or 8 distortion coefficients");
    if (w != static_cast<int>(ci.width) || h != static_cast<int>(ci.height))
      throw std::runtime_error("calibrated for " + std::to_string(w) + "x" + std::to_string(h) +
                               ", stream is " + std::to_string(ci.width) + "x" + std::to_string(ci.height));
    K.convertTo(K, CV_64F);
    D = D.reshape(1, 1);
    D.convertTo(D, CV_64F);
    for (int i = 0; i < 9; ++i) ci.k[i] = K.at<double>(i / 3, i % 3);
    ci.d.assign(D.ptr<double>(), D.ptr<double>() + n);
    ci.distortion_model = n == 8 ? "rational_polynomial" : "plumb_bob";
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) ci.p[r * 4 + c] = ci.k[r * 3 + c];
    log("CAM RGB " + serial + " : intrinsics from " + path + " (" + ci.distortion_model +
        ") fx=" + std::to_string(ci.k[0]) + " fy=" + std::to_string(ci.k[4]) +
        " cx=" + std::to_string(ci.k[2]) + " cy=" + std::to_string(ci.k[5]));
  } catch (const std::exception &e) {
    log("CAM RGB " + serial + " : --d435-calib " + path + " ignored (" + e.what() +
        ") -- using the factory calibration");
  }
}

void stream_camera_rgb(const std::string &serial, const std::string &dest_ip, int port,
                       int width, int height, int fps, bool mjpeg,
                       rclcpp::Node::SharedPtr node,
                       rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_pub,
                       bool apriltag, int bitrate_kbps, double apriltag_hz,
                       bool imu_enabled, int imu_gyro_hz, int imu_accel_hz,
                       std::string calib_file) {
  // Camera-neutral copy of the intrinsics, next to the /head_camera/* board
  // topics (the OAK-D streamer publishes the same name for its own camera).
  auto head_info_pub = node->create_publisher<sensor_msgs::msg::CameraInfo>(
      "/head_camera/camera_info", rclcpp::QoS(1).transient_local().reliable());
  std::ostringstream hdr;
  hdr << "\n=== CAM (RGB ZED-Replacement) " << serial << " : rgb->udp:" << port
      << "  gst=" << (mjpeg ? "mjpeg q90" : "h264 @ " + std::to_string(bitrate_kbps) + " kbps")
      << " ===";
  log(hdr.str());

  GstEncoder gst_enc = create_gst_stream(dest_ip, port, width, height, fps, true, mjpeg,
                                         bitrate_kbps);

  if (!gst_enc.pipeline) {
    log("CAM RGB " + serial + " : failed to create GStreamer pipeline");
    return;
  }

  try {
    rs2::pipeline pipe;
    rs2::config cfg;
    cfg.enable_device(serial);
    cfg.enable_stream(RS2_STREAM_COLOR, width, height, RS2_FORMAT_RGB8, fps);

    std::unique_lock<std::mutex> init_lock(g_rs_init_mutex);
    log("CAM RGB " + serial + " : starting (camera init serialized)");
    rs2::pipeline_profile profile = pipe.start(cfg);
    // Publish the color intrinsics with zero latency: transient_local + reliable
    // latches K so a late-joining consumer sees it immediately, refreshed at ~1 Hz.
    // Same pattern as /oakd/camera_info (see depthai_720p_raw_streamer.cpp).
    auto color_profile = profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
    std::unique_ptr<D435Imu> imu;
    if (imu_enabled) {
      try {
        imu = start_d435_imu(serial, profile.get_device(), color_profile, node,
                             imu_gyro_hz, imu_accel_hz);
      } catch (const rs2::error &e) {
        log("CAM RGB " + serial + " : D435i IMU failed to start (" + std::string(e.what()) +
            ") -- streaming RGB without it");
      }
    }
    init_lock.unlock();

    rs2_intrinsics intr = color_profile.get_intrinsics();
    auto ci = std::make_shared<sensor_msgs::msg::CameraInfo>();
    ci->header.frame_id = "d435_camera";
    ci->header.stamp = node->now();
    ci->width = intr.width;
    ci->height = intr.height;
    ci->distortion_model = "plumb_bob";  // D435 OEM cal is Brown-Conrady, 5 coeffs
    ci->k[0] = intr.fx; ci->k[2] = intr.ppx;
    ci->k[4] = intr.fy; ci->k[5] = intr.ppy;
    ci->k[8] = 1.0;
    ci->d.assign(intr.coeffs, intr.coeffs + 5);
    ci->r[0] = ci->r[4] = ci->r[8] = 1.0;  // identity rectification
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) ci->p[r * 4 + c] = ci->k[r * 3 + c];
      ci->p[r * 4 + 3] = 0.0;              // no rectified offset
    }
    if (!calib_file.empty()) apply_calib_file(calib_file, serial, *ci);
    cam_info_pub->publish(*ci);
    head_info_pub->publish(*ci);
    log("CAM RGB " + serial + " : published /d435/camera_info (+ /head_camera/camera_info) " +
        std::to_string(intr.width) + "x" + std::to_string(intr.height) +
        " fx=" + std::to_string(intr.fx) + " fy=" + std::to_string(intr.fy));

    // Same 25h9 board detector as the OAK-D tap, on its own thread, fed the
    // newest frame at ~5 Hz -> /head_camera/marker_board_pose{,_camera_frame},
    // /head_camera/apriltag_telemetry.
    std::unique_ptr<ffw_stream::BoardPoseDetector> tags;
    if (apriltag) {
      // apriltag_hz >= fps = every frame; 2 detector threads so a 720p pass
      // fits inside a 66 ms frame (a busy worker just skips frames).
      tags = std::make_unique<ffw_stream::BoardPoseDetector>(
          node, "/head_camera", "d435_camera", "d435", apriltag_hz > 0 ? 1.0 / apriltag_hz - 1e-3 : 0.0, 2);
      std::array<double, 9> K;
      std::copy(ci->k.begin(), ci->k.end(), K.begin());
      tags->set_intrinsics(K, std::vector<double>(ci->d.begin(), ci->d.end()));
      log("CAM RGB " + serial + " : AprilTag 25h9 board detector on (~" +
          std::to_string(static_cast<int>(apriltag_hz)) + " Hz, own thread)");
    }
    int fps_frames = 0;
    auto fps_t0 = std::chrono::steady_clock::now();
    bool ts_domain_logged = false;

    size_t expected_size = width * height * 3;
    std::vector<uint8_t> rgb_buf(expected_size, 0);
    std::string cam_name = "RGB";
    auto last_info_pub = std::chrono::steady_clock::now();

    while (g_running && rclcpp::ok()) {
      rs2::frameset frames;
      try {
        frames = pipe.wait_for_frames(5000);
      } catch (const rs2::error &e) {
        log("CAM RGB wait_for_frames error: " + std::string(e.what()));
        continue;
      }

      rs2::video_frame color = frames.get_color_frame();
      if (!color) continue;

      // Log latest hardware timestamp
      {
        std::lock_guard<std::mutex> lck(timestamp_mutex);
        latest_timestamps[cam_name] = frames.get_timestamp();
      }

      frames_captured[cam_name]++;

      const uint8_t *raw = reinterpret_cast<const uint8_t *>(color.get_data());
      int stride = color.get_stride_in_bytes();

      if (stride == width * 3) {
        std::memcpy(rgb_buf.data(), raw, expected_size);
      } else {
        for (int y = 0; y < height; ++y) {
          std::memcpy(rgb_buf.data() + y * width * 3, raw + y * stride, width * 3);
        }
      }

      // Push the frame into the GStreamer pipeline
      if (!gst_encoder_push_frame(gst_enc, rgb_buf.data(), expected_size, rs_capture_ns(color))) {
        log("CAM RGB " + serial + " : gst_encoder_push_frame failed, stopping");
        break;
      }

      if (tags) {
        // Capture time on the system clock: RealSense GLOBAL/SYSTEM-domain
        // timestamps are host epoch ms; any other domain falls back to arrival.
        auto dom = color.get_frame_timestamp_domain();
        double cap_s = (dom == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME ||
                        dom == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME)
            ? color.get_timestamp() / 1000.0
            : std::chrono::duration<double>(
                  std::chrono::system_clock::now().time_since_epoch()).count();
        if (!ts_domain_logged) {
          ts_domain_logged = true;
          log("CAM RGB " + serial + " : capture timestamps from domain '" +
              rs2_timestamp_domain_to_string(dom) + "'");
        }
        tags->submit_rgb(rgb_buf.data(), width, height, width * 3, cap_s);  // no-op unless due
        ++fps_frames;
        auto t = std::chrono::steady_clock::now();
        double el = std::chrono::duration<double>(t - fps_t0).count();
        if (el >= 1.0) {
          tags->set_camera_fps(fps_frames / el);
          fps_frames = 0;
          fps_t0 = t;
        }
      }

      // Refresh the latched camera_info at ~1 Hz so consumers see a live stamp
      // (the first publish already happened after pipe.start above).
      auto now_ci = std::chrono::steady_clock::now();
      if (now_ci - last_info_pub > std::chrono::milliseconds(1000)) {
        ci->header.stamp = node->now();
        cam_info_pub->publish(*ci);
        head_info_pub->publish(*ci);
        last_info_pub = now_ci;
      }
    }

    stop_d435_imu(imu);
    pipe.stop();
  } catch (const rs2::error &e) {
    log("CAM RGB FAILED (rs2::error): " + std::string(e.what()));
  } catch (const std::exception &e) {
    log("CAM RGB EXCEPTION: " + std::string(e.what()));
  }

  destroy_gst_stream(gst_enc);
  log("=== CAM RGB " + serial + " : stopped ===");
}

// sensor_msgs/CameraInfo from a RealSense stream's factory (firmware) calibration.
// D400 OEM calibration is Brown-Conrady with 5 coefficients (k1 k2 p1 p2 k3) =
// ROS "plumb_bob"; any other model is logged by the caller and still copied.
sensor_msgs::msg::CameraInfo camera_info_from_rs(const rs2_intrinsics &intr,
                                                 const std::string &frame_id) {
  sensor_msgs::msg::CameraInfo ci;
  ci.header.frame_id = frame_id;
  ci.width = intr.width;
  ci.height = intr.height;
  ci.distortion_model = "plumb_bob";
  ci.k[0] = intr.fx; ci.k[2] = intr.ppx;
  ci.k[4] = intr.fy; ci.k[5] = intr.ppy;
  ci.k[8] = 1.0;
  ci.d.assign(intr.coeffs, intr.coeffs + 5);
  ci.r[0] = ci.r[4] = ci.r[8] = 1.0;  // identity rectification
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) ci.p[r * 4 + c] = ci.k[r * 3 + c];
    ci.p[r * 4 + 3] = 0.0;
  }
  return ci;
}

void stream_camera(const std::string &serial, int index,
                   const std::string &dest_ip, int depth_port, int ir_port,
                   int width, int height, int fps,
                   ffw_stream::depth_curve::Params depth_params,
                   bool mjpeg = false, bool rgb_mode = false, int color_exposure_us = -1,
                   int color_wb = -1, bool enable_depth = true,
                   std::string depth_codec = "zstd", int depth_zstd_level = 1,
                   rclcpp::Node::SharedPtr node = nullptr) {
  // depth_codec: "zstd" / "raw" = lossless Z16 over plain UDP (depth_udp.hpp);
  // "mjpeg8" = 8-bit curve-mapped depth through the same GStreamer codec as RGB.
  const bool depth_z16 = (depth_codec != "mjpeg8");
  std::ostringstream hdr;
  hdr << "\n=== CAM" << index << " " << serial << " : "
      << (enable_depth ? ("depth(" + depth_codec + ")->udp:" + std::to_string(depth_port) + "  ") : "depth=off  ")
      << (rgb_mode ? "rgb" : "ir") << "->udp:" << ir_port
      << "  gst=" << (mjpeg ? "mjpeg" : "h264") << " ===";
  log(hdr.str());

  GstEncoder depth_enc;
  ffw_stream::depth_udp::DepthSender depth_sender;
  bool depth_ok = true;
  if (enable_depth && depth_z16) {
    depth_ok = depth_sender.open(dest_ip, depth_port,
                                 depth_codec == "raw" ? ffw_stream::depth_udp::Codec::kRaw
                                                      : ffw_stream::depth_udp::Codec::kZstdDelta,
                                 depth_zstd_level);
  } else if (enable_depth) {
    depth_enc = create_gst_stream(dest_ip, depth_port, width, height, fps, false, mjpeg);
    depth_ok = depth_enc.pipeline != nullptr;
  }
  GstEncoder second_enc = create_gst_stream(dest_ip, ir_port, width, height, fps, rgb_mode, mjpeg);

  if (!depth_ok || !second_enc.pipeline) {
    log("CAM" + std::to_string(index) +
        " : failed to create GStreamer pipeline(s)");
    if (depth_enc.pipeline)
      destroy_gst_stream(depth_enc);
    if (second_enc.pipeline)
      destroy_gst_stream(second_enc);
    return;
  }

  try {
    rs2::pipeline pipe;
    rs2::config cfg;
    cfg.enable_device(serial);
    // enable_depth also gates whether the device is even asked for a depth
    // stream: `rs-enumerate-devices -c` confirms Color RGB8 at this
    // resolution is a valid standalone profile up to 90 Hz (does not require
    // depth to also be streaming), and 2x RGB (~22 MB/s) is less raw data
    // than the default IR+RGB+2xdepth profile (~30 MB/s) that already runs
    // at 30 fps — so there is no USB-bandwidth or profile-validity reason to
    // keep pulling depth over USB just because it won't be sent over the
    // network. A prior version of this code always enabled depth "to keep
    // fps up"; that diagnosis was wrong and just added unwanted USB traffic.
    if (enable_depth) {
      cfg.enable_stream(RS2_STREAM_DEPTH, width, height, RS2_FORMAT_Z16, fps);
    }
    if (rgb_mode) {
      cfg.enable_stream(RS2_STREAM_COLOR, width, height, RS2_FORMAT_RGB8, fps);
    } else {
      cfg.enable_stream(RS2_STREAM_INFRARED, 1, width, height, RS2_FORMAT_Y8, fps);
    }

    // Held through start + exposure/WB writes + restart (released below).
    std::unique_lock<std::mutex> init_lock(g_rs_init_mutex);
    log("CAM" + std::to_string(index) + " : starting (camera init serialized)");
    rs2::pipeline_profile profile = pipe.start(cfg);

    float depth_scale =
        profile.get_device().first<rs2::depth_sensor>().get_depth_scale();
    log("CAM" + std::to_string(index) +
        " depth_scale=" + std::to_string(depth_scale) + " m/unit");
    // Raw Z16 -> nonlinear 8-bit code, one table lookup per pixel.
    const ffw_stream::depth_curve::Curve depth_curve(depth_params);
    const std::vector<uint8_t> depth_lut = depth_curve.z16_lut(depth_scale);
    if (enable_depth) {
      std::ostringstream dc;
      dc << std::fixed << std::setprecision(3) << "CAM" << index << " depth curve: "
         << depth_curve.params().min_m << ".." << depth_curve.params().max_m << " m, "
         << depth_curve.params().knee_frac * 100.0 << "% of codes below "
         << depth_curve.params().knee_m << " m (lambda=" << depth_curve.lambda() * 1000.0 << " mm)";
      log(dc.str());
    }

    // Fixed exposure for the right D405 color stream: disable auto-exposure and
    // pin a low exposure (us) for a sharper, less-overbright image. Also disable
    // auto white balance — with a large dark area (gripper) in view, AWB gain
    // compensation can wash the image out.
    //
    // The D405 has no dedicated RGB module: its "color" stream is synthesized
    // from one of the global-shutter IR imagers, which is shared with the depth
    // stream. So `first<rs2::color_sensor>()` is not necessarily the sensor that
    // drives the streamed frames, and the depth sensor's auto-exposure can keep
    // overriding a manual exposure set only on the color sensor. We therefore:
    //   1. find the sensor that owns the active COLOR stream and pin its
    //      exposure / AWB,
    //   2. disable auto-exposure on the depth sensor too (same imager),
    //   3. restart the pipeline so the options are applied at stream start
    //      (some RealSense options only take effect when streaming begins).
    if (rgb_mode && color_exposure_us > 0) {
      try {
        rs2::device dev = profile.get_device();

        auto set_options = [&](rs2::sensor &s, const char *who) {
          if (s.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE))
            s.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 0.0f);
          if (s.supports(RS2_OPTION_EXPOSURE))
            s.set_option(RS2_OPTION_EXPOSURE, static_cast<float>(color_exposure_us));
          if (s.supports(RS2_OPTION_ENABLE_AUTO_WHITE_BALANCE))
            s.set_option(RS2_OPTION_ENABLE_AUTO_WHITE_BALANCE, 0.0f);
          // Manual white balance: with AWB disabled the sensor sits at its
          // fixed WB, which reads yellow under warm light. Optionally pin a
          // manual value (K). Always log the supported range so we know the
          // valid scale even when not overriding.
          if (s.supports(RS2_OPTION_WHITE_BALANCE)) {
            rs2::option_range rng = s.get_option_range(RS2_OPTION_WHITE_BALANCE);
            if (color_wb > 0) {
              s.set_option(RS2_OPTION_WHITE_BALANCE, static_cast<float>(color_wb));
            }
            log("CAM" + std::to_string(index) + " " + who +
                " WB range: min=" + std::to_string(rng.min) +
                " max=" + std::to_string(rng.max) +
                " default=" + std::to_string(rng.def) +
                (color_wb > 0 ? "  manual_wb=" + std::to_string(color_wb)
                              : "  (left at default)"));
          } else {
            log("CAM" + std::to_string(index) + " " + who +
                " : RS2_OPTION_WHITE_BALANCE not supported");
          }
          float ae = s.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE)
                         ? s.get_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE) : -1.0f;
          float exp = s.supports(RS2_OPTION_EXPOSURE)
                          ? s.get_option(RS2_OPTION_EXPOSURE) : -1.0f;
          float awb = s.supports(RS2_OPTION_ENABLE_AUTO_WHITE_BALANCE)
                          ? s.get_option(RS2_OPTION_ENABLE_AUTO_WHITE_BALANCE) : -1.0f;
          float wb = s.supports(RS2_OPTION_WHITE_BALANCE)
                         ? s.get_option(RS2_OPTION_WHITE_BALANCE) : -1.0f;
          log("CAM" + std::to_string(index) + " " + who + " '" +
              std::string(s.get_info(RS2_CAMERA_INFO_NAME)) +
              "': auto_exposure=" + std::to_string(ae) +
              " exposure_us=" + std::to_string(exp) +
              " auto_white_balance=" + std::to_string(awb) +
              " white_balance=" + std::to_string(wb));
        };

        rs2::sensor color_owner;
        bool found = false;
        for (auto &s : dev.query_sensors()) {
          for (auto &sp : s.get_stream_profiles()) {
            if (sp.stream_type() == RS2_STREAM_COLOR) {
              color_owner = s;
              found = true;
              break;
            }
          }
          if (found) break;
        }
        if (found) {
          set_options(color_owner, "color");
        } else {
          log("CAM" + std::to_string(index) + " color: no sensor owns a COLOR stream");
        }

        // Same imager feeds depth; pin its auto-exposure off too so depth AE
        // cannot keep overriding the manual exposure above.
        try {
          rs2::depth_sensor ds = dev.first<rs2::depth_sensor>();
          set_options(ds, "depth");
        } catch (const rs2::error &e) {
          log("CAM" + std::to_string(index) + " depth exposure set failed: " + e.what());
        }

        // Restart so the options take effect at stream start. If this fails,
        // keep streaming with whatever stuck — just log it.
        try {
          pipe.stop();
          profile = pipe.start(cfg);
          log("CAM" + std::to_string(index) + " pipeline restarted after exposure set");
        } catch (const rs2::error &e) {
          log("CAM" + std::to_string(index) + " pipeline restart failed: " + e.what());
        }
      } catch (const rs2::error &e) {
        log("CAM" + std::to_string(index) + " color option set failed: " + e.what());
      }
    }
    init_lock.unlock();

    // Factory intrinsics of the streamed image (RGB, or IR1 in IR mode), read from
    // the camera firmware, latched on /left_camera/camera_info (CAM0) or
    // /right_camera/camera_info (CAM1) and refreshed at 1 Hz. frame_id = the URDF
    // optical frame of that D405 (camera_l / camera_r in ffw_follower_body.xacro).
    // The image is sent at exactly this resolution (no crop/resize before encoding).
    // With depth on, the same for the depth stream on /<side>_camera/depth/camera_info
    // (frame camera_<l|r>_depth_optical_frame), and the firmware depth -> image
    // extrinsic is logged (URDF assumes identity: realsense d405 macro offsets 0).
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr d405_info_pub, d405_depth_info_pub;
    rclcpp::TimerBase::SharedPtr d405_info_timer;
    if (node && (index == 0 || index == 1)) {
      const std::string side = index == 0 ? "left" : "right";
      const std::string frame = std::string(index == 0 ? "camera_l" : "camera_r") +
                                (rgb_mode ? "_color_optical_frame" : "_infra1_optical_frame");
      auto vsp = (rgb_mode ? profile.get_stream(RS2_STREAM_COLOR)
                           : profile.get_stream(RS2_STREAM_INFRARED, 1))
                     .as<rs2::video_stream_profile>();
      const rs2_intrinsics intr = vsp.get_intrinsics();
      auto ci = std::make_shared<sensor_msgs::msg::CameraInfo>(camera_info_from_rs(intr, frame));
      d405_info_pub = node->create_publisher<sensor_msgs::msg::CameraInfo>(
          "/" + side + "_camera/camera_info", rclcpp::QoS(1).transient_local().reliable());
      ci->header.stamp = node->now();
      d405_info_pub->publish(*ci);
      std::shared_ptr<sensor_msgs::msg::CameraInfo> dci;
      if (enable_depth) {
        auto dsp = profile.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
        const rs2_intrinsics dintr = dsp.get_intrinsics();
        const std::string dframe = std::string(index == 0 ? "camera_l" : "camera_r") + "_depth_optical_frame";
        dci = std::make_shared<sensor_msgs::msg::CameraInfo>(camera_info_from_rs(dintr, dframe));
        d405_depth_info_pub = node->create_publisher<sensor_msgs::msg::CameraInfo>(
            "/" + side + "_camera/depth/camera_info", rclcpp::QoS(1).transient_local().reliable());
        dci->header.stamp = ci->header.stamp;
        d405_depth_info_pub->publish(*dci);
        std::ostringstream od;
        od << std::fixed << std::setprecision(3) << "CAM" << index << " " << serial << " : published /"
           << side << "_camera/depth/camera_info (firmware calib, model "
           << rs2_distortion_to_string(dintr.model) << ") " << dintr.width << "x" << dintr.height
           << " fx=" << dintr.fx << " fy=" << dintr.fy << " cx=" << dintr.ppx << " cy=" << dintr.ppy
           << " d=[" << dintr.coeffs[0] << " " << dintr.coeffs[1] << " " << dintr.coeffs[2] << " "
           << dintr.coeffs[3] << " " << dintr.coeffs[4] << "] frame=" << dframe;
        log(od.str());
        // Firmware extrinsic depth -> streamed image (rotation column-major, translation m).
        try {
          const rs2_extrinsics ex = dsp.get_extrinsics_to(vsp);
          const double tr = ex.rotation[0] + ex.rotation[4] + ex.rotation[8];
          const double ang_deg = std::acos(std::clamp((tr - 1.0) / 2.0, -1.0, 1.0)) * 180.0 / M_PI;
          std::ostringstream oe;
          oe << std::setprecision(6) << "CAM" << index << " " << serial << " : firmware extrinsic depth -> "
             << (rgb_mode ? "color" : "infra1") << ": rotation " << ang_deg << " deg, translation ["
             << ex.translation[0] * 1000.0 << " " << ex.translation[1] * 1000.0 << " "
             << ex.translation[2] * 1000.0 << "] mm, R(col-major)=[";
          for (int k = 0; k < 9; ++k) oe << ex.rotation[k] << (k < 8 ? " " : "]");
          log(oe.str());
        } catch (const rs2::error &e) {
          log("CAM" + std::to_string(index) + " : depth extrinsic query failed: " + e.what());
        }
      }
      d405_info_timer = node->create_wall_timer(std::chrono::seconds(1),
          [node, ci, dci, pub = d405_info_pub, dpub = d405_depth_info_pub] {
        ci->header.stamp = node->now();
        pub->publish(*ci);
        if (dci && dpub) {
          dci->header.stamp = ci->header.stamp;
          dpub->publish(*dci);
        }
      });
      std::ostringstream os;
      os << std::fixed << std::setprecision(3) << "CAM" << index << " " << serial
         << " : published /" << side << "_camera/camera_info (firmware calib, "
         << (rgb_mode ? "color" : "infra1") << ", model " << rs2_distortion_to_string(intr.model)
         << ") " << intr.width << "x" << intr.height << " fx=" << intr.fx << " fy=" << intr.fy
         << " cx=" << intr.ppx << " cy=" << intr.ppy << " d=[" << intr.coeffs[0] << " "
         << intr.coeffs[1] << " " << intr.coeffs[2] << " " << intr.coeffs[3] << " "
         << intr.coeffs[4] << "] frame=" << frame;
      log(os.str());
    }

    size_t second_bpp = rgb_mode ? 3 : 1;
    std::vector<uint8_t> depth8(width * height, 0);
    std::vector<uint16_t> depth16(depth_z16 ? width * height : 0, 0);
    size_t z16_bytes_acc = 0;   // wire bytes since the last rate log
    int z16_frames_acc = 0;
    auto z16_t0 = std::chrono::steady_clock::now();
    std::vector<uint8_t> second_buf(width * height * second_bpp, 0);
    std::string cam_name = "CAM" + std::to_string(index);
    bool ts_domain_logged = false;
    LatAcc lat_rs, lat_toa, exp_us, frame_minus_sensor;
    int lat_frames = 0;

    while (g_running && rclcpp::ok()) {
      rs2::frameset frames;
      try {
        frames = pipe.wait_for_frames(5000);
      } catch (const rs2::error &e) {
        log(cam_name + " wait_for_frames error: " + e.what());
        continue;
      }

      rs2::depth_frame depth = frames.get_depth_frame();
      if (enable_depth && !depth) continue;

      rs2::frame second_base;
      if (rgb_mode) {
        second_base = frames.get_color_frame();
      } else {
        second_base = frames.get_infrared_frame(1);
      }
      if (!second_base) continue;
      rs2::video_frame second_frame = second_base.as<rs2::video_frame>();
      if (!second_frame) continue;

      // Per-frame capture time (epoch ns): RTP timestamp of the RGB/IR (and
      // mjpeg8 depth) stream, stamp_ns of the Z16 depth stream.
      const uint64_t got_ns = sys_now_ns();   // frameset handed to us by librealsense
      const uint64_t second_ns = rs_capture_ns(second_frame);
      // Where the capture->network latency goes (logged every ~30 s):
      //   rs   = capture -> wait_for_frames() returned
      //   toa  = capture -> librealsense TIME_OF_ARRIVAL (frame reached the host)
      //   sent = capture -> last RTP packet into udpsink (jpeg encode included)
      lat_rs.add((double(got_ns) - double(second_ns)) / 1e6);
      if (second_frame.supports_frame_metadata(RS2_FRAME_METADATA_TIME_OF_ARRIVAL))
        lat_toa.add(double(second_frame.get_frame_metadata(RS2_FRAME_METADATA_TIME_OF_ARRIVAL)) -
                    double(second_ns) / 1e6);
      if (second_frame.supports_frame_metadata(RS2_FRAME_METADATA_ACTUAL_EXPOSURE))
        exp_us.add(double(second_frame.get_frame_metadata(RS2_FRAME_METADATA_ACTUAL_EXPOSURE)));
      if (second_frame.supports_frame_metadata(RS2_FRAME_METADATA_FRAME_TIMESTAMP) &&
          second_frame.supports_frame_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP))
        frame_minus_sensor.add((double(second_frame.get_frame_metadata(RS2_FRAME_METADATA_FRAME_TIMESTAMP)) -
                                double(second_frame.get_frame_metadata(RS2_FRAME_METADATA_SENSOR_TIMESTAMP))) / 1e3);
      if (++lat_frames >= fps * 30) {
        lat_frames = 0;
        log(cam_name + " latency mean/max ms: capture->rs " + lat_rs.take() +
            ", ->host arrival " + lat_toa.take() + ", ->sent " + second_enc.sent_lat->take() +
            " | exposure_us " + exp_us.take() + ", frame_ts-sensor_ts ms " + frame_minus_sensor.take());
      }
      const uint64_t depth_ns = (enable_depth && depth) ? rs_capture_ns(depth) : second_ns;
      if (!ts_domain_logged) {
        ts_domain_logged = true;
        log(cam_name + " : capture timestamps from domain '" +
            rs2_timestamp_domain_to_string(second_frame.get_frame_timestamp_domain()) + "'" +
            (enable_depth && depth
                 ? std::string(" (depth '") +
                       rs2_timestamp_domain_to_string(depth.get_frame_timestamp_domain()) + "')"
                 : std::string()));
      }

      // Log latest hardware timestamp
      {
        std::lock_guard<std::mutex> lck(timestamp_mutex);
        latest_timestamps[cam_name] = frames.get_timestamp();
      }
      frames_captured[cam_name]++;

      // Depth → lossless Z16 over UDP
      if (enable_depth && depth_z16) {
        const uint16_t *draw = reinterpret_cast<const uint16_t *>(depth.get_data());
        const uint16_t *src = draw;
        if (depth.get_stride_in_bytes() != width * 2) {
          int dstride = depth.get_stride_in_bytes() / 2;
          for (int y = 0; y < height; ++y)
            std::memcpy(depth16.data() + y * width, draw + y * dstride, width * 2);
          src = depth16.data();
        }
        z16_bytes_acc += depth_sender.send(src, width, height, depth_scale, depth_ns);
        if (++z16_frames_acc >= fps * 30) {  // every ~30 s
          double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - z16_t0).count();
          double kb = z16_bytes_acc / 1024.0 / z16_frames_acc;
          double raw_kb = width * height * 2 / 1024.0;
          std::ostringstream os;
          os << std::fixed << std::setprecision(1) << cam_name << " depth " << depth_codec << ": "
             << kb << " KB/frame (" << raw_kb / std::max(kb, 1e-3) << "x), "
             << z16_bytes_acc * 8.0 / 1e6 / std::max(el, 1e-3) << " Mbps";
          log(os.str());
          z16_bytes_acc = 0;
          z16_frames_acc = 0;
          z16_t0 = std::chrono::steady_clock::now();
        }
      }

      // Depth → 8-bit (nonlinear, see depth_curve.hpp)
      if (enable_depth && !depth_z16) {
        const uint16_t *draw = reinterpret_cast<const uint16_t *>(depth.get_data());
        int dstride = depth.get_stride_in_bytes() / 2;
        const uint8_t *lut = depth_lut.data();
        for (int y = 0; y < height; ++y) {
          const uint16_t *row = draw + y * dstride;
          uint8_t *out_row = depth8.data() + y * width;
          for (int x = 0; x < width; ++x) out_row[x] = lut[row[x]];
        }
      }

      // Second stream (IR or RGB) copy with stride handling
      const uint8_t *iraw = reinterpret_cast<const uint8_t *>(second_frame.get_data());
      int istride = second_frame.get_stride_in_bytes();
      if (rgb_mode) {
        if (istride == width * 3) {
          std::memcpy(second_buf.data(), iraw, second_buf.size());
        } else {
          for (int y = 0; y < height; ++y) {
            std::memcpy(second_buf.data() + y * width * 3, iraw + y * istride, width * 3);
          }
        }
      } else {
        for (int y = 0; y < height; ++y) {
          std::memcpy(second_buf.data() + y * width, iraw + y * istride, width);
        }
      }

      // Push frames into GStreamer pipelines
      if (enable_depth && !depth_z16 &&
          !gst_encoder_push_frame(depth_enc, depth8.data(), depth8.size(), depth_ns)) {
        log(cam_name + " : gst_encoder_push_frame(depth) failed, stopping");
        break;
      }
      if (!gst_encoder_push_frame(second_enc, second_buf.data(), second_buf.size(), second_ns)) {
        log(cam_name + " : gst_encoder_push_frame(second) failed, stopping");
        break;
      }
    }

    pipe.stop();
  } catch (const rs2::error &e) {
    log("CAM" + std::to_string(index) + " FAILED (rs2::error): " + e.what());
  } catch (const std::exception &e) {
    log("CAM" + std::to_string(index) + " EXCEPTION: " + e.what());
  }

  if (depth_enc.pipeline) destroy_gst_stream(depth_enc);
  destroy_gst_stream(second_enc);
  log("=== CAM" + std::to_string(index) + " " + serial + " : stopped ===");
}

int main(int argc, char **argv) {
  if (argc < 3) {
    std::cerr << "Usage: " << argv[0]
              << " <dest_ip> <base_port> [width=480] [height=270] [fps=30] "
                 "[max_depth_m=1.0] [--depth-codec zstd|raw|mjpeg8] [--depth-zstd-level <n>] "
                 "[--depth-min <m>] [--depth-knee <m>] [--depth-knee-frac <f>] "
                 "[--enable-d405s|--disable-d405s] "
                 "[--d435-rgb|--no-d435-rgb] [--dual-rgb-no-depth] "
                 "[--disable-left-d405] "
                 "[--color-exposure <us>] "
                 "[--color-wb <K>] [--d435-fps <n>] [--d435-codec mjpeg|h264] [--d435-bitrate <kbps>] "
                 "[--d435-apriltag-hz <hz>] [--no-d435-apriltag] "
                 "[--no-d435-imu] [--d435-imu-gyro-hz <n>] [--d435-imu-accel-hz <n>] [--d435-calib <yaml>] "
                 "[--h264|--mjpeg] (D405s; default MJPEG)"
              << std::endl;
    return 1;
  }

  std::vector<std::string> positional_args;
  bool enable_d405s = true;
  bool d435_rgb_enabled = true;
  bool d435_apriltag = true;   // --no-d435-apriltag turns the board tap off
  double d435_apriltag_hz = 15.0;  // detection passes/s (capped by the D435 fps)
  bool d435_imu = true;        // D435i motion sensor (skipped on a plain D435)
  int d435_imu_gyro_hz = 200;  // nearest offered rate is used (BMI055: 200/400)
  int d435_imu_accel_hz = 250; // (63/250, or 100/200 on newer firmware)
  bool dual_rgb_no_depth = false;  // profile: both D405s stream RGB, depth off
  bool disable_left_d405 = false;  // skip the left D405 (cam_idx 0) entirely
  int d435_fps = 0;            // 0 = follow the shared fps
  std::string d435_calib;      // OpenCV yaml (camera_matrix, distortion_coefficients); empty = factory
  int d435_bitrate_kbps = 10000;  // h264 only: 720p@15 ~83 KB/frame, as the OAK-D's 20 Mbps @ 30
  // D435 head stream codec, independent of the D405s' --h264/--mjpeg: MJPEG
  // (jpegenc q90, same as the OAK-D MJPEG feed) by default -- every frame is
  // intra, so a lost packet costs that one frame instead of smearing blocks
  // until the next H264 keyframe.
  bool d435_mjpeg = true;
  // D405 RGB + depth codec: MJPEG q90 by default (intra-only, a lost packet
  // costs one frame); --h264 → x264enc zerolatency at x264's 2 Mbps default.
  bool mjpeg = true;
  ffw_stream::depth_curve::Params depth_params;  // max_m comes from max_depth_m below
  // D405 depth: lossless Z16 + zstd over plain UDP by default (depth_udp.hpp);
  // "raw" = uncompressed Z16; "mjpeg8" = legacy 8-bit curve through gst.
  std::string depth_codec = "zstd";
  int depth_zstd_level = 1;
  int color_exposure_us = -1;  // -1 = leave SDK default auto-exposure
  int color_wb = -1;           // -1 = leave SDK default white balance
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--enable-d405s") {
      enable_d405s = true;
    } else if (arg == "--disable-d405s") {
      enable_d405s = false;
    } else if (arg == "--d435-rgb") {
      d435_rgb_enabled = true;
    } else if (arg == "--no-d435-rgb") {
      d435_rgb_enabled = false;
    } else if (arg == "--dual-rgb-no-depth") {
      dual_rgb_no_depth = true;
    } else if (arg == "--disable-left-d405") {
      disable_left_d405 = true;
    } else if (arg == "--color-exposure") {
      if (i + 1 < argc) {
        color_exposure_us = std::atoi(argv[++i]);
      }
    } else if (arg == "--color-wb") {
      if (i + 1 < argc) {
        color_wb = std::atoi(argv[++i]);
      }
    } else if (arg == "--d435-apriltag-hz") {
      if (i + 1 < argc) {
        d435_apriltag_hz = std::atof(argv[++i]);
      }
    } else if (arg == "--no-d435-apriltag") {
      d435_apriltag = false;
    } else if (arg == "--no-d435-imu") {
      d435_imu = false;
    } else if (arg == "--d435-imu-gyro-hz") {
      if (i + 1 < argc) {
        d435_imu_gyro_hz = std::atoi(argv[++i]);
      }
    } else if (arg == "--d435-imu-accel-hz") {
      if (i + 1 < argc) {
        d435_imu_accel_hz = std::atoi(argv[++i]);
      }
    } else if (arg == "--d435-codec") {
      if (i + 1 < argc) {
        d435_mjpeg = std::string(argv[++i]) != "h264";
      }
    } else if (arg == "--d435-bitrate") {
      if (i + 1 < argc) {
        d435_bitrate_kbps = std::atoi(argv[++i]);
      }
    } else if (arg == "--d435-calib") {
      if (i + 1 < argc) {
        d435_calib = argv[++i];
      }
    } else if (arg == "--d435-fps") {
      if (i + 1 < argc) {
        d435_fps = std::atoi(argv[++i]);
      }
    } else if (arg == "--depth-codec") {
      if (i + 1 < argc) depth_codec = argv[++i];
    } else if (arg == "--depth-zstd-level") {
      if (i + 1 < argc) depth_zstd_level = std::atoi(argv[++i]);
    } else if (arg == "--depth-min") {
      if (i + 1 < argc) depth_params.min_m = std::atof(argv[++i]);
    } else if (arg == "--depth-knee") {
      if (i + 1 < argc) depth_params.knee_m = std::atof(argv[++i]);
    } else if (arg == "--depth-knee-frac") {
      if (i + 1 < argc) depth_params.knee_frac = std::atof(argv[++i]);
    } else if (arg == "--mjpeg") {
      mjpeg = true;
    } else if (arg == "--h264") {
      mjpeg = false;
    } else {
      positional_args.push_back(arg);
    }
  }

  if (depth_codec != "zstd" && depth_codec != "raw" && depth_codec != "mjpeg8") {
    std::cerr << "--depth-codec must be zstd, raw or mjpeg8 (got " << depth_codec << ")" << std::endl;
    return 1;
  }

  if (positional_args.size() < 2) {
    std::cerr << "Missing required positional arguments." << std::endl;
    return 1;
  }

  std::string dest_ip = positional_args[0];
  int base_port = std::atoi(positional_args[1].c_str());

  int width = 480;
  int height = 270;
  int fps = 15;  // revamp: everything 15Hz, no more 30Hz anywhere
  float max_depth_m = 1.0f;

  if (positional_args.size() > 2) width = std::atoi(positional_args[2].c_str());
  if (positional_args.size() > 3) height = std::atoi(positional_args[3].c_str());
  if (positional_args.size() > 4) fps = std::atoi(positional_args[4].c_str());
  if (positional_args.size() > 5) max_depth_m = static_cast<float>(std::atof(positional_args[5].c_str()));

  if (width == 0) width = 480;
  if (height == 0) height = 270;
  if (fps == 0) fps = 15;
  if (d435_fps <= 0) d435_fps = fps;
  if (max_depth_m <= 0) max_depth_m = 1.0f;
  depth_params.max_m = max_depth_m;

  std::signal(SIGINT, on_sigint);

  gst_init(nullptr, nullptr);

  // Turn this executable into a ROS node so the D435 RGB stream can publish its
  // intrinsics on /d435/camera_info with zero latency (transient_local, reliable).
  // rclcpp's SIGINT handler makes rclcpp::ok() go false on Ctrl-C; the streaming
  // threads check it alongside g_running so shutdown completes.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("realsense_udp_streamer");
  auto cam_info_pub = node->create_publisher<sensor_msgs::msg::CameraInfo>(
      "/d435/camera_info", rclcpp::QoS(1).transient_local().reliable());
  // Spin for the board detector's /head_camera_tf subscription.
  std::thread([node] { rclcpp::spin(node); }).detach();

  rs2::context ctx;
  auto devices = ctx.query_devices();
  if (devices.size() == 0) {
    std::cerr << "No devices found!" << std::endl;
    return 1;
  }

  // The head D435/D435i (USB PID 0B07 / 0B3A) is told apart from the D405
  // hand cameras (0B5B) by product ID, falling back to the model name.
  auto is_d435 = [](const rs2::device &dev) {
    std::string pid = dev.supports(RS2_CAMERA_INFO_PRODUCT_ID)
                          ? dev.get_info(RS2_CAMERA_INFO_PRODUCT_ID) : "";
    std::transform(pid.begin(), pid.end(), pid.begin(), ::toupper);
    if (pid == "0B07" || pid == "0B3A") return true;
    std::string name = dev.supports(RS2_CAMERA_INFO_NAME)
                           ? dev.get_info(RS2_CAMERA_INFO_NAME) : "";
    return name.find("D435") != std::string::npos;
  };

  std::vector<std::string> serials;
  std::vector<bool> d435_flags;
  for (size_t i = 0; i < devices.size(); ++i) {
    std::string serial =
        devices[i].supports(RS2_CAMERA_INFO_SERIAL_NUMBER)
            ? devices[i].get_info(RS2_CAMERA_INFO_SERIAL_NUMBER)
            : "";
    serials.push_back(serial);
    d435_flags.push_back(is_d435(devices[i]));
  }
  
  // Reverse the default SDK enumeration order so Left becomes 0 and Right becomes 1
  std::reverse(serials.begin(), serials.end());
  std::reverse(d435_flags.begin(), d435_flags.end());

  log("Destination: " + dest_ip + "  base_port=" + std::to_string(base_port) +
      "  " + std::to_string(width) + "x" + std::to_string(height) + "@" +
      std::to_string(fps) + "  max_depth=" + std::to_string(max_depth_m) + "m" +
      "  codec=" + std::string(mjpeg ? "mjpeg" : "h264") +
      "  depth_codec=" + depth_codec +
      "  d405s=" + std::string(enable_d405s ? "on" : "off") +
      "  d435_rgb=" + std::string(d435_rgb_enabled ? "on" : "off") +
      "  d435_fps=" + std::to_string(d435_fps) +
      "  d435_codec=" + std::string(d435_mjpeg ? "mjpeg" : "h264") +
      "  d435_imu=" + std::string(d435_imu ? "on" : "off") +
      "  dual_rgb_no_depth=" + std::string(dual_rgb_no_depth ? "on" : "off") +
      "  disable_left_d405=" + std::string(disable_left_d405 ? "on" : "off") +
      "  color_exposure_us=" + std::to_string(color_exposure_us) +
      "  color_wb=" + std::to_string(color_wb));

  std::vector<std::thread> threads;
  int cam_idx = 0;
  for (size_t i = 0; i < serials.size(); ++i) {
    if (d435_flags[i]) {
      if (d435_rgb_enabled) {
        // The D435i replacing the ZED: Stream 720p RGB to the ZED's port
        int rgb_port = base_port + 100;
        frames_captured["RGB"];
        threads.emplace_back(stream_camera_rgb, serials[i], dest_ip, rgb_port,
                             1280, 720, d435_fps, d435_mjpeg, node, cam_info_pub, d435_apriltag,
                             d435_bitrate_kbps, d435_apriltag_hz,
                             d435_imu, d435_imu_gyro_hz, d435_imu_accel_hz, d435_calib);
      } else {
        log("CAM RGB " + serials[i] + " (D435): --no-d435-rgb -- not opened");
      }
    } else if (enable_d405s) {
      if (disable_left_d405 && cam_idx == 0) {
        // Left D405: not opened at all -- zero USB/compute cost from it.
        log("CAM0 (left D405): disabled via --disable-left-d405 -- not opened");
        cam_idx++;
        continue;
      }
      int depth_port = base_port + cam_idx * 2;
      int ir_port = depth_port + 1;
      // Both D405s always stream RGB now (no more left=IR profile) -- at
      // 15Hz, both-RGB+both-depth fits comfortably under the USB budget the
      // old 30fps legacy default already used. dual_rgb_no_depth now purely
      // toggles depth capture/transmission on/off; it no longer changes
      // which cameras are RGB, since that's unconditional.
      bool rgb_mode = true;
      bool enable_depth = !dual_rgb_no_depth;
      frames_captured["CAM" + std::to_string(cam_idx)];
      threads.emplace_back(stream_camera, serials[i], cam_idx,
                           dest_ip, depth_port, ir_port, width, height, fps,
                           depth_params, mjpeg, rgb_mode, color_exposure_us, color_wb,
                           enable_depth, depth_codec, depth_zstd_level, node);
      cam_idx++;
    }
  }

  for (auto &t : threads) {
    t.detach();
  }

  // Monitor Loop Setup
  auto last_print_time = std::chrono::steady_clock::now();
  std::map<std::string, int> last_frame_counts;

  // Telemetry UDP Socket
  int telemetry_sock = socket(AF_INET, SOCK_DGRAM, 0);
  struct sockaddr_in telemetry_addr;
  memset(&telemetry_addr, 0, sizeof(telemetry_addr));
  telemetry_addr.sin_family = AF_INET;
  telemetry_addr.sin_port = htons(base_port + 200);
  inet_pton(AF_INET, dest_ip.c_str(), &telemetry_addr.sin_addr);

  // Startup watchdog: if NO camera has produced a single frame this long after
  // start, the bring-up is hung (see g_rs_init_mutex) -- say so and exit so
  // the launch reports the process died instead of streaming nothing silently.
  constexpr double kNoFrameExitS = 30.0;
  const auto start_time = std::chrono::steady_clock::now();
  bool any_frame = false;

  while (g_running && rclcpp::ok()) {
    std::this_thread::sleep_for(std::chrono::seconds(5));

    auto now = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(now - last_print_time).count();

    if (!any_frame && !frames_captured.empty()) {
      for (const auto& [cam, count] : frames_captured) {
        if (count.load() > 0) any_frame = true;
      }
      double since_start = std::chrono::duration<double>(now - start_time).count();
      if (!any_frame && since_start > kNoFrameExitS) {
        log("FATAL: no frames from any camera " + std::to_string(int(since_start)) +
            " s after start -- RealSense init hung; exiting (restart the stream)");
        std::_Exit(2);  // camera threads may be deadlocked inside librealsense
      }
    }
    
    std::ostringstream ss;
    ss << "FPS -> ";
    for (const auto& [cam, count] : frames_captured) {
      int current = count.load();
      int delta = current - last_frame_counts[cam];
      last_frame_counts[cam] = current;
      double fps_val = delta / elapsed;
      ss << cam << ": " << std::fixed << std::setprecision(1) << fps_val << " | ";
    }

    {
      std::lock_guard<std::mutex> lck(timestamp_mutex);
      if (latest_timestamps.size() > 0) {
        double min_t = -1.0;
        double max_t = -1.0;
        for (const auto& kv : latest_timestamps) {
          if (min_t < 0 || kv.second < min_t) min_t = kv.second;
          if (max_t < 0 || kv.second > max_t) max_t = kv.second;
        }
        double worst_delay = max_t - min_t;
        ss << "Worst Delay: " << std::fixed << std::setprecision(1) << worst_delay << " ms";
      }
    }
    
    std::string telemetry_msg = ss.str();
    if (telemetry_sock >= 0) {
      sendto(telemetry_sock, telemetry_msg.c_str(), telemetry_msg.length(), 0,
             (struct sockaddr*)&telemetry_addr, sizeof(telemetry_addr));
    }
    
    last_print_time = now;
  }

  if (telemetry_sock >= 0) {
    close(telemetry_sock);
  }

  rclcpp::shutdown();
  log("\n=== Done ===");
  return 0;
}