#include <cv_bridge/cv_bridge.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

#include <opencv2/opencv.hpp>

#include "ffw_stream/depth_curve.hpp"
#include "ffw_stream/depth_udp.hpp"
#include "ffw_stream/rtp_capture_stream.hpp"

#include <iostream>
#include <array>
#include <limits>
#include <map>
#include <mutex>
#include <thread>
#include <vector>
#include <atomic>
#include <ctime>
#include <cstdlib>
#include <cstring>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>

class RealsenseUDPReceiver : public rclcpp::Node {
public:
  RealsenseUDPReceiver() : Node("realsense_udp_receiver") {
    gst_init(nullptr, nullptr);  // D405 RTP feeds run their own GStreamer pipelines
    this->declare_parameter<int>("base_port", 9000);
    this->declare_parameter<int>("num_cameras", 2);
    this->declare_parameter<bool>("headless", false);
    this->declare_parameter<bool>("enable_d405s", true);
    this->declare_parameter<bool>("dual_rgb_no_depth", false);
    this->declare_parameter<bool>("disable_left_d405", false);
    this->declare_parameter<int>("depthai_video_port", 9100);
    this->declare_parameter<int>("oakd_720p_video_port", 9110);
    // "auto": the head camera is told by its UDP port -- OAK-D 720p on
    // oakd_720p_video_port (9110), D435 on base_port+100 (9100). Both are
    // always listened on; the dashboard shows whichever is live.
    this->declare_parameter<std::string>("rgb_source", "auto");
    this->declare_parameter<std::string>("oakd_codec", "h264");
    this->declare_parameter<std::string>("rs_codec", "mjpeg");
    // D405 depth: "zstd" (default) / "raw" = lossless Z16 over plain UDP
    // (depth_udp.hpp; both handled by the same loop, the codec is per frame);
    // "mjpeg8" = legacy 8-bit curve-mapped depth decoded with rs_codec.
    this->declare_parameter<std::string>("depth_codec", "zstd");
    // D405 depth code -> meters (ffw_stream/depth_curve.hpp); must match the
    // streamer's --depth-min / max_depth_m / --depth-knee / --depth-knee-frac.
    {
      ffw_stream::depth_curve::Params d;
      this->declare_parameter<double>("depth_min_m", d.min_m);
      this->declare_parameter<double>("depth_max_m", d.max_m);
      this->declare_parameter<double>("depth_knee_m", d.knee_m);
      this->declare_parameter<double>("depth_knee_frac", d.knee_frac);
    }
    // D435 head stream on base_port+100: its own codec (streamer --d435-codec,
    // default mjpeg), independent of the D405s' rs_codec.
    this->declare_parameter<std::string>("d435_codec", "mjpeg");
    // Side focus: show only the two D405s, magnified, as one horizontal row
    // [left depth | left RGB | right RGB | right depth] (head feed hidden),
    // scaled to fit side_focus_max_width x side_focus_max_height. 'f' toggles.
    this->declare_parameter<bool>("side_focus", false);
    this->declare_parameter<int>("side_focus_max_width", 1900);
    this->declare_parameter<int>("side_focus_max_height", 1000);

    int base_port = this->get_parameter("base_port").as_int();
    num_cameras_ = this->get_parameter("num_cameras").as_int();
    bool enable_d405s = this->get_parameter("enable_d405s").as_bool();
    dual_rgb_no_depth_ = this->get_parameter("dual_rgb_no_depth").as_bool();
    disable_left_d405_ = this->get_parameter("disable_left_d405").as_bool();
    int depthai_video_port = this->get_parameter("depthai_video_port").as_int();
    int oakd_720p_video_port = this->get_parameter("oakd_720p_video_port").as_int();
    rgb_source_ = this->get_parameter("rgb_source").as_string();
    oakd_codec_ = this->get_parameter("oakd_codec").as_string();
    rs_codec_ = this->get_parameter("rs_codec").as_string();
    d435_codec_ = this->get_parameter("d435_codec").as_string();
    depth_codec_ = this->get_parameter("depth_codec").as_string();
    {
      ffw_stream::depth_curve::Params d;
      d.min_m = this->get_parameter("depth_min_m").as_double();
      d.max_m = this->get_parameter("depth_max_m").as_double();
      d.knee_m = this->get_parameter("depth_knee_m").as_double();
      d.knee_frac = this->get_parameter("depth_knee_frac").as_double();
      ffw_stream::depth_curve::Curve curve(d);
      depth_decode_lut_ = curve.decode_lut();
      depth_curve_ = curve;
      depth_max_m_ = static_cast<float>(curve.params().max_m);
      RCLCPP_INFO(this->get_logger(), "D405 depth curve: %.3f..%.3f m, %.0f%% of codes below %.3f m (lambda=%.1f mm)",
                  curve.params().min_m, curve.params().max_m, curve.params().knee_frac * 100.0,
                  curve.params().knee_m, curve.lambda() * 1000.0);
    }
    side_focus_ = this->get_parameter("side_focus").as_bool();
    side_focus_max_width_ = this->get_parameter("side_focus_max_width").as_int();
    side_focus_max_height_ = this->get_parameter("side_focus_max_height").as_int();

    RCLCPP_INFO(this->get_logger(), "Starting Multi-Camera UDP Receiver (base_port=%d, num_cameras=%d)", base_port, num_cameras_);

    if (enable_d405s) {
      pub_ir_.resize(num_cameras_);
      if (!dual_rgb_no_depth_) {
        pub_depth_.resize(num_cameras_);
        pub_depth_m_.resize(num_cameras_);
      }

      for (int i = 0; i < num_cameras_; ++i) {
        if (disable_left_d405_ && i == 0) {
          // Left D405 disabled at the sender: don't open its ports at all.
          continue;
        }
        std::string ns = "camera_" + std::to_string(i);

        pub_ir_[i] = this->create_publisher<sensor_msgs::msg::Image>(ns + "/infra1/image_rect_raw", 10);

        int depth_port = base_port + (i * 2);
        int ir_port = depth_port + 1;

        if (!dual_rgb_no_depth_) {
          pub_depth_[i] = this->create_publisher<sensor_msgs::msg::Image>(ns + "/depth/image_rect_raw", 10);
          // image_rect_raw: mono8 curve code (mjpeg8) or 16UC1 raw D405 units
          // (zstd/raw; meters = value * depth_scale, logged on connect).
          // Decoded metric depth (32FC1 meters, NaN = no depth; REP 118).
          pub_depth_m_[i] = this->create_publisher<sensor_msgs::msg::Image>(ns + "/depth/image_meters", 10);
          if (depth_codec_ == "mjpeg8") {
            threads_.emplace_back(&RealsenseUDPReceiver::streamLoop, this, i, "Depth", depth_port, pub_depth_[i]);
          } else {
            threads_.emplace_back(&RealsenseUDPReceiver::depthZ16Loop, this, i, depth_port);
          }
        }
        threads_.emplace_back(&RealsenseUDPReceiver::streamLoop, this, i, "IR", ir_port, pub_ir_[i]);
      }
      if (dual_rgb_no_depth_) {
        RCLCPP_INFO(this->get_logger(), "dual_rgb_no_depth: both D405s received as RGB, depth ports not opened");
      }
      if (disable_left_d405_) {
        RCLCPP_INFO(this->get_logger(), "disable_left_d405: Cam0 (left) ports not opened");
      }
    } else {
      RCLCPP_INFO(this->get_logger(), "D405 streams disabled; only RGB/base_port+100 will be received");
    }

    bool headless = this->get_parameter("headless").as_bool();
    const char *display = std::getenv("DISPLAY");
    const char *wayland_display = std::getenv("WAYLAND_DISPLAY");
    RCLCPP_INFO(this->get_logger(), "GUI env: DISPLAY=%s WAYLAND_DISPLAY=%s",
                display ? display : "<unset>",
                wayland_display ? wayland_display : "<unset>");

    if (!headless) {
      display_thread_ = std::thread(&RealsenseUDPReceiver::displayLoop, this);
    } else {
      RCLCPP_INFO(this->get_logger(), "Running in HEADLESS mode (No OpenCV Windows)");
    }

    // AprilTag board-pose telemetry (depthai_720p_udp_streamer), drawn on the
    // dashboard overlay the same way as the UDP-sourced telemetry strings --
    // just another entry in latest_telemetry_, no separate rendering path.
    apriltag_telemetry_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/head_camera/apriltag_telemetry", rclcpp::QoS(1).best_effort(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        latest_telemetry_["AprilTag"] = msg->data;
      });

    int zed_port = base_port + 100;
    threads_.emplace_back(&RealsenseUDPReceiver::zedStreamLoop, this, zed_port);

    // Realsense telemetry on base_port + 200
    int rs_telemetry_port = base_port + 200;
    threads_.emplace_back(&RealsenseUDPReceiver::telemetryReceiverLoop, this, "RS", rs_telemetry_port);

    // OAK-D (depthai) telemetry on depthai_video_port + 200 (bidirectional — RTT calibration)
    int depthai_telemetry_port = depthai_video_port + 200;
    threads_.emplace_back(&RealsenseUDPReceiver::oakdTelemetryLoop, this, depthai_telemetry_port, "OAK-D");

    // OAK-D 720p raw stream on oakd_720p_video_port — auto-detected, always listening.
    // Display prefers this feed over the 1080p fallback when both are present.
    threads_.emplace_back(&RealsenseUDPReceiver::oakd720pStreamLoop, this, oakd_720p_video_port);

    // OAK-D 720p telemetry on oakd_720p_video_port + 200 (bidirectional — RTT calibration)
    threads_.emplace_back(&RealsenseUDPReceiver::oakdTelemetryLoop, this,
                          oakd_720p_video_port + 200, "OAK-720p");
  }

  ~RealsenseUDPReceiver() {
    running_ = false;
    for (auto &t : threads_) {
      if (t.joinable()) t.join();
    }
    if (display_thread_.joinable()) display_thread_.join();

    cv::destroyAllWindows();
  }

private:
  // Per-feed capture-time bookkeeping (one per receive thread, not shared).
  struct CaptureStats {
    uint64_t stamped = 0;      // frames stamped with the sender capture time
    uint64_t fallback = 0;     // frames stamped with arrival time
    double lat_sum_ms = 0.0;   // arrival - capture
    double lat_max_ms = 0.0;
    bool warned = false;
  };

  // header.stamp for a received frame: the sender capture time when there is
  // one (epoch ns), otherwise arrival time on this machine.
  rclcpp::Time stampFrame(const std::string &feed, CaptureStats &st, uint64_t capture_ns) {
    const uint64_t now_ns = ffw_stream::system_now_ns();
    if (capture_ns == 0) {
      ++st.fallback;
      if (!st.warned) {
        st.warned = true;
        RCLCPP_WARN(this->get_logger(),
                    "[%s] no capture time from the sender (old streamer, or clocks > 2 s apart) -- "
                    "stamping with ARRIVAL time", feed.c_str());
      }
      return rclcpp::Time(static_cast<int64_t>(now_ns), RCL_SYSTEM_TIME);
    }
    ++st.stamped;
    const double lat = (static_cast<double>(now_ns) - static_cast<double>(capture_ns)) / 1e6;
    st.lat_sum_ms += lat;
    st.lat_max_ms = std::max(st.lat_max_ms, lat);
    return rclcpp::Time(static_cast<int64_t>(capture_ns), RCL_SYSTEM_TIME);
  }

  // Logs the capture-stamp coverage + capture->arrival latency, then resets.
  void logCaptureStats(const std::string &feed, CaptureStats &st, uint64_t rejected) {
    const uint64_t n = st.stamped + st.fallback;
    if (n == 0) return;
    RCLCPP_INFO(this->get_logger(),
                "[%s] stamps: %lu/%lu frames capture-time, %lu arrival-time, %lu rejected RTP times; "
                "capture->arrival mean %.1f ms max %.1f ms",
                feed.c_str(), static_cast<unsigned long>(st.stamped), static_cast<unsigned long>(n),
                static_cast<unsigned long>(st.fallback), static_cast<unsigned long>(rejected),
                st.stamped ? st.lat_sum_ms / st.stamped : 0.0, st.lat_max_ms);
    const bool warned = st.warned;
    st = CaptureStats{};
    st.warned = warned;
  }

  void streamLoop(int cam_index, const std::string& type, int port, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub) {
    // Both D405s always send RGB on their "IR" port now (no more left=IR
    // profile) -- dual_rgb_no_depth_ only affects whether depth is opened at
    // all (see the D405 setup block above), not which cameras are RGB.
    bool is_rgb = (type == "IR");

    // The depayloader is named "dep": RtpCaptureStream reads each frame's RTP
    // timestamp there (= sender capture time, see rtp_capture_stream.hpp).
    std::string pipeline;
    if (rs_codec_ == "mjpeg") {
      // MJPEG zero-latency: intra-only → no jitter buffer, instant decode.
      // buffer-size kept: a 480×270 q90 frame is ~10-30 KB but a lost datagram
      // mid-frame would corrupt the whole JPEG, so the socket must hold a frame.
      pipeline = "udpsrc port=" + std::to_string(port) +
        " buffer-size=2147483647 caps=\"application/x-rtp, media=video, encoding-name=JPEG, payload=26\" ! "
        "rtpjpegdepay name=dep ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! "
        "queue max-size-buffers=1 leaky=downstream ! "
        "appsink name=sink drop=true max-buffers=1 sync=false";
    } else {
      pipeline = "udpsrc port=" + std::to_string(port) +
        " buffer-size=2147483647 caps=\"application/x-rtp,media=video,clock-rate=90000,encoding-name=H264\" ! "
        "rtpjitterbuffer latency=5 ! rtph264depay name=dep ! decodebin ! videoconvert ! "
        "video/x-raw,format=BGR ! appsink name=sink drop=true max-buffers=1 sync=false";
    }

    std::string feed_name = "Cam" + std::to_string(cam_index) + "_" + type;

    RCLCPP_INFO(this->get_logger(), "[%s] Starting receiver on %s", feed_name.c_str(), pipeline.c_str());

    // header.stamp = capture time from the sender (RTP timestamp); arrival
    // time only for frames without one (old streamer / clocks > 2 s apart).
    CaptureStats stats;

    while (running_ && rclcpp::ok()) {
      ffw_stream::RtpCaptureStream cap;
      std::string err;
      if (!cap.open(pipeline, &err)) {
        RCLCPP_WARN(this->get_logger(), "[%s] Failed to open UDP stream (%s), retrying in 2s...",
                    feed_name.c_str(), err.c_str());
        std::this_thread::sleep_for(std::chrono::seconds(2));
        continue;
      }

      RCLCPP_INFO(this->get_logger(), "[%s] Successfully connected to %s", feed_name.c_str(), pipeline.c_str());

      cv::Mat frame;
      std_msgs::msg::Header header;
      header.frame_id = "camera_" + std::to_string(cam_index) + "_link";

      while (running_ && rclcpp::ok()) {
        uint64_t capture_ns = 0;
        if (!cap.pull(frame, capture_ns, 100) || frame.empty()) {
          if (cap.failed(&err)) {
            RCLCPP_WARN(this->get_logger(), "[%s] pipeline stopped (%s), reopening", feed_name.c_str(), err.c_str());
            break;
          }
          continue;
        }

        header.stamp = stampFrame(feed_name, stats, capture_ns);

        if (is_rgb) {
          // Right D405 RGB stream: rotate and store as BGR (OpenCV native) for color display
          cv::rotate(frame, frame, cv::ROTATE_90_COUNTERCLOCKWISE);

          sensor_msgs::msg::Image::SharedPtr msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
          pub->publish(*msg);

          {
            std::lock_guard<std::mutex> lock(img_mutex_);
            latest_images_[feed_name] = frame.clone();
          }
        } else {
          // Depth or left IR: convert to grayscale, rotate, publish as mono8
          cv::Mat gray;
          cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
          cv::rotate(gray, gray, cv::ROTATE_90_COUNTERCLOCKWISE);

          sensor_msgs::msg::Image::SharedPtr msg = cv_bridge::CvImage(header, "mono8", gray).toImageMsg();
          pub->publish(*msg);

          if (type == "Depth" && cam_index < static_cast<int>(pub_depth_m_.size()) &&
              pub_depth_m_[cam_index]) {
            // Nonlinear 8-bit code -> meters (depth_curve.hpp); invalid -> NaN.
            cv::Mat meters(gray.size(), CV_32FC1);
            const float nan = std::numeric_limits<float>::quiet_NaN();
            for (int y = 0; y < gray.rows; ++y) {
              const uint8_t *in = gray.ptr<uint8_t>(y);
              float *out = meters.ptr<float>(y);
              for (int x = 0; x < gray.cols; ++x) {
                float m = depth_decode_lut_[in[x]];
                out[x] = m > 0.0f ? m : nan;
              }
            }
            pub_depth_m_[cam_index]->publish(*cv_bridge::CvImage(header, "32FC1", meters).toImageMsg());
          }

          {
            std::lock_guard<std::mutex> lock(img_mutex_);
            latest_images_[feed_name] = gray.clone();
          }
        }

        frames_received_[feed_name]++;
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - fps_timers_[feed_name]).count();
        if (elapsed >= 60.0) {
          double fps_val = (elapsed > 0.0) ? (frames_received_[feed_name] / elapsed) : 0.0;
          if (fps_val < 28.0) {
            RCLCPP_WARN(this->get_logger(), "[%s] Frame drop detected! Average FPS: %.1f", feed_name.c_str(), fps_val);
          }
          logCaptureStats(feed_name, stats, cap.rejected());
          frames_received_[feed_name] = 0;
          fps_timers_[feed_name] = now;
        }
      }
    }
  }

  // Lossless Z16 depth (depth_udp.hpp): reassemble, publish 16UC1 raw units +
  // 32FC1 meters, and feed the dashboard an 8-bit curve-coded copy so the
  // existing colormap path is unchanged.
  void depthZ16Loop(int cam_index, int port) {
    const std::string feed_name = "Cam" + std::to_string(cam_index) + "_Depth";
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
      RCLCPP_ERROR(this->get_logger(), "[%s] socket() failed", feed_name.c_str());
      return;
    }
    int rcvbuf = 8 * 1024 * 1024;  // clamped by net.core.rmem_max
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    timeval tv{0, 200000};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    while (running_ && rclcpp::ok() &&
           bind(sock, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      RCLCPP_WARN(this->get_logger(), "[%s] bind udp:%d failed, retrying in 2s...", feed_name.c_str(), port);
      std::this_thread::sleep_for(std::chrono::seconds(2));
    }
    RCLCPP_INFO(this->get_logger(), "[%s] lossless Z16 depth on udp:%d", feed_name.c_str(), port);

    ffw_stream::depth_udp::DepthReassembler rx;
    CaptureStats stats;
    std::vector<uint8_t> pkt(65536);
    std::array<uint8_t, 65536> code_lut{};
    float lut_scale = -1.0f;
    bool announced = false;
    std_msgs::msg::Header header;
    header.frame_id = "camera_" + std::to_string(cam_index) + "_link";
    const float nan = std::numeric_limits<float>::quiet_NaN();

    while (running_ && rclcpp::ok()) {
      ssize_t n = recv(sock, pkt.data(), pkt.size(), 0);
      if (n <= 0) continue;
      if (!rx.push(pkt.data(), static_cast<size_t>(n))) continue;

      const int w = rx.width(), h = rx.height();
      const float scale = rx.depth_scale();
      if (scale != lut_scale) {
        for (int r = 0; r < 65536; ++r) code_lut[r] = depth_curve_.encode(r * double(scale));
        code_lut[0] = 0;
        lut_scale = scale;
      }
      if (!announced) {
        RCLCPP_INFO(this->get_logger(), "[%s] first frame %dx%d, %s, depth_scale=%g m/unit, %.1f KB",
                    feed_name.c_str(), w, h,
                    rx.codec() == ffw_stream::depth_udp::Codec::kZstdDelta ? "zstd+delta"
                    : rx.compressed() ? "zstd" : "raw", scale,
                    rx.payload_size() / 1024.0);
        announced = true;
      }

      cv::Mat z16(h, w, CV_16UC1, const_cast<uint16_t *>(rx.frame().data()));
      cv::Mat z16r;
      cv::rotate(z16, z16r, cv::ROTATE_90_COUNTERCLOCKWISE);
      {
        // stamp_ns = sender capture time (epoch ns); implausible (old
        // streamer stamped send time is still fine, garbage is not) -> arrival.
        const uint64_t cap_ns = rx.stamp_ns(), now_ns = ffw_stream::system_now_ns();
        const uint64_t skew = cap_ns > now_ns ? cap_ns - now_ns : now_ns - cap_ns;
        header.stamp = stampFrame(feed_name, stats,
                                  skew <= ffw_stream::RtpCaptureStream::kMaxSkewNs ? cap_ns : 0);
      }

      if (cam_index < static_cast<int>(pub_depth_.size()) && pub_depth_[cam_index]) {
        pub_depth_[cam_index]->publish(*cv_bridge::CvImage(header, "16UC1", z16r).toImageMsg());
      }
      cv::Mat meters(z16r.size(), CV_32FC1);
      cv::Mat code8(z16r.size(), CV_8UC1);
      for (int y = 0; y < z16r.rows; ++y) {
        const uint16_t *in = z16r.ptr<uint16_t>(y);
        float *out = meters.ptr<float>(y);
        uint8_t *c8 = code8.ptr<uint8_t>(y);
        for (int x = 0; x < z16r.cols; ++x) {
          out[x] = in[x] ? in[x] * scale : nan;
          c8[x] = code_lut[in[x]];
        }
      }
      if (cam_index < static_cast<int>(pub_depth_m_.size()) && pub_depth_m_[cam_index]) {
        pub_depth_m_[cam_index]->publish(*cv_bridge::CvImage(header, "32FC1", meters).toImageMsg());
      }
      {
        std::lock_guard<std::mutex> lock(img_mutex_);
        latest_images_[feed_name] = code8;
      }

      frames_received_[feed_name]++;
      auto now = std::chrono::steady_clock::now();
      double elapsed = std::chrono::duration<double>(now - fps_timers_[feed_name]).count();
      if (elapsed >= 60.0) {
        double fps_val = (elapsed > 0.0) ? (frames_received_[feed_name] / elapsed) : 0.0;
        RCLCPP_INFO(this->get_logger(), "[%s] %.1f fps, %.1f KB/frame, %lu incomplete frames dropped so far",
                    feed_name.c_str(), fps_val, rx.payload_size() / 1024.0,
                    static_cast<unsigned long>(rx.dropped()));
        logCaptureStats(feed_name, stats, 0);
        frames_received_[feed_name] = 0;
        fps_timers_[feed_name] = now;
      }
    }
    close(sock);
  }

  void telemetryReceiverLoop(const std::string &source, int port) {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return;

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);

    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    if (bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
      close(sock);
      return;
    }

    RCLCPP_INFO(this->get_logger(), "[Telemetry/%s] Listening on UDP %d", source.c_str(), port);

    char buffer[1024];
    while (running_ && rclcpp::ok()) {
      int n = recv(sock, buffer, sizeof(buffer) - 1, 0);
      if (n > 0) {
        buffer[n] = '\0';
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        latest_telemetry_[source] = std::string(buffer);
      }
    }
    close(sock);
  }

  void oakdTelemetryLoop(int port, const std::string &source = "OAK-D") {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return;

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);

    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    if (bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
      close(sock);
      return;
    }

    RCLCPP_INFO(this->get_logger(),
                "[Telemetry/%s] Listening on UDP %d (RTT calibration enabled)",
                source.c_str(), port);

    char buffer[1024];
    struct sockaddr_in sender_addr;
    socklen_t sender_len;
    bool have_sender = false;

    // Calibration state — drift-compensated clock offset
    double cal_offset_ms = 0.0;
    double last_cal_time_ms = 0.0;        // receiver steady_clock (ms) of last calibration
    double last_cal_offset_ms = 0.0;      // offset at that time
    double drift_rate_ppms = 0.0;         // ms of offset change per ms of receiver time
    auto last_cal_req = std::chrono::steady_clock::now();
    const auto cal_interval = std::chrono::seconds(30);

    // Helper: compute time-varying offset accounting for clock drift
    auto interpolated_offset = [&]() -> double {
      double t_now_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
      double dt = t_now_ms - last_cal_time_ms;
      return last_cal_offset_ms + drift_rate_ppms * dt;
    };

    while (running_ && rclcpp::ok()) {
      auto now = std::chrono::steady_clock::now();

      // ── Periodic RTT calibration ─────────────────────────────────────
      if (have_sender && (now - last_cal_req) >= cal_interval) {
        auto t1 = std::chrono::steady_clock::now();
        sendto(sock, "CAL_REQ", 7, 0,
               (struct sockaddr*)&sender_addr, sizeof(sender_addr));

        // Tight timeout for the response (200 ms)
        struct timeval cal_tv;
        cal_tv.tv_sec = 0;
        cal_tv.tv_usec = 200000;
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &cal_tv, sizeof(cal_tv));

        // Retry up to 5 times in case a telemetry packet arrives first
        for (int attempt = 0; attempt < 5; ++attempt) {
          struct sockaddr_in from;
          socklen_t from_len = sizeof(from);
          char resp[256];
          int n = recvfrom(sock, resp, sizeof(resp) - 1, 0,
                           (struct sockaddr*)&from, &from_len);
          if (n <= 0) break;  // timeout → give up

          resp[n] = '\0';

          // If telemetry arrived during the cal window, consume it normally
          std::string tag = "[" + source + "]";
          if (strncmp(resp, tag.c_str(), tag.size()) == 0) {
            processOakdTelemetry(resp, interpolated_offset(), source);
            continue;  // try recvfrom again for CAL_RES
          }

          double oakt = -1.0;
          if (sscanf(resp, "CAL_RES oakt=%lf", &oakt) == 1 && oakt >= 0.0) {
            auto t4 = std::chrono::steady_clock::now();
            double t1_ms = std::chrono::duration<double, std::milli>(
                               t1.time_since_epoch()).count();
            double t4_ms = std::chrono::duration<double, std::milli>(
                               t4.time_since_epoch()).count();
            // offset = receiver_steady_time - oakd_hw_time
            // Use midpoint of (T1, T4) to cancel out symmetric RTT
            cal_offset_ms = ((t1_ms + t4_ms) / 2.0) - oakt;

            // Update drift tracking — two-machine steady_clocks drift apart
            if (last_cal_time_ms > 0.0) {
              double dt = t4_ms - last_cal_time_ms;
              if (dt > 1.0) {
                drift_rate_ppms = (cal_offset_ms - last_cal_offset_ms) / dt;
              }
            }
            last_cal_offset_ms = cal_offset_ms;
            last_cal_time_ms = t4_ms;
            double rtt = t4_ms - t1_ms;
            RCLCPP_INFO(this->get_logger(),
                        "[%s] Calibration: RTT=%.3fms offset=%.1fms "
                        "drift=%.3fppms  t1=%.1f t4=%.1f oakt=%.1f",
                        source.c_str(), rtt, cal_offset_ms, drift_rate_ppms * 1000.0,
                        t1_ms, t4_ms, oakt);
            break;
          }
        }

        // Restore normal 1s timeout
        struct timeval long_tv;
        long_tv.tv_sec = 1;
        long_tv.tv_usec = 0;
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &long_tv, sizeof(long_tv));

        last_cal_req = now;
        continue;
      }

      // ── Normal telemetry receive ─────────────────────────────────────
      sender_len = sizeof(sender_addr);
      int n = recvfrom(sock, buffer, sizeof(buffer) - 1, 0,
                       (struct sockaddr*)&sender_addr, &sender_len);
      if (n > 0) {
        buffer[n] = '\0';

        // Skip stray CAL_RES (shouldn't happen outside request window)
        if (strncmp(buffer, "CAL_RES", 7) == 0) continue;

        // First packet from a new sender? Save address for calibration.
        if (!have_sender) {
          have_sender = true;
          // Trigger first calibration in ~5 seconds
          last_cal_req = std::chrono::steady_clock::now() - cal_interval
                       + std::chrono::seconds(5);
          char ip_str[INET_ADDRSTRLEN];
          inet_ntop(AF_INET, &sender_addr.sin_addr, ip_str, sizeof(ip_str));
          RCLCPP_INFO(this->get_logger(),
                      "[%s] Sender identified: %s:%d",
                      source.c_str(), ip_str, ntohs(sender_addr.sin_port));
        }

        processOakdTelemetry(buffer, interpolated_offset(), source);
      }
    }
    close(sock);
  }

  void processOakdTelemetry(const char *buffer, double cal_offset_ms, const std::string &source = "OAK-D") {
    if (!buffer || !*buffer) return;

    std::lock_guard<std::mutex> lock(telemetry_mutex_);

    // Parse TW:<sender_host_ms> from the telemetry string (sender's steady_clock)
    double tw_ts = -1.0;
    const char *tw_pos = strstr(buffer, "TW:");
    if (tw_pos) {
      tw_ts = std::atof(tw_pos + 3);
    }

    if (tw_ts >= 0.0 && cal_offset_ms >= 0.0) {
      // Compute one-way latency using RTT-calibrated clock offset
      double receiver_now_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
      double raw_latency = receiver_now_ms - (tw_ts + cal_offset_ms);
      // Use absolute value: for sub-ms latencies the sign is just calibration
      // noise (clock drift + RTT asymmetry), so clamping to 0 is misleading.
      int lat_int = static_cast<int>(std::round(std::abs(raw_latency)));
      last_oakd_latency_str_[source] = " | Latency: " + std::to_string(lat_int) + " ms";

      // Debug: print raw values whenever latency would clamp
      if (raw_latency <= 1.0) {
        int display_lat = std::max(1, static_cast<int>(std::round(std::abs(raw_latency))));
        RCLCPP_INFO(this->get_logger(),
          "LatDBG tw_ts=%.1f recv=%.1f cal_off=%.1f sum=%.1f raw=%.3f lat=%d",
          tw_ts, receiver_now_ms, cal_offset_ms,
          tw_ts + cal_offset_ms, raw_latency, display_lat);
      }

      latest_telemetry_[source] = std::string(buffer) + last_oakd_latency_str_[source];
    } else {
      // System info or uncalibrated: show the message + last known latency (if any)
      std::string enriched = buffer;
      if (!last_oakd_latency_str_[source].empty()) {
        enriched += last_oakd_latency_str_[source];
      }
      if (tw_ts < 0.0) {
        RCLCPP_DEBUG(this->get_logger(),
          "LatDBG no TW: field in: %s", buffer);
      }
      latest_telemetry_[source] = enriched;
    }
  }

  // D435 head feed: header.stamp = sender capture time (RTP timestamp, same
  // scheme as the D405 streamLoop), published bgr8 on head_camera/image_raw
  // (frame_id d435_camera, as /d435/camera_info) and shown on the dashboard.
  void headRtpLoop(const std::string &feed_name, const std::string &pipeline) {
    auto pub = this->create_publisher<sensor_msgs::msg::Image>("head_camera/image_raw", 10);
    CaptureStats stats;
    while (running_ && rclcpp::ok()) {
      ffw_stream::RtpCaptureStream cap;
      std::string err;
      if (!cap.open(pipeline, &err)) {
        RCLCPP_WARN(this->get_logger(), "[%s] Failed to open UDP stream (%s), retrying in 2s...",
                    feed_name.c_str(), err.c_str());
        std::this_thread::sleep_for(std::chrono::seconds(2));
        continue;
      }
      RCLCPP_INFO(this->get_logger(), "[%s] Successfully connected (capture-time stamps)", feed_name.c_str());

      cv::Mat frame;
      std_msgs::msg::Header header;
      header.frame_id = "d435_camera";
      while (running_ && rclcpp::ok()) {
        uint64_t capture_ns = 0;
        if (!cap.pull(frame, capture_ns, 100) || frame.empty()) {
          if (cap.failed(&err)) {
            RCLCPP_WARN(this->get_logger(), "[%s] pipeline stopped (%s), reopening", feed_name.c_str(), err.c_str());
            break;
          }
          continue;
        }
        header.stamp = stampFrame(feed_name, stats, capture_ns);
        if (pub->get_subscription_count() > 0) {
          pub->publish(*cv_bridge::CvImage(header, "bgr8", frame).toImageMsg());
        }
        {
          std::lock_guard<std::mutex> lock(img_mutex_);
          latest_images_[feed_name] = frame.clone();
          last_frame_time_[feed_name] = std::chrono::steady_clock::now();
        }
        frames_received_[feed_name]++;
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(now - fps_timers_[feed_name]).count() >= 60.0) {
          logCaptureStats(feed_name, stats, cap.rejected());
          frames_received_[feed_name] = 0;
          fps_timers_[feed_name] = now;
        }
      }
    }
  }

  void zedStreamLoop(int port) {
    std::string feed_name;
    std::string pipeline;
    // D435 (realsense_udp_streamer) sends capture time as the RTP timestamp;
    // those feeds are read through RtpCaptureStream and published stamped.
    bool rtp_stamped = false;

    if (rgb_source_ == "oakd_lite" || rgb_source_ == "oakd_lite_720p" || rgb_source_ == "oakd_lite_720p_hw" ||
        rgb_source_ == "oakd_lite_720p_mjpeg") {
      // The 1080p HW fallback (when it is running) is always received on 9100.
      // In 720p mode this feed just idles while the display prefers OAK-D-720p.
      feed_name = "OAK-D";
      if (oakd_codec_ == "h264") {
        // H264-Baseline receiver:
        //   - latency=0 on jitter buffer: no deliberate buffering, display ASAP
        //   - h264parse: reframes the Baseline bitstream for avdec_h264
        //   - avdec_h264 max-threads=1: single-thread decode avoids thread-sync overhead
        //   - queue leaky=downstream: if decode is slow, drop old frames not new ones
        pipeline = "udpsrc port=" + std::to_string(port) +
          " buffer-size=2147483647 "
          "caps=\"application/x-rtp,media=video,clock-rate=90000,encoding-name=H264\" ! "
          "rtpjitterbuffer latency=20 ! rtph264depay ! decodebin ! videoconvert ! "
          "queue max-size-buffers=1 leaky=downstream ! "
          "appsink drop=true sync=false async=false max-buffers=1";
        RCLCPP_INFO(this->get_logger(), "[OAK-D] Using H264-Baseline receiver pipeline");
      } else {
        // MJPEG fallback (original)
        // caps match: gst-launch-1.0 udpsrc port=9100 caps="application/x-rtp, media=video, encoding-name=JPEG, payload=26"
        pipeline = "udpsrc port=" + std::to_string(port) +
          " caps=\"application/x-rtp, media=video, encoding-name=JPEG, payload=26\" ! "
          "rtpjpegdepay ! jpegdec ! videoconvert ! "
          "queue max-size-buffers=1 leaky=downstream ! "
          "appsink drop=true sync=false max-buffers=1";
        RCLCPP_INFO(this->get_logger(), "[OAK-D] Using MJPEG receiver pipeline (fallback)");
      }
    } else if (rgb_source_ != "zedm" && d435_codec_ == "mjpeg") {
      // D435 from realsense_udp_streamer --d435-codec mjpeg (default)
      feed_name = "D435";
      rtp_stamped = true;
      pipeline = "udpsrc port=" + std::to_string(port) +
        " buffer-size=2147483647 "
        "caps=\"application/x-rtp, media=video, encoding-name=JPEG, payload=26\" ! "
        "rtpjpegdepay name=dep ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! "
        "queue max-size-buffers=1 leaky=downstream ! "
        "appsink name=sink drop=true sync=false async=false max-buffers=1";
    } else if (rgb_source_ != "zedm") {
      // D435 from realsense_udp_streamer --d435-codec h264
      feed_name = "D435";
      rtp_stamped = true;
      pipeline = "udpsrc port=" + std::to_string(port) +
        " buffer-size=2147483647 caps=\"application/x-rtp,media=video,clock-rate=90000,encoding-name=H264\" ! "
        "rtpjitterbuffer latency=50 ! rtph264depay name=dep ! decodebin ! videoconvert ! "
        "video/x-raw,format=BGR ! appsink name=sink drop=true sync=false max-buffers=1";
    } else {
      // ZED / D435 stream H264-over-RTP
      feed_name = "ZED";
      pipeline = "udpsrc port=" + std::to_string(port) +
        " buffer-size=2147483647 caps=\"application/x-rtp,media=video,clock-rate=90000,encoding-name=H264\" ! "
        "rtpjitterbuffer latency=50 ! rtph264depay ! decodebin ! videoconvert ! "
        "appsink drop=true sync=false";
    }
    RCLCPP_INFO(this->get_logger(), "[%s] Starting receiver on %s", feed_name.c_str(), pipeline.c_str());

    if (rtp_stamped) {
      headRtpLoop(feed_name, pipeline);
      return;
    }

    while (running_ && rclcpp::ok()) {
      cv::VideoCapture cap(pipeline, cv::CAP_GSTREAMER);
      if (!cap.isOpened()) {
        RCLCPP_WARN(this->get_logger(), "[%s] Failed to open UDP stream, retrying in 2s...", feed_name.c_str());
        std::this_thread::sleep_for(std::chrono::seconds(2));
        continue;
      }

      RCLCPP_INFO(this->get_logger(), "[%s] Successfully connected", feed_name.c_str());

      cv::Mat frame;

      while (running_ && rclcpp::ok()) {
        if (!cap.read(frame) || frame.empty()) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }

        {
          std::lock_guard<std::mutex> lock(img_mutex_);
          latest_images_[feed_name] = frame.clone();
          last_frame_time_[feed_name] = std::chrono::steady_clock::now();
        }

        frames_received_[feed_name]++;
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - fps_timers_[feed_name]).count();
        if (elapsed >= 60.0) {
          frames_received_[feed_name] = 0;
          fps_timers_[feed_name] = now;
        }
      }
    }
  }

  void oakd720pStreamLoop(int port) {
    std::string feed_name = "OAK-D-720p";
    std::string pipeline;
    if (oakd_codec_ == "mjpeg") {
      // MJPEG zero-latency: intra-only → no GOP/reorder delay, instant decode.
      // buffer-size=2147483647 is MANDATORY here: 720p30 q90 frames are 50-150 KB
      // → 40-110 RTP packets each; the default ~208 KB socket buffer risks dropping
      // a datagram mid-frame (corrupting the whole JPEG).
      pipeline = "udpsrc port=" + std::to_string(port) +
        " buffer-size=2147483647 "
        "caps=\"application/x-rtp, media=video, encoding-name=JPEG, payload=26\" ! "
        "rtpjpegdepay ! jpegdec ! videoconvert ! "
        "queue max-size-buffers=1 leaky=downstream ! "
        "appsink drop=true sync=false async=false max-buffers=1";
      RCLCPP_INFO(this->get_logger(), "[%s] Using MJPEG receiver pipeline (no jitter buffer)", feed_name.c_str());
    } else {
      // Same low-latency H264 receiver as the fallback OAK-D feed:
      //   - latency=10 on jitter buffer, decode ASAP
      //   - queue leaky=downstream: if decode is slow, drop old frames not new ones
      pipeline = "udpsrc port=" + std::to_string(port) +
        " buffer-size=2147483647 "
        "caps=\"application/x-rtp,media=video,clock-rate=90000,encoding-name=H264\" ! "
        "rtpjitterbuffer latency=10 ! rtph264depay ! decodebin ! videoconvert ! "
        "queue max-size-buffers=1 leaky=downstream ! "
        "appsink drop=true sync=false async=false max-buffers=1";
    }
    RCLCPP_INFO(this->get_logger(), "[%s] Starting receiver on %s", feed_name.c_str(), pipeline.c_str());

    while (running_ && rclcpp::ok()) {
      cv::VideoCapture cap(pipeline, cv::CAP_GSTREAMER);
      if (!cap.isOpened()) {
        RCLCPP_WARN(this->get_logger(), "[%s] Failed to open UDP stream, retrying in 2s...", feed_name.c_str());
        std::this_thread::sleep_for(std::chrono::seconds(2));
        continue;
      }

      RCLCPP_INFO(this->get_logger(), "[%s] Successfully connected", feed_name.c_str());

      cv::Mat frame;

      while (running_ && rclcpp::ok()) {
        if (!cap.read(frame) || frame.empty()) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }

        {
          std::lock_guard<std::mutex> lock(img_mutex_);
          latest_images_[feed_name] = frame.clone();
          last_frame_time_[feed_name] = std::chrono::steady_clock::now();
        }

        frames_received_[feed_name]++;
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - fps_timers_[feed_name]).count();
        if (elapsed >= 60.0) {
          frames_received_[feed_name] = 0;
          fps_timers_[feed_name] = now;
        }
      }
    }
  }

  void drawTelemetryOverlay(cv::Mat& dashboard) {
    std::string text;
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      if (latest_telemetry_.empty()) return;
      // Concatenate all telemetry lines
      for (const auto& [src, msg] : latest_telemetry_) {
        if (!msg.empty()) {
          if (!text.empty()) text += "  |  ";
          text += msg;
        }
      }
    }
    if (text.empty()) return;

    int font = cv::FONT_HERSHEY_SIMPLEX;
    double scale = 0.8;
    int thickness = 2;
    int baseline = 0;
    cv::Size text_size = cv::getTextSize(text, font, scale, thickness, &baseline);

    int padding = 10;
    cv::Rect bg_rect(0, 0, dashboard.cols, text_size.height + padding * 2);

    cv::Mat overlay;
    dashboard.copyTo(overlay);
    cv::rectangle(overlay, bg_rect, cv::Scalar(0, 0, 0), cv::FILLED);
    cv::addWeighted(overlay, 0.6, dashboard, 0.4, 0, dashboard);

    cv::putText(dashboard, text, cv::Point(padding, text_size.height + padding), font, scale, cv::Scalar(0, 255, 255), thickness);
  }

  void displayLoop() {
    std::string window_name = "Multi-Camera UDP Dashboard";
    cv::namedWindow(window_name, cv::WINDOW_AUTOSIZE);
    RCLCPP_INFO(this->get_logger(), "[GUI] Opened window '%s'", window_name.c_str());

    while (running_ && rclcpp::ok()) {
      std::vector<cv::Mat> camera_grids;
      std::vector<cv::Mat> cam_rgb(num_cameras_), cam_depth(num_cameras_);

      for (int i = 0; i < num_cameras_; ++i) {
        cv::Mat depth, ir;
        {
          std::lock_guard<std::mutex> lock(img_mutex_);
          std::string depth_key = "Cam" + std::to_string(i) + "_Depth";
          std::string ir_key = "Cam" + std::to_string(i) + "_IR";

          if (latest_images_.count(depth_key)) depth = latest_images_[depth_key].clone();
          if (latest_images_.count(ir_key)) ir = latest_images_[ir_key].clone();
        }

        if (!depth.empty() && depth.channels() == 1) {
          static cv::Mat custom_lut;
          if (custom_lut.empty()) {
            custom_lut = cv::Mat(256, 1, CV_8UC3);
            custom_lut.at<cv::Vec3b>(0, 0) = cv::Vec3b(0, 0, 0);
            for (int i = 1; i <= 255; ++i) {
              // Colour by decoded meters / max (the code itself is nonlinear).
              float x = depth_decode_lut_[i] / depth_max_m_;
              if (depth_decode_lut_[i] <= 0.0f) { custom_lut.at<cv::Vec3b>(i, 0) = cv::Vec3b(0, 0, 0); continue; }
              if (x < 0.08f) { custom_lut.at<cv::Vec3b>(i, 0) = cv::Vec3b(0, 0, 0); continue; }
              float base_b = 255.0f - (127.0f * x);
              float base_g = 255.0f * (1.0f - x);
              float base_r = 0.0f;
              float diff = x - 0.115f;
              float c = 1.0f - std::pow(diff / 0.02f, 4.0f);
              if (c < 0.0f) c = 0.0f;
              float b = base_b * (1.0f - c) + 0.0f * c;
              float g = base_g * (1.0f - c) + 0.0f * c;
              float r = base_r * (1.0f - c) + 255.0f * c;
              custom_lut.at<cv::Vec3b>(i, 0) = cv::Vec3b(b, g, r);
            }
          }
          cv::applyColorMap(depth, depth, custom_lut);
        }

        // Both D405s are always RGB now — skip grayscale processing.
        bool cam_is_rgb = true;
        if (cam_is_rgb) {
          // Already BGR from streamLoop, display as-is
        } else if (!ir.empty() && ir.channels() == 1) {
          ir.convertTo(ir, -1, 1.5, 30);
          cv::cvtColor(ir, ir, cv::COLOR_GRAY2BGR);
        }

        int w = 270, h = 480;
        if (!depth.empty()) { w = depth.cols; h = depth.rows; }
        else if (!ir.empty()) { w = ir.cols; h = ir.rows; }

        cv::Mat blank = cv::Mat::zeros(h, w, CV_8UC3);
        if (depth.empty()) depth = blank.clone();
        if (ir.empty()) ir = blank.clone();
        // RTP/JPEG (RFC 2435) carries dimensions in 8-px units, so the MJPEG
        // RGB arrives 270 -> 272 px while Z16 depth stays exact; match the
        // depth tile to the RGB tile (display only) so vconcat can't abort.
        if (depth.size() != ir.size()) {
          cv::resize(depth, depth, ir.size(), 0, 0, cv::INTER_NEAREST);
        }

        std::string second_label = cam_is_rgb ? "RGB" : "IR";
        cv::putText(depth, "Cam " + std::to_string(i) + " Depth", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 255), 2);
        cv::putText(ir, "Cam " + std::to_string(i) + " " + second_label, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(255, 255, 255), 2);

        cam_rgb[i] = ir;
        cam_depth[i] = depth;

        cv::Mat cam_grid;
        cv::vconcat(ir, depth, cam_grid);
        camera_grids.push_back(cam_grid);
      }

      // Head feed: the first LIVE one (frame < 1 s old) in preference order,
      // else the most recently seen -- so swapping the robot's head camera
      // (OAK-D 9110 <-> D435 9100) switches the dashboard without a restart.
      cv::Mat zed_frame;
      std::string head_name;
      {
        std::lock_guard<std::mutex> lock(img_mutex_);
        const auto now = std::chrono::steady_clock::now();
        std::chrono::steady_clock::time_point newest{};
        for (const char *name : {"OAK-D-720p", "D435", "D435/ZED", "OAK-D", "ZED"}) {
          auto it = last_frame_time_.find(name);
          if (it == last_frame_time_.end()) continue;
          if (now - it->second < std::chrono::seconds(1)) { head_name = name; break; }
          if (it->second > newest) { newest = it->second; head_name = name; }
        }
        if (!head_name.empty()) zed_frame = latest_images_[head_name].clone();
      }

      cv::Mat dashboard;
      if (side_focus_ && num_cameras_ >= 2) {
        // Cam0 = left, Cam1 = right: depths on the outside, RGBs in the middle.
        // Depth tiles are dropped when the sender has depth disabled.
        std::vector<cv::Mat> tiles;
        if (!dual_rgb_no_depth_) tiles.push_back(cam_depth[0]);
        tiles.push_back(cam_rgb[0]);
        tiles.push_back(cam_rgb[1]);
        if (!dual_rgb_no_depth_) tiles.push_back(cam_depth[1]);
        // Tiles can differ in size before both cameras are live: match heights.
        for (auto &t : tiles) {
          if (t.rows != tiles[0].rows) {
            cv::resize(t, t, cv::Size(std::round((double)t.cols * tiles[0].rows / t.rows), tiles[0].rows));
          }
        }
        cv::Mat row;
        cv::hconcat(tiles, row);
        double scale = std::min((double)side_focus_max_width_ / row.cols,
                                (double)side_focus_max_height_ / row.rows);
        cv::resize(row, dashboard, cv::Size(), scale, scale,
                   scale > 1.0 ? cv::INTER_LINEAR : cv::INTER_AREA);
      } else if (!camera_grids.empty()) {
        cv::Mat final_grid = camera_grids[0];
        for (size_t i = 1; i < camera_grids.size(); ++i) {
          cv::hconcat(final_grid, camera_grids[i], final_grid);
        }

        if (!zed_frame.empty()) {
          double scale = (double)zed_frame.rows / final_grid.rows;
          int new_width = std::round(final_grid.cols * scale);
          cv::Mat final_grid_scaled;
          cv::resize(final_grid, final_grid_scaled, cv::Size(new_width, zed_frame.rows));
          cv::putText(zed_frame, "Head: " + head_name, cv::Point(10, 40), cv::FONT_HERSHEY_SIMPLEX, 1.2, cv::Scalar(0, 255, 0), 3);
          cv::hconcat(zed_frame, final_grid_scaled, dashboard);
        } else {
          dashboard = final_grid;
        }
      } else if (!zed_frame.empty()) {
        dashboard = zed_frame;
        cv::putText(dashboard, "Head: " + head_name, cv::Point(10, 40), cv::FONT_HERSHEY_SIMPLEX, 1.2, cv::Scalar(0, 255, 0), 3);
      }

      if (dashboard.empty()) {
        dashboard = cv::Mat::zeros(720, 1280, CV_8UC3);
        cv::putText(dashboard, "Waiting for UDP streams...", cv::Point(60, 120),
                    cv::FONT_HERSHEY_SIMPLEX, 1.6, cv::Scalar(255, 255, 255), 3);
        cv::putText(dashboard, "Open the sender first, then this window will fill automatically.",
                    cv::Point(60, 180), cv::FONT_HERSHEY_SIMPLEX, 0.9,
                    cv::Scalar(180, 180, 180), 2);
        static bool logged_placeholder = false;
        if (!logged_placeholder) {
          RCLCPP_INFO(this->get_logger(), "[GUI] Showing placeholder dashboard until streams arrive");
          logged_placeholder = true;
        }
      }

      cv::resize(dashboard, dashboard, cv::Size(), 1.0, 1.0);
      drawTelemetryOverlay(dashboard);
      static int imshow_counter = 0;
      if (++imshow_counter == 1) {
        RCLCPP_INFO(this->get_logger(), "[GUI] Calling imshow for the first time");
      }
      cv::imshow(window_name, dashboard);

      int key = cv::waitKey(15);
      if (key == 27 || key == 'q') {
        rclcpp::shutdown();
      } else if (key == 'f') {
        side_focus_ = !side_focus_;
        RCLCPP_INFO(this->get_logger(), "[GUI] side_focus %s", side_focus_ ? "ON" : "OFF");
      }
    }
  }

  int num_cameras_;
  bool dual_rgb_no_depth_ = false;
  bool disable_left_d405_ = false;
  std::string rgb_source_;
  std::string oakd_codec_;
  std::string rs_codec_;
  std::string d435_codec_;
  bool side_focus_ = false;
  int side_focus_max_width_ = 1900;
  int side_focus_max_height_ = 1000;

  std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> pub_depth_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> pub_depth_m_;
  std::vector<float> depth_decode_lut_ = std::vector<float>(256, 0.0f);
  ffw_stream::depth_curve::Curve depth_curve_;
  std::string depth_codec_ = "zstd";
  float depth_max_m_ = 1.0f;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> pub_ir_;

  std::mutex img_mutex_;
  std::map<std::string, cv::Mat> latest_images_;
  std::map<std::string, std::chrono::steady_clock::time_point> last_frame_time_;
  std::map<std::string, int> frames_received_;
  std::map<std::string, std::chrono::steady_clock::time_point> fps_timers_;

  std::mutex telemetry_mutex_;
  std::map<std::string, std::string> latest_telemetry_;
  std::map<std::string, std::string> last_oakd_latency_str_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr apriltag_telemetry_sub_;

  std::vector<std::thread> threads_;
  std::thread display_thread_;
  std::atomic<bool> running_{true};
};

// Qt5 (OpenCV highgui) names the X11 platform plugin "xcb"; "x11" (exported in
// ~/.bashrc for Chrome) makes Qt abort. Also fall back to xcb when "wayland" is
// requested but there is no Wayland session. Must run before the first window.
static void fixQtPlatformEnv() {
  const char *qpa = std::getenv("QT_QPA_PLATFORM");
  if (!qpa) return;
  const char *wl = std::getenv("WAYLAND_DISPLAY");
  bool no_wayland = !wl || !*wl;
  if (std::strcmp(qpa, "x11") == 0 ||
      (std::strncmp(qpa, "wayland", 7) == 0 && no_wayland && std::getenv("DISPLAY"))) {
    setenv("QT_QPA_PLATFORM", "xcb", 1);
  }
}

int main(int argc, char **argv) {
  fixQtPlatformEnv();
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RealsenseUDPReceiver>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
