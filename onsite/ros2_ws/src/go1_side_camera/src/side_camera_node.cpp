// go1_side_camera: publishes one eye of a stock Unitree Go1 side camera as
// sensor_msgs/CompressedImage (jpeg). One capture thread; JPEG is encoded directly
// with OpenCV (no cv_bridge: it would pull another OpenCV next to the SDK's 4.1.1).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

#include "go1_side_camera/frame_source.hpp"
#include "go1_side_camera/frame_utils.hpp"

using namespace std::chrono_literals;
using go1_side_camera::GrabResult;
using SteadyClock = std::chrono::steady_clock;

namespace
{
double seconds(SteadyClock::duration d) {return std::chrono::duration<double>(d).count();}
}  // namespace

class SideCameraNode : public rclcpp::Node
{
public:
  SideCameraNode()
  : Node("side_camera_node")
  {
    camera_name_ = declare_parameter<std::string>("camera_name", "camera_left");
    frame_id_ = declare_parameter<std::string>("frame_id", "");
    if (frame_id_.empty()) {frame_id_ = camera_name_;}
    source_ = declare_parameter<std::string>("source", go1_side_camera::sdkAvailable() ? "sdk" : "test_pattern");

    // SDK source
    sdk_.device_node = declare_parameter<int>("device_node", 0);
    sdk_.config_file = declare_parameter<std::string>("config_file", "");
    sdk_.frame_width = declare_parameter<int>("frame_width", 1856);
    sdk_.frame_height = declare_parameter<int>("frame_height", 800);
    sdk_.fps = declare_parameter<int>("fps", 30);
    const std::string eye = declare_parameter<std::string>("eye", "left");
    sdk_.swap_eyes = declare_parameter<bool>("swap_eyes", false);
    sdk_.use_rectified = declare_parameter<bool>("use_rectified", false);
    sdk_.rect_width = declare_parameter<int>("rect_width", 0);
    sdk_.rect_height = declare_parameter<int>("rect_height", 0);
    sdk_.auto_flip_rect = declare_parameter<bool>("auto_flip_rect", true);
    sdk_.sdk_log_level = declare_parameter<int>("sdk_log_level", 1);
    sdk_.preflight_fork = declare_parameter<bool>("preflight_fork", true);
    if (!go1_side_camera::parseEye(eye, sdk_.eye)) {
      RCLCPP_WARN(get_logger(), "eye='%s' is not left|right|stereo, using left", eye.c_str());
      sdk_.eye = go1_side_camera::Eye::kLeft;
    }

    // Output
    publish_rate_ = declare_parameter<double>("publish_rate", 15.0);
    jpeg_quality_ = std::min(100, std::max(1, static_cast<int>(declare_parameter<int>("jpeg_quality", 80))));
    xf_.scale = declare_parameter<double>("scale", 1.0);
    xf_.rotate_deg = declare_parameter<int>("rotate", 0);
    const std::string flip = declare_parameter<std::string>("flip", "none");
    const int qos_depth = std::max<int>(1, declare_parameter<int>("qos_depth", 2));
    publish_camera_info_ = declare_parameter<bool>("publish_camera_info", false);
    hfov_deg_ = declare_parameter<double>("hfov_deg", 90.0);

    // Time stamps
    const std::string stamp = declare_parameter<std::string>("stamp_source", "auto");
    max_skew_ns_ = static_cast<int64_t>(declare_parameter<double>("max_stamp_skew", 0.5) * 1e9);
    if (!go1_side_camera::parseStampSource(stamp, stamp_mode_)) {
      RCLCPP_WARN(get_logger(), "stamp_source='%s' is not auto|sdk|ros, using auto", stamp.c_str());
      stamp_mode_ = go1_side_camera::StampSource::kAuto;
    }

    // Reconnect behaviour
    retry_min_ = declare_parameter<double>("retry_min_s", 1.0);
    retry_max_ = declare_parameter<double>("retry_max_s", 10.0);
    frame_timeout_ = declare_parameter<double>("frame_timeout_s", 3.0);

    // Test pattern
    tp_.width = declare_parameter<int>("test_width", 928);
    tp_.height = declare_parameter<int>("test_height", 800);
    tp_.fps = declare_parameter<double>("test_fps", 30.0);
    tp_.marker_id = declare_parameter<int>("test_marker_id", 7);
    tp_.label = camera_name_;

    if (xf_.scale <= 0.0 || xf_.scale > 1.0) {
      RCLCPP_WARN(get_logger(), "scale=%.3f out of (0,1], using 1.0", xf_.scale);
      xf_.scale = 1.0;
    }
    if (xf_.rotate_deg != 0 && xf_.rotate_deg != 90 && xf_.rotate_deg != 180 && xf_.rotate_deg != 270) {
      RCLCPP_WARN(get_logger(), "rotate=%d is not 0|90|180|270, using 0", xf_.rotate_deg);
      xf_.rotate_deg = 0;
    }
    xf_.flip = (flip == "horizontal") ? 1 : (flip == "vertical") ? 2 : (flip == "both") ? 3 : 0;
    if (flip != "none" && xf_.flip == 0) {
      RCLCPP_WARN(get_logger(), "flip='%s' is not none|horizontal|vertical|both, using none", flip.c_str());
    }

    if (source_ == "sdk") {
      src_ = go1_side_camera::makeSdkSource(sdk_);
      if (!src_) {
        RCLCPP_FATAL(
          get_logger(),
          "source:=sdk, but this binary was built WITHOUT the Unitree SDK (-DWITH_UNITREE_SDK=OFF). "
          "Rebuild with the SDK or use source:=test_pattern.");
        throw std::runtime_error("built without SDK");
      }
    } else if (source_ == "test_pattern") {
      src_ = go1_side_camera::makeTestPatternSource(tp_);
    } else {
      RCLCPP_FATAL(get_logger(), "source='%s' is not sdk|test_pattern", source_.c_str());
      throw std::runtime_error("bad source");
    }

    const std::string topic = "/" + camera_name_ + "/image_raw/compressed";
    pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      topic, rclcpp::SensorDataQoS().keep_last(qos_depth));
    if (publish_camera_info_) {
      pub_info_ = create_publisher<sensor_msgs::msg::CameraInfo>(
        "/" + camera_name_ + "/camera_info", rclcpp::SensorDataQoS().keep_last(qos_depth));
    }
    RCLCPP_INFO(
      get_logger(), "publishing %s (frame_id=%s) q=%d rate=%.1f Hz scale=%.2f rotate=%d flip=%s; source: %s",
      topic.c_str(), frame_id_.c_str(), jpeg_quality_, publish_rate_, xf_.scale, xf_.rotate_deg,
      flip.c_str(), src_->describe().c_str());

    running_ = true;
    thread_ = std::thread(&SideCameraNode::captureLoop, this);
  }

  ~SideCameraNode() override
  {
    running_ = false;
    if (thread_.joinable()) {thread_.join();}
    if (src_) {src_->close();}
  }

private:
  bool sleepInterruptible(double sec)
  {
    const auto end = SteadyClock::now() + std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(sec));
    while (running_ && rclcpp::ok() && SteadyClock::now() < end) {
      std::this_thread::sleep_for(50ms);
    }
    return running_ && rclcpp::ok();
  }

  void logOpenFailure(const std::string & err, double next_try)
  {
    if (source_ != "sdk") {
      RCLCPP_ERROR(get_logger(), "cannot start source: %s", err.c_str());
      return;
    }
    RCLCPP_ERROR(
      get_logger(),
      "Cannot open Unitree camera (device_node=%d, config='%s'): %s. Likely causes: "
      "(1) the stock Unitree processes hold the camera (point_cloud_node, mqttControlNode, "
      "live_human_pose, rosnode...): check `sudo fuser -v /dev/video*` and stop them; "
      "(2) wrong device_node on this Nano (run probe_camera); "
      "(3) the container has no access to /dev/video* (use --privileged -v /dev:/dev); "
      "(4) OpenCV in this process is not 4.1.1 (ABI mismatch). Retrying in %.0f s.",
      sdk_.device_node, sdk_.config_file.c_str(), err.c_str(), next_try);
  }

  void captureLoop()
  {
    double backoff = std::max(0.1, retry_min_);
    while (running_ && rclcpp::ok()) {
      std::string err;
      if (!src_->open(err)) {
        logOpenFailure(err, backoff);
        if (!sleepInterruptible(backoff)) {break;}
        backoff = std::min(std::max(0.1, retry_max_), backoff * 2.0);
        continue;
      }
      backoff = std::max(0.1, retry_min_);
      RCLCPP_INFO(get_logger(), "source opened: %s", src_->describe().c_str());
      runOpened();
      src_->close();
      if (running_ && rclcpp::ok()) {
        RCLCPP_WARN(get_logger(), "source lost, reopening in %.1f s", backoff);
        if (!sleepInterruptible(backoff)) {break;}
      }
    }
  }

  void runOpened()
  {
    const double period = publish_rate_ > 0.0 ? 1.0 / publish_rate_ : 0.0;
    const auto period_d = std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(period));
    const auto tol = std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(0.15 * period));
    auto next_due = SteadyClock::now();
    auto last_frame = SteadyClock::now();
    auto stats_t0 = SteadyClock::now();
    uint64_t n_pub = 0, n_grab = 0;
    double enc_ms = 0.0, size_kb = 0.0;
    bool skew_warned = false;

    cv::Mat frame;
    while (running_ && rclcpp::ok()) {
      int64_t sdk_us = 0;
      const GrabResult gr = src_->grab(frame, sdk_us);
      const auto now = SteadyClock::now();
      if (gr == GrabResult::kLost) {
        RCLCPP_ERROR(get_logger(), "camera reports closed / lost");
        return;
      }
      if (gr == GrabResult::kNoFrame) {
        if (seconds(now - last_frame) > frame_timeout_) {
          RCLCPP_ERROR(
            get_logger(), "no frames for %.1f s (camera stalled or taken by another process)",
            frame_timeout_);
          return;
        }
        continue;
      }
      last_frame = now;
      ++n_grab;

      // Rate limit: drop frames that come earlier than the publish period.
      if (period > 0.0) {
        if (now < next_due - tol) {continue;}
        next_due += period_d;
        if (next_due < now) {next_due = now;}
      }

      bool fell_back = false;
      const int64_t now_ns = this->get_clock()->now().nanoseconds();
      const int64_t stamp_ns =
        go1_side_camera::chooseStampNs(sdk_us, now_ns, stamp_mode_, max_skew_ns_, fell_back);
      if (fell_back && !skew_warned) {
        skew_warned = true;
        RCLCPP_WARN(
          get_logger(),
          "SDK time stamp differs from the system clock by %.2f s (> max_stamp_skew) or is missing; "
          "using system time. Check that the Nano clocks are synchronised (chrony/ntp).",
          sdk_us > 0 ? (sdk_us * 1e-3 - now_ns * 1e-6) * 1e-3 : 0.0);
      }

      const cv::Mat & img = go1_side_camera::applyTransform(frame, xf_, tmp_a_, tmp_b_);

      auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
      const auto t0 = SteadyClock::now();
      if (!go1_side_camera::encodeJpeg(img, jpeg_quality_, msg->data)) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "JPEG encoding failed");
        continue;
      }
      enc_ms += seconds(SteadyClock::now() - t0) * 1e3;
      size_kb += msg->data.size() / 1024.0;
      msg->header.stamp = rclcpp::Time(stamp_ns, RCL_SYSTEM_TIME);
      msg->header.frame_id = frame_id_;
      msg->format = "jpeg";
      pub_->publish(std::move(msg));
      ++n_pub;

      if (pub_info_) {
        publishCameraInfo(img.cols, img.rows, rclcpp::Time(stamp_ns, RCL_SYSTEM_TIME));
      }

      const double dt = seconds(SteadyClock::now() - stats_t0);
      if (dt >= 5.0) {
        RCLCPP_INFO(
          get_logger(), "%s: published %.1f Hz (grabbed %.1f Hz), %dx%d, jpeg %.0f KB, encode %.1f ms",
          camera_name_.c_str(), n_pub / dt, n_grab / dt, img.cols, img.rows,
          n_pub ? size_kb / n_pub : 0.0, n_pub ? enc_ms / n_pub : 0.0);
        stats_t0 = SteadyClock::now();
        n_pub = n_grab = 0;
        enc_ms = size_kb = 0.0;
      }
    }
  }

  // Approximate pinhole model from the horizontal FOV (SDK default 90 deg). Only meaningful
  // for the rectified (perspective) output; real calibration is NOT read from the SDK.
  void publishCameraInfo(int w, int h, const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::CameraInfo ci;
    ci.header.stamp = stamp;
    ci.header.frame_id = frame_id_;
    ci.width = static_cast<uint32_t>(w);
    ci.height = static_cast<uint32_t>(h);
    ci.distortion_model = "plumb_bob";
    ci.d = {0.0, 0.0, 0.0, 0.0, 0.0};
    const double fx = (w / 2.0) / std::tan(hfov_deg_ * M_PI / 360.0);
    ci.k = {fx, 0.0, w / 2.0, 0.0, fx, h / 2.0, 0.0, 0.0, 1.0};
    ci.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    ci.p = {fx, 0.0, w / 2.0, 0.0, 0.0, fx, h / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    pub_info_->publish(ci);
  }

  std::string camera_name_, frame_id_, source_;
  go1_side_camera::SdkConfig sdk_;
  go1_side_camera::TestPatternConfig tp_;
  go1_side_camera::OutputTransform xf_;
  go1_side_camera::StampSource stamp_mode_ = go1_side_camera::StampSource::kAuto;
  int64_t max_skew_ns_ = 500000000;
  double publish_rate_ = 15.0, hfov_deg_ = 90.0;
  double retry_min_ = 1.0, retry_max_ = 10.0, frame_timeout_ = 3.0;
  int jpeg_quality_ = 80;
  bool publish_camera_info_ = false;

  std::unique_ptr<go1_side_camera::FrameSource> src_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_info_;
  cv::Mat tmp_a_, tmp_b_;

  std::thread thread_;
  std::atomic<bool> running_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int ret = 0;
  try {
    auto node = std::make_shared<SideCameraNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("side_camera_node"), "%s", e.what());
    ret = 2;
  }
  rclcpp::shutdown();
  return ret;
}
