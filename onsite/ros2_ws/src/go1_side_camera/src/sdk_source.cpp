// UnitreeCameraSDK-backed frame source. Compiled only with -DWITH_UNITREE_SDK=ON.
// Written from the SDK headers/examples (UnitreeCameraSDK.hpp, example_getRawFrame.cc,
// example_getRectFrame.cc); nothing here has been run against a real camera yet.
#include "go1_side_camera/frame_source.hpp"

#ifdef WITH_UNITREE_SDK

#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#include <UnitreeCameraSDK.hpp>
#include <opencv2/imgproc.hpp>

namespace go1_side_camera
{
namespace
{

class SdkSource : public FrameSource
{
public:
  explicit SdkSource(const SdkConfig & cfg)
  : cfg_(cfg) {}

  ~SdkSource() override {close();}

  bool open(std::string & error) override
  {
    close();
    if (cfg_.preflight_fork && !preflight(error)) {
      return false;
    }
    // NOTE: the SDK constructor prints its own diagnostics to stdout/stderr.
    cam_ = construct();
    if (!cam_->isOpened()) {
      error = "UnitreeCamera::isOpened() == false";
      cam_.reset();
      return false;
    }
    cam_->setLogLevel(cfg_.sdk_log_level);
    // A config file already carries sizes and rate; apply ours only when opened by node
    // (same behaviour as the vendor-based reference drivers).
    if (cfg_.config_file.empty()) {
      cam_->setRawFrameSize(cv::Size(cfg_.frame_width, cfg_.frame_height));
      cam_->setRawFrameRate(cfg_.fps);
    }
    if (cfg_.use_rectified) {
      const int rw = cfg_.rect_width > 0 ? cfg_.rect_width : (cfg_.frame_width >> 2);
      const int rh = cfg_.rect_height > 0 ? cfg_.rect_height : (cfg_.frame_height >> 1);
      if (cfg_.config_file.empty() || cfg_.rect_width > 0) {
        cam_->setRectFrameSize(cv::Size(rw, rh));
      }
    }
    pos_number_ = cam_->getPosNumber();
    if (!cam_->startCapture()) {
      error = "UnitreeCamera::startCapture() failed";
      cam_.reset();
      return false;
    }
    // The SDK examples wait a bit for the capture thread before the first read.
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    return true;
  }

  GrabResult grab(cv::Mat & image, int64_t & sdk_stamp_us) override
  {
    if (!cam_ || !cam_->isOpened()) {
      return GrabResult::kLost;
    }
    sdk_stamp_us = 0;
    if (cfg_.use_rectified) {
      cv::Mat l, r;
      if (!cam_->getRectStereoFrame(l, r) || l.empty() || r.empty()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return GrabResult::kNoFrame;
      }
      if (cfg_.eye == Eye::kStereo) {
        cv::hconcat(cfg_.swap_eyes ? r : l, cfg_.swap_eyes ? l : r, tmp_);
        copyOut(tmp_, image);
      } else {
        const bool want_left = (cfg_.eye == Eye::kLeft) != cfg_.swap_eyes;
        copyOut(want_left ? l : r, image);
      }
      return GrabResult::kFrame;
    }

    cv::Mat raw;
    std::chrono::microseconds t(0);
    if (!cam_->getRawFrame(raw, t) || raw.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      return GrabResult::kNoFrame;
    }
    sdk_stamp_us = static_cast<int64_t>(t.count());
    const int hw = raw.cols / 2;
    cv::Mat view;
    if (cfg_.eye == Eye::kStereo) {
      view = raw;
    } else {
      // SDK example: "left" is the RIGHT half of the raw frame, "right" is the left half.
      const bool want_left = (cfg_.eye == Eye::kLeft) != cfg_.swap_eyes;
      view = raw(cv::Rect(want_left ? hw : 0, 0, hw, raw.rows));
    }
    // One memcpy into our own buffer: the SDK may reuse the raw buffer from its capture thread.
    view.copyTo(buf_);
    image = buf_;
    return GrabResult::kFrame;
  }

  void close() override
  {
    if (cam_) {
      cam_->stopCapture();
      cam_.reset();
    }
  }

  std::string describe() const override
  {
    return "UnitreeCameraSDK device_node=" + std::to_string(cfg_.device_node) +
           (cfg_.config_file.empty() ? "" : " config=" + cfg_.config_file) +
           " pos_number=" + std::to_string(pos_number_) +
           (cfg_.use_rectified ? " rectified" : " raw");
  }

private:
  std::unique_ptr<UnitreeCamera> construct() const
  {
    if (cfg_.config_file.empty()) {
      return std::unique_ptr<UnitreeCamera>(new UnitreeCamera(cfg_.device_node));
    }
    return std::unique_ptr<UnitreeCamera>(new UnitreeCamera(cfg_.config_file));
  }

  // Opens the camera once in a forked child with a timeout. Observed on x86 without a camera:
  // the SDK segfaults instead of returning isOpened()==false (with a mismatching OpenCV at least),
  // which would kill the whole node and defeat the retry/backoff. In the child this is harmless.
  bool preflight(std::string & error) const
  {
    std::fflush(nullptr);
    const pid_t pid = fork();
    if (pid < 0) {
      return true;  // cannot fork: skip the check, open in-process
    }
    if (pid == 0) {
      alarm(static_cast<unsigned>(cfg_.preflight_timeout_s));
      std::unique_ptr<UnitreeCamera> c = construct();
      _exit(c->isOpened() ? 0 : 10);  // no destructor: the fd is released on exit
    }
    int st = 0;
    waitpid(pid, &st, 0);
    if (WIFEXITED(st) && WEXITSTATUS(st) == 0) {
      return true;
    }
    if (WIFEXITED(st)) {
      error = "SDK says the camera is not opened (isOpened()==false)";
    } else if (WIFSIGNALED(st) && WTERMSIG(st) == SIGALRM) {
      error = "SDK hung while opening the camera (timeout in the preflight child)";
    } else if (WIFSIGNALED(st)) {
      error = std::string("SDK crashed while opening the camera (signal ") + strsignal(WTERMSIG(st)) +
              "): no such device, camera busy, or OpenCV is not 4.1.1";
    }
    return false;
  }

  void copyOut(const cv::Mat & src, cv::Mat & image)
  {
    if (cfg_.use_rectified && cfg_.auto_flip_rect) {
      cv::flip(src, buf_, -1);  // SDK examples flip rectified frames by 180 deg
    } else {
      src.copyTo(buf_);
    }
    image = buf_;
  }

  SdkConfig cfg_;
  std::unique_ptr<UnitreeCamera> cam_;
  cv::Mat buf_, tmp_;
  int pos_number_ = -1;
};

}  // namespace

bool sdkAvailable() {return true;}

std::unique_ptr<FrameSource> makeSdkSource(const SdkConfig & cfg)
{
  return std::unique_ptr<FrameSource>(new SdkSource(cfg));
}

}  // namespace go1_side_camera

#else  // !WITH_UNITREE_SDK

namespace go1_side_camera
{
bool sdkAvailable() {return false;}
std::unique_ptr<FrameSource> makeSdkSource(const SdkConfig &) {return nullptr;}
}  // namespace go1_side_camera

#endif
