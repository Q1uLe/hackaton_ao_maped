// Frame source abstraction: the SDK camera and the synthetic test pattern share the
// same downstream path (transform -> JPEG -> publish).
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <opencv2/core.hpp>

#include "go1_side_camera/frame_utils.hpp"

namespace go1_side_camera
{

enum class GrabResult { kFrame, kNoFrame, kLost };

class FrameSource
{
public:
  virtual ~FrameSource() = default;
  // Opens the device. On failure fills `error` with a human readable diagnosis.
  virtual bool open(std::string & error) = 0;
  // Blocks for at most ~50 ms. On kFrame `image` is filled (buffer owned by the source,
  // valid until the next grab) and `sdk_stamp_us` is the capture time (0 = unknown).
  virtual GrabResult grab(cv::Mat & image, int64_t & sdk_stamp_us) = 0;
  virtual void close() = 0;
  virtual std::string describe() const = 0;
};

struct TestPatternConfig
{
  int width = 928;
  int height = 800;
  double fps = 30.0;
  int marker_id = 7;
  std::string label = "camera";
};
std::unique_ptr<FrameSource> makeTestPatternSource(const TestPatternConfig & cfg);

struct SdkConfig
{
  int device_node = 0;
  std::string config_file;       // SDK yaml; empty = open by device node
  int frame_width = 1856;        // raw side-by-side size (both eyes)
  int frame_height = 800;
  int fps = 30;
  Eye eye = Eye::kLeft;
  bool swap_eyes = false;
  bool use_rectified = false;
  int rect_width = 0;            // 0 = frame_width/4 as in the SDK example
  int rect_height = 0;           // 0 = frame_height/2
  bool auto_flip_rect = true;    // SDK examples flip rectified frames by 180 deg
  int sdk_log_level = 1;
  bool preflight_fork = true;    // try to open the camera in a forked child first (SDK may crash)
  int preflight_timeout_s = 8;
};
// Returns nullptr if the package was built without the SDK (-DWITH_UNITREE_SDK=OFF).
std::unique_ptr<FrameSource> makeSdkSource(const SdkConfig & cfg);
bool sdkAvailable();

}  // namespace go1_side_camera
