// Pure OpenCV helpers of the side camera driver (no ROS, no SDK): eye selection
// names, rotate/flip/downscale, JPEG encoding, stamp selection, synthetic test
// pattern. Kept free of ROS so that unit tests and the probe tool can use it.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace go1_side_camera
{

// Which half of the stereo pair is published. Names follow the SDK examples:
// the "left" eye is the RIGHT half of the raw side-by-side frame (see README).
enum class Eye { kLeft, kRight, kStereo };

bool parseEye(const std::string & s, Eye & out);

// Output transform applied after the eye is selected: downscale, rotate, flip.
struct OutputTransform
{
  double scale = 1.0;      // 0 < scale <= 1
  int rotate_deg = 0;      // 0, 90, 180, 270 (clockwise)
  int flip = 0;            // 0 none, 1 horizontal, 2 vertical, 3 both
  bool isIdentity() const {return scale >= 0.9999 && rotate_deg == 0 && flip == 0;}
};

// Applies the transform. If it is the identity, returns `in` itself (no copy);
// otherwise the result lives in one of the two scratch buffers (reused between calls).
const cv::Mat & applyTransform(
  const cv::Mat & in, const OutputTransform & t, cv::Mat & scratch_a, cv::Mat & scratch_b);

// Encodes to JPEG (quality 1..100) directly with OpenCV; `out` is reused.
bool encodeJpeg(const cv::Mat & img, int quality, std::vector<uint8_t> & out);

enum class StampSource { kAuto, kSdk, kRos };
bool parseStampSource(const std::string & s, StampSource & out);

// Chooses the header stamp in ns since epoch. `sdk_us` is the SDK capture time in
// microseconds since 1970 (0 = unknown). In kAuto the SDK stamp is used only if it is
// within `max_skew_ns` of `now_ns` (the Nano clocks are not guaranteed to be in sync).
int64_t chooseStampNs(
  int64_t sdk_us, int64_t now_ns, StampSource mode, int64_t max_skew_ns, bool & fell_back);

// Synthetic frame: moving background, a rendered ArUco DICT_4X4_50 marker in the centre
// and a 16-bit binary frame counter strip in the top-left corner (+ human readable text).
void renderTestPattern(
  cv::Mat & out, int width, int height, uint64_t frame_index, int marker_id,
  const std::string & label);

// Decodes the counter strip written by renderTestPattern from a (possibly JPEG-degraded)
// BGR/gray image. Returns -1 if the strip cannot be read.
int64_t readTestPatternCounter(const cv::Mat & img);

}  // namespace go1_side_camera
