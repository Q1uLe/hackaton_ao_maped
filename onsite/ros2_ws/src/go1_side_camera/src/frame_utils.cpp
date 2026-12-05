#include "go1_side_camera/frame_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "go1_side_camera/aruco_4x4_50.hpp"

namespace go1_side_camera
{

bool parseEye(const std::string & s, Eye & out)
{
  if (s == "left") {out = Eye::kLeft; return true;}
  if (s == "right") {out = Eye::kRight; return true;}
  if (s == "stereo") {out = Eye::kStereo; return true;}
  return false;
}

bool parseStampSource(const std::string & s, StampSource & out)
{
  if (s == "auto") {out = StampSource::kAuto; return true;}
  if (s == "sdk") {out = StampSource::kSdk; return true;}
  if (s == "ros") {out = StampSource::kRos; return true;}
  return false;
}

const cv::Mat & applyTransform(
  const cv::Mat & in, const OutputTransform & t, cv::Mat & a, cv::Mat & b)
{
  if (t.isIdentity()) {
    return in;
  }
  const cv::Mat * cur = &in;
  cv::Mat * dst = &a;
  cv::Mat * other = &b;
  auto step = [&]() {cur = dst; std::swap(dst, other);};

  if (t.scale < 0.9999) {
    const int w = std::max(2, static_cast<int>(std::lround(in.cols * t.scale)));
    const int h = std::max(2, static_cast<int>(std::lround(in.rows * t.scale)));
    cv::resize(*cur, *dst, cv::Size(w, h), 0, 0, cv::INTER_AREA);
    step();
  }
  if (t.rotate_deg != 0) {
    int code = cv::ROTATE_180;
    if (t.rotate_deg == 90) {code = cv::ROTATE_90_CLOCKWISE;}
    if (t.rotate_deg == 270) {code = cv::ROTATE_90_COUNTERCLOCKWISE;}
    cv::rotate(*cur, *dst, code);
    step();
  }
  if (t.flip != 0) {
    const int code = (t.flip == 1) ? 1 : (t.flip == 2) ? 0 : -1;
    cv::flip(*cur, *dst, code);
    step();
  }
  return *cur;
}

bool encodeJpeg(const cv::Mat & img, int quality, std::vector<uint8_t> & out)
{
  if (img.empty()) {
    return false;
  }
  quality = std::min(100, std::max(1, quality));
  const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, quality};
  return cv::imencode(".jpg", img, out, params);
}

int64_t chooseStampNs(
  int64_t sdk_us, int64_t now_ns, StampSource mode, int64_t max_skew_ns, bool & fell_back)
{
  fell_back = false;
  if (mode == StampSource::kRos) {
    return now_ns;
  }
  if (sdk_us <= 0) {
    fell_back = (mode == StampSource::kSdk);
    return now_ns;
  }
  const int64_t sdk_ns = sdk_us * 1000;
  if (mode == StampSource::kSdk) {
    return sdk_ns;
  }
  if (std::llabs(sdk_ns - now_ns) <= max_skew_ns) {
    return sdk_ns;
  }
  fell_back = true;
  return now_ns;
}

namespace
{
constexpr int kCounterBits = 16;

int counterCell(int width) {return std::max(8, width / 48);}

// Marker geometry: 6x6 cells (black border + 4x4 bits) inside a white quiet zone.
void markerGeometry(int w, int h, int & cell, cv::Point & origin)
{
  const int side = static_cast<int>(std::min(w, h) * 0.55);
  cell = std::max(4, side / 6);
  origin = cv::Point((w - 6 * cell) / 2, (h - 6 * cell) / 2);
}
}  // namespace

void renderTestPattern(
  cv::Mat & out, int width, int height, uint64_t frame_index, int marker_id,
  const std::string & label)
{
  if (out.cols != width || out.rows != height || out.type() != CV_8UC3) {
    out.create(height, width, CV_8UC3);
  }
  // Moving background so that every frame differs (realistic JPEG sizes).
  out.setTo(cv::Scalar(70, 60, 50));
  const int bar_w = std::max(8, width / 20);
  const int x = static_cast<int>((frame_index * 9) % static_cast<uint64_t>(width));
  cv::rectangle(out, cv::Rect(x, 0, bar_w, height), cv::Scalar(40, 140, 220), cv::FILLED);
  for (int y = 0; y < height; y += 40) {
    cv::line(out, cv::Point(0, y), cv::Point(width, y), cv::Scalar(90, 90, 90), 1);
  }

  // ArUco marker with a white quiet zone of one cell.
  int cell;
  cv::Point o;
  markerGeometry(width, height, cell, o);
  cv::rectangle(
    out, cv::Rect(o.x - cell, o.y - cell, 8 * cell, 8 * cell), cv::Scalar(255, 255, 255),
    cv::FILLED);
  cv::rectangle(out, cv::Rect(o.x, o.y, 6 * cell, 6 * cell), cv::Scalar(0, 0, 0), cv::FILLED);
  const uint16_t bits = kAruco4x4_50[std::min(49, std::max(0, marker_id))];
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      if ((bits >> (15 - (r * 4 + c))) & 1) {
        cv::rectangle(
          out, cv::Rect(o.x + (c + 1) * cell, o.y + (r + 1) * cell, cell, cell),
          cv::Scalar(255, 255, 255), cv::FILLED);
      }
    }
  }

  // 16-bit frame counter strip (MSB first), white = 1.
  const int cc = counterCell(width);
  cv::rectangle(out, cv::Rect(0, 0, kCounterBits * cc + 2 * 2, cc + 4), cv::Scalar(128, 128, 128),
    cv::FILLED);
  for (int i = 0; i < kCounterBits; ++i) {
    const bool one = (frame_index >> (kCounterBits - 1 - i)) & 1ULL;
    cv::rectangle(
      out, cv::Rect(2 + i * cc, 2, cc, cc),
      one ? cv::Scalar(255, 255, 255) : cv::Scalar(0, 0, 0), cv::FILLED);
  }

  const double fs = std::max(0.5, width / 900.0);
  cv::putText(
    out, label + "  frame " + std::to_string(frame_index) + "  id " + std::to_string(marker_id),
    cv::Point(8, cc + 4 + static_cast<int>(30 * fs)), cv::FONT_HERSHEY_SIMPLEX, fs,
    cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
}

int64_t readTestPatternCounter(const cv::Mat & img)
{
  if (img.empty()) {
    return -1;
  }
  const int cc = counterCell(img.cols);
  if (img.cols < kCounterBits * cc + 4 || img.rows < cc + 4) {
    return -1;
  }
  cv::Mat gray;
  if (img.channels() == 3) {
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  } else {
    gray = img;
  }
  int64_t v = 0;
  for (int i = 0; i < kCounterBits; ++i) {
    const cv::Rect r(2 + i * cc + cc / 4, 2 + cc / 4, std::max(1, cc / 2), std::max(1, cc / 2));
    const double m = cv::mean(gray(r))[0];
    v = (v << 1) | (m > 127.0 ? 1 : 0);
  }
  return v;
}

}  // namespace go1_side_camera
