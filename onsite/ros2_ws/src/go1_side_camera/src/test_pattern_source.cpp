#include <algorithm>
#include <chrono>
#include <thread>

#include "go1_side_camera/frame_source.hpp"

namespace go1_side_camera
{
namespace
{
using Clock = std::chrono::steady_clock;

class TestPatternSource : public FrameSource
{
public:
  explicit TestPatternSource(const TestPatternConfig & cfg)
  : cfg_(cfg) {}

  bool open(std::string &) override
  {
    next_ = Clock::now();
    index_ = 0;
    return true;
  }

  GrabResult grab(cv::Mat & image, int64_t & sdk_stamp_us) override
  {
    const auto period = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / (cfg_.fps > 0.0 ? cfg_.fps : 30.0)));
    const auto now = Clock::now();
    if (now < next_) {
      // Sleep in short slices so shutdown stays responsive.
      std::this_thread::sleep_for(std::min<Clock::duration>(next_ - now, std::chrono::milliseconds(20)));
      if (Clock::now() < next_) {
        return GrabResult::kNoFrame;
      }
    }
    next_ += period;
    if (next_ < Clock::now()) {
      next_ = Clock::now();  // we were late (busy host): do not burst to catch up
    }
    renderTestPattern(buf_, cfg_.width, cfg_.height, index_++, cfg_.marker_id, cfg_.label);
    image = buf_;
    sdk_stamp_us = 0;
    return GrabResult::kFrame;
  }

  void close() override {}

  std::string describe() const override
  {
    return "test_pattern " + std::to_string(cfg_.width) + "x" + std::to_string(cfg_.height) +
           " @" + std::to_string(cfg_.fps) + " fps, ArUco id " + std::to_string(cfg_.marker_id);
  }

private:
  TestPatternConfig cfg_;
  cv::Mat buf_;
  Clock::time_point next_;
  uint64_t index_ = 0;
};
}  // namespace

std::unique_ptr<FrameSource> makeTestPatternSource(const TestPatternConfig & cfg)
{
  return std::unique_ptr<FrameSource>(new TestPatternSource(cfg));
}

}  // namespace go1_side_camera
