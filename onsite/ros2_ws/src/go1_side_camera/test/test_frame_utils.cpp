#include <gtest/gtest.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "go1_side_camera/aruco_4x4_50.hpp"
#include "go1_side_camera/frame_source.hpp"
#include "go1_side_camera/frame_utils.hpp"

using namespace go1_side_camera;

TEST(Jpeg, EncodesDecodesAndRespectsQuality)
{
  cv::Mat img;
  renderTestPattern(img, 640, 480, 123, 7, "t");
  std::vector<uint8_t> hi, lo;
  ASSERT_TRUE(encodeJpeg(img, 95, hi));
  ASSERT_TRUE(encodeJpeg(img, 20, lo));
  ASSERT_GT(hi.size(), 4u);
  EXPECT_EQ(hi[0], 0xFF);  // SOI
  EXPECT_EQ(hi[1], 0xD8);
  EXPECT_GT(hi.size(), lo.size());
  cv::Mat dec = cv::imdecode(hi, cv::IMREAD_COLOR);
  ASSERT_FALSE(dec.empty());
  EXPECT_EQ(dec.cols, 640);
  EXPECT_EQ(dec.rows, 480);
  EXPECT_LT(cv::norm(dec, img, cv::NORM_L1) / (640 * 480 * 3), 6.0);  // lossy, but close
}

TEST(Jpeg, RejectsEmptyAndClampsQuality)
{
  std::vector<uint8_t> out;
  EXPECT_FALSE(encodeJpeg(cv::Mat(), 80, out));
  cv::Mat img(32, 32, CV_8UC3, cv::Scalar(10, 20, 30));
  EXPECT_TRUE(encodeJpeg(img, 1000, out));
  EXPECT_TRUE(encodeJpeg(img, -5, out));
}

TEST(Jpeg, EncodesRoiWithoutCopy)
{
  cv::Mat big(800, 1856, CV_8UC3, cv::Scalar(0, 0, 255));
  cv::Mat roi = big(cv::Rect(928, 0, 928, 800));  // non-continuous view, like an SDK eye
  std::vector<uint8_t> out;
  ASSERT_TRUE(encodeJpeg(roi, 80, out));
  cv::Mat dec = cv::imdecode(out, cv::IMREAD_COLOR);
  EXPECT_EQ(dec.cols, 928);
  EXPECT_EQ(dec.rows, 800);
}

TEST(Transform, IdentityDoesNotCopy)
{
  cv::Mat img(100, 200, CV_8UC3, cv::Scalar(1, 2, 3)), a, b;
  OutputTransform t;
  const cv::Mat & r = applyTransform(img, t, a, b);
  EXPECT_EQ(r.data, img.data);
}

TEST(Transform, ScaleRotateFlip)
{
  cv::Mat img(100, 200, CV_8UC3, cv::Scalar(1, 2, 3)), a, b;
  OutputTransform t;
  t.scale = 0.5;
  EXPECT_EQ(applyTransform(img, t, a, b).size(), cv::Size(100, 50));
  t.rotate_deg = 90;
  EXPECT_EQ(applyTransform(img, t, a, b).size(), cv::Size(50, 100));
  t.rotate_deg = 180;
  t.flip = 3;
  EXPECT_EQ(applyTransform(img, t, a, b).size(), cv::Size(100, 50));
  // rotate 180 + flip both = identity content
  cv::Mat m(4, 6, CV_8UC1);
  cv::randu(m, 0, 255);
  OutputTransform u;
  u.rotate_deg = 180;
  u.flip = 3;
  cv::Mat c, d;
  const cv::Mat & out = applyTransform(m, u, c, d);
  EXPECT_EQ(cv::countNonZero(out != m), 0);
}

TEST(Transform, FlipDirections)
{
  cv::Mat m = (cv::Mat_<uchar>(2, 2) << 1, 2, 3, 4), a, b;
  OutputTransform t;
  t.flip = 1;  // horizontal
  EXPECT_EQ(applyTransform(m, t, a, b).at<uchar>(0, 0), 2);
  t.flip = 2;  // vertical
  EXPECT_EQ(applyTransform(m, t, a, b).at<uchar>(0, 0), 3);
}

TEST(Stamp, AutoUsesSdkWhenClose)
{
  bool fb = false;
  const int64_t now = 1700000000LL * 1000000000LL;
  EXPECT_EQ(chooseStampNs(now / 1000 - 20000, now, StampSource::kAuto, 500000000, fb), now - 20000000);
  EXPECT_FALSE(fb);
  EXPECT_EQ(chooseStampNs(now / 1000 - 5000000, now, StampSource::kAuto, 500000000, fb), now);
  EXPECT_TRUE(fb);
  EXPECT_EQ(chooseStampNs(0, now, StampSource::kAuto, 500000000, fb), now);
  EXPECT_EQ(chooseStampNs(now / 1000 - 5000000, now, StampSource::kSdk, 0, fb), now - 5000000000LL);
  EXPECT_EQ(chooseStampNs(now / 1000 - 5000000, now, StampSource::kRos, 0, fb), now);
}

TEST(Parse, Names)
{
  Eye e;
  EXPECT_TRUE(parseEye("right", e));
  EXPECT_EQ(e, Eye::kRight);
  EXPECT_FALSE(parseEye("middle", e));
  StampSource s;
  EXPECT_TRUE(parseStampSource("ros", s));
  EXPECT_FALSE(parseStampSource("x", s));
}

// The marker bits drawn by the test pattern equal the dictionary table (sampled cell centres).
TEST(TestPattern, MarkerCellsMatchTable)
{
  const int W = 928, H = 800;
  for (int id : {0, 7, 23, 49}) {
    cv::Mat img;
    renderTestPattern(img, W, H, 5, id, "t");
    const int side = static_cast<int>(std::min(W, H) * 0.55);
    const int cell = std::max(4, side / 6);
    const int ox = (W - 6 * cell) / 2, oy = (H - 6 * cell) / 2;
    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    for (int r = 0; r < 6; ++r) {
      for (int c = 0; c < 6; ++c) {
        const bool border = r == 0 || c == 0 || r == 5 || c == 5;
        const bool white = border ? false : ((kAruco4x4_50[id] >> (15 - ((r - 1) * 4 + (c - 1)))) & 1);
        const int v = gray.at<uchar>(oy + r * cell + cell / 2, ox + c * cell + cell / 2);
        EXPECT_EQ(v > 127, white) << "id " << id << " cell " << r << "," << c;
      }
    }
  }
}

TEST(TestPattern, CounterSurvivesJpeg)
{
  for (uint64_t n : {0ULL, 1ULL, 255ULL, 4660ULL, 65535ULL}) {
    cv::Mat img;
    renderTestPattern(img, 928, 800, n, 7, "t");
    std::vector<uint8_t> buf;
    ASSERT_TRUE(encodeJpeg(img, 50, buf));
    EXPECT_EQ(readTestPatternCounter(cv::imdecode(buf, cv::IMREAD_COLOR)), static_cast<int64_t>(n));
  }
}

TEST(TestPattern, SourceProducesFramesAtRate)
{
  TestPatternConfig cfg;
  cfg.width = 320;
  cfg.height = 240;
  cfg.fps = 50.0;
  auto src = makeTestPatternSource(cfg);
  std::string err;
  ASSERT_TRUE(src->open(err));
  cv::Mat f;
  int64_t us = -1;
  int n = 0;
  const auto t0 = std::chrono::steady_clock::now();
  while (n < 10) {
    if (src->grab(f, us) == GrabResult::kFrame) {++n;}
  }
  const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  EXPECT_EQ(f.size(), cv::Size(320, 240));
  EXPECT_EQ(us, 0);
  EXPECT_GT(dt, 0.12);  // 9 intervals * 20 ms = 180 ms nominal; generous lower bound
  EXPECT_LT(dt, 1.5);
  EXPECT_EQ(readTestPatternCounter(f), 9);
}

TEST(Sdk, AvailabilityMatchesBuild)
{
#ifdef WITH_UNITREE_SDK
  EXPECT_TRUE(sdkAvailable());
#else
  EXPECT_FALSE(sdkAvailable());
  EXPECT_EQ(makeSdkSource(SdkConfig()), nullptr);
#endif
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
