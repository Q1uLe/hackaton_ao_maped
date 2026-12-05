// probe_camera: tries /dev/video device nodes with the Unitree SDK, grabs one frame from
// each camera that opens and saves it to disk, so that we learn on the robot which Nano
// has which camera. Every node is probed in a forked child with a timeout, so an SDK crash
// or hang cannot kill the tool. No ROS needed. Build: see tools/build_probe.sh or colcon.
#include <glob.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <UnitreeCameraSDK.hpp>
#include <opencv2/imgcodecs.hpp>

namespace
{
struct Args
{
  std::vector<int> nodes;
  std::string out = "/tmp/probe";
  int width = 1856, height = 800, fps = 30, timeout = 10;
  std::string config;
};

void usage()
{
  std::puts(
    "probe_camera [--nodes 0,1,2,3] [--out DIR] [--size WxH] [--fps N] [--timeout SEC]\n"
    "             [--config stereo_camera_config.yaml]\n"
    "Tries each device node with the Unitree SDK and saves one frame per working camera:\n"
    "  DIR/dev<N>_raw.jpg (whole side-by-side frame), dev<N>_leftEye.jpg, dev<N>_rightEye.jpg\n"
    "  (names follow the SDK: 'left' eye = right half of the raw frame)");
}

std::vector<int> parseNodes(const std::string & s)
{
  std::vector<int> v;
  std::stringstream ss(s);
  std::string tok;
  while (std::getline(ss, tok, ',')) {
    if (!tok.empty()) {v.push_back(std::atoi(tok.c_str()));}
  }
  return v;
}

}  // namespace

int main(int argc, char ** argv)
{
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    auto next = [&]() -> std::string {return (i + 1 < argc) ? argv[++i] : "";};
    if (k == "--nodes") {a.nodes = parseNodes(next());}
    else if (k == "--out") {a.out = next();}
    else if (k == "--size") {std::sscanf(next().c_str(), "%dx%d", &a.width, &a.height);}
    else if (k == "--fps") {a.fps = std::atoi(next().c_str());}
    else if (k == "--timeout") {a.timeout = std::atoi(next().c_str());}
    else if (k == "--config") {a.config = next();}
    else {usage(); return k == "-h" || k == "--help" ? 0 : 1;}
  }
  if (a.nodes.empty()) {a.nodes = {0, 1, 2, 3, 4, 5};}
  mkdir(a.out.c_str(), 0777);

  std::printf("uid=%d (root is needed for /dev/video* on some images)\n", static_cast<int>(getuid()));
  glob_t g;
  if (glob("/dev/video*", 0, nullptr, &g) == 0) {
    std::printf("device files:");
    for (size_t i = 0; i < g.gl_pathc; ++i) {std::printf(" %s", g.gl_pathv[i]);}
    std::printf("\n");
  } else {
    std::printf("NO /dev/video* files visible (container without -v /dev:/dev --privileged?)\n");
  }
  globfree(&g);
  std::printf("If a node fails, make sure nothing else holds it: sudo fuser -v /dev/video*\n\n");

  int ok = 0;
  for (int node : a.nodes) {
    std::fflush(stdout);
    const pid_t pid = fork();
    if (pid == 0) {
      alarm(static_cast<unsigned>(a.timeout));
      std::unique_ptr<UnitreeCamera> camp(
        a.config.empty() ? new UnitreeCamera(node) : new UnitreeCamera(a.config));
      UnitreeCamera & cam = *camp;
      if (!cam.isOpened()) {std::printf("node %d: NOT OPENED\n", node); std::fflush(stdout); _exit(10);}
      cam.setRawFrameSize(cv::Size(a.width, a.height));
      cam.setRawFrameRate(a.fps);
      const int pos = cam.getPosNumber();
      const int serial = cam.getSerialNumber();
      if (!cam.startCapture()) {std::printf("node %d: startCapture failed\n", node); _exit(11);}
      cv::Mat raw;
      std::chrono::microseconds t(0);
      bool got = false;
      const auto t0 = std::chrono::steady_clock::now();
      while (std::chrono::steady_clock::now() - t0 < std::chrono::seconds(a.timeout - 2)) {
        if (cam.getRawFrame(raw, t) && !raw.empty()) {got = true; break;}
        usleep(2000);
      }
      if (!got) {
        std::printf("node %d: opened (pos=%d serial=%d) but NO FRAME within timeout\n", node, pos, serial);
        std::fflush(stdout);
        cam.stopCapture();
        _exit(12);
      }
      const std::string base = a.out + "/dev" + std::to_string(node);
      const int hw = raw.cols / 2;
      cv::imwrite(base + "_raw.jpg", raw);
      cv::imwrite(base + "_leftEye.jpg", raw(cv::Rect(hw, 0, hw, raw.rows)));
      cv::imwrite(base + "_rightEye.jpg", raw(cv::Rect(0, 0, hw, raw.rows)));
      std::printf(
        "node %d: OK pos_number=%d serial=%d raw=%dx%d sdk_stamp_us=%lld -> %s_*.jpg\n",
        node, pos, serial, raw.cols, raw.rows, static_cast<long long>(t.count()), base.c_str());
      std::fflush(stdout);
      cam.stopCapture();
      _exit(0);
    }
    int st = 0;
    waitpid(pid, &st, 0);
    if (WIFSIGNALED(st)) {
      const int sg = WTERMSIG(st);
      std::printf(
        "node %d: child killed by signal %d (%s)%s\n", node, sg, strsignal(sg),
        sg == SIGALRM ? " - SDK hung (timeout)"
                      : sg == SIGSEGV ? " - SDK crash: OpenCV is probably not 4.1.1" : "");
    } else if (WIFEXITED(st) && WEXITSTATUS(st) == 0) {
      ++ok;
    }
  }
  std::printf("\n%d camera(s) delivered a frame. View the jpg files to decide which is left/right.\n", ok);
  return ok > 0 ? 0 : 1;
}
