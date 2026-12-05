#!/usr/bin/env bash
# Quickest way to get the probe tool on a body Nano WITHOUT ROS/colcon (inside the organizers'
# image or on the host that has /opt/opencv-4.1.1 and /opt/UnitreecameraSDK):
#   tools/build_probe.sh [out=/tmp/probe_camera]
set -euo pipefail
HERE=$(cd "$(dirname "$0")/.." && pwd)
OCV=${OPENCV_PREFIX:-/opt/opencv-4.1.1}
SDK=${UNITREE_CAMERA_SDK_DIR:-/opt/UnitreecameraSDK}
ARCH=$(uname -m); if [ "$ARCH" = "aarch64" ]; then A=arm64; else A=amd64; fi
OUT=${1:-/tmp/probe_camera}
g++ -std=c++14 -O2 -pthread "$HERE/src/probe_camera.cpp" -o "$OUT" \
  -I"$SDK/include" -I"$OCV/include/opencv4" \
  -L"$SDK/lib/$A" -lunitree_camera -ltstc_V4L2_xu_camera -lsystemlog -ludev \
  -L"$OCV/lib" -lopencv_highgui -lopencv_calib3d -lopencv_features2d -lopencv_flann -lopencv_videoio \
  -lopencv_imgcodecs -lopencv_imgproc -lopencv_core -Wl,-rpath,"$OCV/lib"
echo "built $OUT ; run: $OUT --nodes 0,1,2,3 --out /tmp/probe"
