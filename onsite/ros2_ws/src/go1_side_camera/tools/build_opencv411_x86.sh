#!/usr/bin/env bash
# DEV ONLY (x86): minimal OpenCV 4.1.1 build, so that the vendor SDK static libs
# (built against the 4.1.1 ABI) can be linked on a development machine.
# Not used on the robot: there OpenCV 4.1.1 is already in /opt/opencv-4.1.1.
# Usage: tools/build_opencv411_x86.sh <work_dir>   (installs to <work_dir>/opencv-4.1.1)
set -euo pipefail
W=${1:?work dir}
mkdir -p "$W"; cd "$W"
if [ ! -d opencv-src ]; then
  curl -fL --retry 5 https://github.com/opencv/opencv/archive/refs/tags/4.1.1.tar.gz -o opencv-4.1.1.tar.gz
  mkdir opencv-src && tar xzf opencv-4.1.1.tar.gz -C opencv-src --strip-components=1
fi
mkdir -p build && cd build
cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$W/opencv-4.1.1" \
  -DCMAKE_CXX_FLAGS="-include cstdint -Wno-deprecated-declarations" \
  -DBUILD_LIST=core,imgproc,imgcodecs,videoio,calib3d,highgui,features2d,flann \
  -DWITH_EIGEN=OFF -DENABLE_PRECOMPILED_HEADERS=OFF -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_OPENCL=OFF -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF \
  -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_OPENEXR=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF \
  -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_DOCS=OFF \
  -DBUILD_JAVA=OFF -DBUILD_opencv_python2=OFF -DBUILD_opencv_python3=OFF \
  -DBUILD_SHARED_LIBS=ON ../opencv-src
make -j"$(nproc)" && make install
"$W/opencv-4.1.1/bin/opencv_version" 2>/dev/null || true
