#!/usr/bin/env bash
# BUILD-ON-DEVICE path without `docker build`: compile the package inside the organizers' image
# with the sources bind-mounted, result goes to a host directory (fast iteration on the Nano).
# Run on the Nano (or any arm64 host) from anywhere:
#   onsite/docker/camera/build_in_base_image.sh [OUT_DIR=$HOME/side_camera_ws]
# Then run with the same OUT_DIR, see README.md ("Путь Б").
set -euo pipefail
BASE_IMAGE=${BASE_IMAGE:-registry.cookcloud.ru/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0}
HERE=$(cd "$(dirname "$0")" && pwd)
PKG=$(cd "$HERE/../../ros2_ws/src/go1_side_camera" && pwd)
OUT=${1:-$HOME/side_camera_ws}
mkdir -p "$OUT"
docker run --rm --network host \
  -v "$PKG":/ws/src/go1_side_camera:ro -v "$OUT":/ws/out \
  --entrypoint bash "$BASE_IMAGE" -c '
    set -e
    if [ -f /opt/ros/humble/install/setup.bash ]; then source /opt/ros/humble/install/setup.bash;
    else source /opt/ros/humble/setup.bash; fi
    cd /ws
    MAKEFLAGS=-j2 colcon build --base-paths /ws/src --build-base /ws/out/build --install-base /ws/out/install \
      --packages-select go1_side_camera \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DWITH_UNITREE_SDK=ON \
        -DUNITREE_CAMERA_SDK_DIR=/opt/UnitreecameraSDK -DOPENCV_PREFIX=/opt/opencv-4.1.1
    ldd /ws/out/install/go1_side_camera/lib/go1_side_camera/side_camera_node | grep -E "opencv_core|not found"
  '
echo "Built into $OUT/install. Run: see onsite/docker/camera/README.md"
