# Image of the stock-Nano side camera driver (go1_side_camera), ONE universal image for both
# body Nanos (192.168.123.14 and .15): camera and device are chosen by environment variables.
#
# Base: the organizers' arm64 image (Ubuntu 18.04, ROS 2 Humble built from source in
# /opt/ros/humble/install, OpenCV 4.1.1 in /opt/opencv-4.1.1, UnitreeCameraSDK in /opt/UnitreecameraSDK).
# Local registry alternative (same image):
#   --build-arg BASE_IMAGE=registry.lab.home.arpa/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0
#
# BUILD CONTEXT = the `onsite/` directory (not this folder). On an arm64 machine / on the Nano:
#   docker build -f docker/camera/Dockerfile -t go1-side-camera:latest onsite/        (from the repo root)
#   cd onsite && docker build -f docker/camera/Dockerfile -t go1-side-camera:latest .
# x86 cannot build it (arm64 base image) without qemu; there is no reason to try.
ARG BASE_IMAGE=registry.cookcloud.ru/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0
FROM ${BASE_IMAGE}

# The base entrypoint switches to user `ros` and sources a mounted setup.sh. We do not need either:
# the container runs as root (access to /dev/video*) with our own entrypoint.
USER root
ENV SIDE_CAMERA_WS=/opt/side_camera_ws
ENV SIDE_CAMERA_INSTALL=/opt/side_camera_ws/install

COPY ros2_ws/src/go1_side_camera ${SIDE_CAMERA_WS}/src/go1_side_camera

# Build against OpenCV 4.1.1 and the SDK (the CMake script refuses any other OpenCV).
# MAKEFLAGS=-j2: the Nano has 4 GB RAM and shares it with the stock software.
RUN bash -c '\
    set -e; \
    if [ -f /opt/ros/humble/install/setup.bash ]; then source /opt/ros/humble/install/setup.bash; \
    else source /opt/ros/humble/setup.bash; fi; \
    cd ${SIDE_CAMERA_WS}; \
    MAKEFLAGS=-j2 colcon build --packages-select go1_side_camera \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DWITH_UNITREE_SDK=ON -DUNITREE_CAMERA_SDK_DIR=/opt/UnitreecameraSDK -DOPENCV_PREFIX=/opt/opencv-4.1.1; \
    rm -rf build log'

# Guard: the binaries must resolve OpenCV 4.1.x only (a second OpenCV in the process = SDK segfault).
RUN bash -c '\
    set -e; \
    B=${SIDE_CAMERA_INSTALL}/go1_side_camera/lib/go1_side_camera; \
    for exe in side_camera_node probe_camera; do \
      ldd $B/$exe | grep opencv; \
      ldd $B/$exe | grep -q "libopencv_core.so.4.1" || (echo "ERROR: $exe is not linked with OpenCV 4.1.x" && exit 1); \
      if ldd $B/$exe | grep opencv_core | grep -v "/opt/opencv-4.1.1/" ; then echo "ERROR: foreign OpenCV in $exe"; exit 1; fi; \
    done'

COPY docker/camera/entrypoint.sh /usr/local/bin/side_camera_entrypoint.sh
RUN chmod +x /usr/local/bin/side_camera_entrypoint.sh

WORKDIR /root
ENTRYPOINT ["/usr/local/bin/side_camera_entrypoint.sh"]
CMD ["launch"]
