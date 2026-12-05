# HEAD Jetson Nano image: motion drivers, lidar, RealSense, SLAM, Nav2, ArUco, RL gait, bag recording.
#
# Base: organisers' ros2-base-humble-arm64 (Ubuntu 22.04, ROS 2 Humble from apt, Python 3.10, CycloneDDS,
# user `ros`, entrypoint that maps HOST_UID/HOST_GID). NOT the "jetson" base: that one is Ubuntu 18.04 with
# ROS built from source and Python 3.6, so neither the cp310 SDK wheel nor apt-installable Nav2 fit.
#
# Build CONTEXT = the onsite/ directory:
#   docker/head/build.sh            (recommended; sets DOCKER_BUILDKIT=1 so docker/head/Dockerfile.dockerignore is used)
#   DOCKER_BUILDKIT=1 docker build -f docker/head/Dockerfile -t go1-head:dev .   (run in onsite/)
# If RUN steps die with "Operation not permitted" (old Docker on JetPack 4.6 + Ubuntu 22.04 userland:
# the seccomp profile blocks clone3/faccessat2), build with SECCOMP_UNCONFINED=1 docker/head/build.sh.
#
# Layers are ordered from rarely to often changing, so after a code change only the last two layers
# (COPY ros2_ws + colcon build) are redone, minutes on a Nano:
#   1 apt (Nav2, SLAM, RealSense, image transport, rosbag2)   2 SDK wheel   3 librealsense RSUSB
#   4 lidar driver   5 entrypoint/config   6 gait   7 our ROS workspace
#
# NOT verified: nobody could build this arm64 image before the deadline (no arm64 emulation, no disk).
# See "What to verify" in onsite/README.md. Every RUN that can fail has a self-check in it.
ARG BASE_IMAGE=registry.cookcloud.ru/base_images/ros2-base-humble-arm64:v1.0.1
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG DEBIAN_FRONTEND=noninteractive

# ---------------------------------------------------------------------------------------------
# 1. apt packages (heavy, rarely change)
# ---------------------------------------------------------------------------------------------
# apt-get update sometimes fails on an expired ROS key; the base image already refreshed the key at its
# build time, the fallback below repeats the same fix.
RUN if ! apt-get update; then \
        apt-get update -o Acquire::AllowInsecureRepositories=true && \
        apt-get install -y --no-install-recommends curl gnupg ca-certificates && \
        curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc -o /tmp/ros.asc && \
        for kr in /usr/share/keyrings/ros-archive-keyring.gpg \
                  $(grep -rhoE 'signed-by=[^] ]+' /etc/apt/sources.list.d/ 2>/dev/null | cut -d= -f2); do \
            rm -f "$kr" && gpg --batch --yes --dearmor -o "$kr" /tmp/ros.asc; \
        done && rm -f /tmp/ros.asc && apt-get update; \
    fi && rm -rf /var/lib/apt/lists/*

# Extra packages can be added without editing this file: --build-arg APT_EXTRA="pkg1 pkg2"
ARG APT_EXTRA=""
RUN apt-get update && apt-get install -y --no-install-recommends \
        # navigation and SLAM
        ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
        ros-humble-robot-localization \
        # images: compressed transport, ArUco (cv2.aruco is in the Ubuntu python3-opencv 4.5.4)
        ros-humble-image-transport ros-humble-image-transport-plugins ros-humble-compressed-image-transport \
        ros-humble-cv-bridge python3-opencv \
        # bag recording; sqlite3 is the default, mcap is optional
        ros-humble-rosbag2 ros-humble-rosbag2-storage-default-plugins ros-humble-rosbag2-storage-mcap \
        # RealSense: node + (replaced below) library; udev/usb tools for diagnostics
        ros-humble-realsense2-camera ros-humble-realsense2-camera-msgs ros-humble-librealsense2 usbutils \
        # TF, manual driving, helpers used by our packages
        ros-humble-tf2-ros ros-humble-tf2-tools ros-humble-tf-transformations python3-transforms3d \
        ros-humble-teleop-twist-keyboard \
        # Python runtime of the solution (apt versions keep numpy 1.x, which cv_bridge needs)
        python3-pip python3-numpy python3-scipy python3-yaml python3-crcmod \
        # time sync and upload helpers
        chrony rsync openssh-client \
        ${APT_EXTRA} \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------------------------
# 2. Organisers' FreeDog SDK wheel (cp310 aarch64), hash pinned
#    https://github.com/Urika000/free-dog-unitree-safety/releases/tag/v0.1.0-beta.3
#    --no-deps: its only dependency crcmod==1.7 is installed from apt (python3-crcmod).
# ---------------------------------------------------------------------------------------------
ARG FREEDOG_WHEEL_URL=https://github.com/Urika000/free-dog-unitree-safety/releases/download/v0.1.0-beta.3/free_dog_unitree_safety-0.1.0b3-cp310-cp310-linux_aarch64.whl
ARG FREEDOG_WHEEL_SHA256=6fcd000f40db7ec5b5af65a371a9e519d3f52285177324dcb9069ed3a8228ba6
RUN cd /tmp && curl -fsSLO "${FREEDOG_WHEEL_URL}" && \
    echo "${FREEDOG_WHEEL_SHA256}  ${FREEDOG_WHEEL_URL##*/}" | sha256sum -c - && \
    pip3 install --no-cache-dir --no-deps "/tmp/${FREEDOG_WHEEL_URL##*/}" && \
    rm -f "/tmp/${FREEDOG_WHEEL_URL##*/}" && \
    python3 -c "import robot_interface; from ucl.go1 import Go1Client; print('FreeDog SDK import OK')"

# ---------------------------------------------------------------------------------------------
# 3. librealsense with the RSUSB backend (no kernel patches), replaces the apt library in place
#
#    Why: ros-humble-librealsense2 is built with the default Linux backend (V4L2). That needs the
#    patched uvcvideo/hid kernel modules from Intel; the stock L4T 4.9 kernel of a Jetson Nano does not
#    have them (no frame metadata, dropped frames, "Frames didn't arrive"). The RSUSB backend talks to
#    the camera through libusb from user space and works with any kernel, at the price of a bit more CPU
#    and of needing access to /dev/bus/usb (the container runs privileged with /dev mounted).
#
#    The library is built from the SAME upstream tag as the apt package (the version is read from dpkg),
#    so realsense2_camera from apt keeps working without a rebuild. Self-checks: no V4L2 symbol left,
#    and the apt node library has no undefined symbols against the new .so.
#    Takes 30-60 min on a Nano. Memory: LRS_JOBS=2 is the safe value for 4 GB (+ swap).
# ---------------------------------------------------------------------------------------------
ARG LRS_JOBS=2
# BUILD_LIBREALSENSE=0 skips the long librealsense build (a first usable image sooner). Then realsense2_camera runs on the
# apt library with the V4L2 backend: it may fail or drop frames on the stock L4T 4.9 kernel; everything else is unaffected.
# Rebuild with the default (1) before relying on the RealSense. check.sh reports which variant the image has.
ARG BUILD_LIBREALSENSE=1
RUN if [ "${BUILD_LIBREALSENSE}" != "1" ]; then \
        echo "BUILD_LIBREALSENSE=${BUILD_LIBREALSENSE}: librealsense RSUSB build SKIPPED (apt V4L2 backend stays)" && \
        mkdir -p /opt/go1 && touch /opt/go1/RS_V4L2_BACKEND; \
    else \
        apt-get update && apt-get install -y --no-install-recommends \
            libusb-1.0-0-dev libudev-dev libssl-dev pkg-config cmake git build-essential \
        && rm -rf /var/lib/apt/lists/* \
        && LRS_VER="$(dpkg-query -W -f='${Version}' ros-humble-librealsense2 | sed 's/-.*//')" \
        && echo "librealsense2 version from apt: ${LRS_VER}" \
        && git clone --depth 1 --branch "v${LRS_VER}" https://github.com/IntelRealSense/librealsense /tmp/lrs \
        && cmake -S /tmp/lrs -B /tmp/lrs/build -DCMAKE_BUILD_TYPE=Release \
            -DFORCE_RSUSB_BACKEND=ON \
            -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_UNIT_TESTS=OFF \
            -DBUILD_GLSL_EXTENSIONS=OFF -DBUILD_WITH_CUDA=OFF -DBUILD_WITH_OPENMP=OFF \
            -DBUILD_PYTHON_BINDINGS=OFF -DCHECK_FOR_UPDATES=OFF -DENABLE_CCACHE=OFF \
        && cmake --build /tmp/lrs/build -j"${LRS_JOBS}" --target realsense2 \
        && NEW_SO="$(readlink -f /tmp/lrs/build/librealsense2.so)" \
        && APT_SO="$(readlink -f /opt/ros/humble/lib/aarch64-linux-gnu/librealsense2.so)" \
        && echo "replacing ${APT_SO} with ${NEW_SO}" \
        && cp -f "${NEW_SO}" "${APT_SO}" \
        && ! grep -aq v4l2_video_md_syncer "${APT_SO}" \
        && source /opt/ros/humble/setup.bash \
        && LDD_OUT="$(ldd -r /opt/ros/humble/lib/librealsense2_camera.so 2>&1 || true)" \
        && ! grep -Eqi "undefined symbol|not found" <<<"${LDD_OUT}" \
        && apt-mark hold ros-humble-librealsense2 \
        && rm -rf /tmp/lrs; \
    fi

# ---------------------------------------------------------------------------------------------
# 4. LDROBOT lidar driver from source (LD06 / LD19 / STL27L), pinned commit
#    Parameters: product_name, topic_name, frame_id, port_name, port_baudrate, laser_scan_dir,
#    enable_angle_crop_func, angle_crop_min/max. LD06 and LD19 differ only by product_name (both 230400).
# ---------------------------------------------------------------------------------------------
ARG LDLIDAR_REF=bf668a89baf722a787dadc442860dcbf33a82f5a
RUN mkdir -p /opt/go1/ws_drivers/src/ldlidar_stl_ros2 && cd /opt/go1/ws_drivers/src/ldlidar_stl_ros2 \
    && git init -q . && git remote add origin https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2 \
    && git fetch -q --depth 1 origin "${LDLIDAR_REF}" && git checkout -q FETCH_HEAD && rm -rf .git \
    && cd /opt/go1/ws_drivers && source /opt/ros/humble/setup.bash \
    && colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log \
    && source install/setup.bash && EXES="$(ros2 pkg executables ldlidar_stl_ros2)" \
    && grep -q ldlidar_stl_ros2_node <<<"${EXES}"

# ---------------------------------------------------------------------------------------------
# 5. entrypoint, DDS configuration (small, changes often)
# ---------------------------------------------------------------------------------------------
COPY docker/head/env.sh docker/head/entrypoint.sh docker/head/check.sh /opt/go1/
COPY config/cyclonedds.xml config/cyclonedds_laptop.xml /opt/go1/config/
RUN chmod +x /opt/go1/entrypoint.sh /opt/go1/check.sh \
    && echo 'if [ -f /opt/go1/env.sh ]; then source /opt/go1/env.sh; fi' >> /etc/bash.bashrc

# ---------------------------------------------------------------------------------------------
# 6. gait (pure Python + numpy, no ROS): importable as go1_gait
# ---------------------------------------------------------------------------------------------
COPY gait /opt/go1/gait
# go1_gait_bridge/gait.launch.py looks for the runtime in $GO1_GAIT_DIR
ENV PYTHONPATH=/opt/go1/gait \
    GO1_GAIT_DIR=/opt/go1/gait

# ---------------------------------------------------------------------------------------------
# 7. our ROS 2 workspace (Python/launch packages; go1_side_camera and go1_fake_sim are excluded
#    by Dockerfile.dockerignore: they belong to the camera image / to local tests)
# ---------------------------------------------------------------------------------------------
COPY ros2_ws/src /opt/go1/ws/src
RUN cd /opt/go1/ws && source /opt/ros/humble/setup.bash && source /opt/go1/ws_drivers/install/setup.bash \
    && colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

ARG BASE_IMAGE
ARG GIT_SHA=unknown
LABEL org.opencontainers.image.title="go1-head" \
      org.opencontainers.image.description="Head Jetson Nano image of the Go1 on-site solution" \
      org.opencontainers.image.revision="${GIT_SHA}" \
      go1.base_image="${BASE_IMAGE}"

# The base image starts as root, maps `ros` to HOST_UID/HOST_GID (HOST_UID=0 keeps root, needed for
# /dev/bus/usb access by RSUSB) and then execs our entrypoint with the arguments below.
WORKDIR /opt/go1/ws
ENTRYPOINT ["/ros2_custom_entrypoint.sh", "/opt/go1/entrypoint.sh"]
CMD ["shell"]
