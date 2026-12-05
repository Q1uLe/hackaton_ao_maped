# OPERATOR LAPTOP image (x86_64): RViz2 with our go1.rviz, keyboard teleop, route recorder, ArUco dict probe,
# and everything needed for the offline rehearsal in the 2D simulator (Nav2, slam_toolbox, go1_fake_sim).
#
# Base: the team's remote-stage image go1-participant:t5-live-costmap-footprint (Ubuntu 22.04, ROS 2 Humble,
# Nav2, slam_toolbox, OpenCV 4.5.4 with cv2.aruco). It already contains rviz_common, rviz_default_plugins,
# rviz_ogre_vendor and nav2_rviz_plugins; only the rviz2 executable, compressed_image_transport and Xvfb were
# missing. Measured with apt dry-runs on the operator laptop (2026-12-05):
#   this base:                       4.5 MB download, +13.9 MB installed
#   go1-sim:v1.0 (remote-stage sim):  12.3 MB download, +66.5 MB installed (no rviz/ogre at all)
#
# Build CONTEXT = onsite/  ->  docker/operator/build.sh
# DO NOT BUILD ON THE OPERATOR LAPTOP: BuildKit unpacks the whole ~4 GB base into its cache and filled the system
# disk there. Use the "lite" mode on that laptop (docker/operator/README.md); this file is for a machine with space.
ARG BASE_IMAGE=go1-participant:t5-live-costmap-footprint
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG DEBIAN_FRONTEND=noninteractive
USER root

# Ubuntu mirror is configurable (archive.ubuntu.com is slow from the venue); ROS comes from packages.ros.org.
ARG UBUNTU_MIRROR=http://mirror.yandex.ru/ubuntu/
RUN sed -i -E "s#https?://(archive|security)\.ubuntu\.com/ubuntu/#${UBUNTU_MIRROR}#" /etc/apt/sources.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-humble-rviz2 ros-humble-nav2-rviz-plugins ros-humble-rviz-default-plugins \
        ros-humble-compressed-image-transport \
        xvfb xauth x11-apps \
    && rm -rf /var/lib/apt/lists/* \
    && source /opt/ros/humble/setup.bash \
    && ros2 pkg prefix rviz2 nav2_rviz_plugins compressed_image_transport

# Our packages. Operator side: go1_nav (rviz config, state_marker, clean_map), go1_highlevel (teleop_keyboard),
# go1_mission (route_recorder), go1_aruco (dict_probe). Rehearsal: + go1_bringup, go1_fake_sim.
COPY ros2_ws/src/go1_nav       /opt/go1_ws/src/go1_nav
COPY ros2_ws/src/go1_highlevel /opt/go1_ws/src/go1_highlevel
COPY ros2_ws/src/go1_mission   /opt/go1_ws/src/go1_mission
COPY ros2_ws/src/go1_aruco     /opt/go1_ws/src/go1_aruco
COPY ros2_ws/src/go1_bringup   /opt/go1_ws/src/go1_bringup
COPY ros2_ws/src/go1_fake_sim  /opt/go1_ws/src/go1_fake_sim
RUN source /opt/ros/humble/setup.bash && cd /opt/go1_ws \
    && colcon build --packages-select go1_nav go1_highlevel go1_mission go1_aruco go1_bringup go1_fake_sim \
         --event-handlers console_direct- \
    && rm -rf build log \
    && source install/setup.bash \
    && ros2 pkg prefix go1_nav go1_highlevel go1_mission go1_aruco go1_bringup go1_fake_sim \
    && chmod -R a+rX /opt/go1_ws

COPY config/cyclonedds_laptop.xml               /opt/go1/config/cyclonedds_laptop.xml
COPY docker/operator/cyclonedds_loopback.xml    /opt/go1/config/cyclonedds_loopback.xml
COPY docker/operator/entrypoint.sh              /opt/go1/entrypoint.sh
COPY docker/operator/xwd2png.py                 /opt/go1/xwd2png.py
RUN chmod 755 /opt/go1/entrypoint.sh /opt/go1/xwd2png.py && mkdir -p /tmp/home && chmod 1777 /tmp/home

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CYCLONEDDS_URI=file:///opt/go1/config/cyclonedds_loopback.xml \
    QT_X11_NO_MITSHM=1 \
    HOME=/tmp/home
# Runs as the caller's uid (docker run --user $(id -u):$(id -g)), so X11 and written files belong to him.
USER participant
ENTRYPOINT ["/opt/go1/entrypoint.sh"]
CMD ["bash"]
