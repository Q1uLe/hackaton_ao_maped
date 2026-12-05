#!/bin/bash
# Build go1_nav + go1_fake_sim inside the dev container (outside the mounted repo).
set -e
source /opt/ros/humble/setup.bash
cd /tmp
colcon build --base-paths /repo/onsite/ros2_ws/src --build-base /tmp/ws/build \
  --install-base /tmp/ws/install --packages-select go1_nav go1_fake_sim go1_mission go1_aruco go1_bringup \
  --event-handlers console_direct- 2>&1 | tail -5
