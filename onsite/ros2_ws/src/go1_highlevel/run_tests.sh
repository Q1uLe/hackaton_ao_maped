#!/bin/bash
# Build and run the unit tests inside the dev container (see README, "Tests").
source /opt/ros/humble/setup.bash
cd /repo/onsite/ros2_ws
colcon build --base-paths /repo/onsite/ros2_ws/src --build-base /tmp/ws/build --install-base /tmp/ws/install --packages-select go1_highlevel 2>&1 | tail -5
source /tmp/ws/install/setup.bash
python3 -m pytest -q -p no:cacheprovider /repo/onsite/ros2_ws/src/go1_highlevel/test/test_shaping.py /repo/onsite/ros2_ws/src/go1_highlevel/test/test_protocol.py /repo/onsite/ros2_ws/src/go1_highlevel/test/test_teleop.py "$@"
