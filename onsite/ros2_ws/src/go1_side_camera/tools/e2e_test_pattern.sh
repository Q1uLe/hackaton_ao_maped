#!/usr/bin/env bash
# End-to-end check without hardware (run inside the dev container after colcon build):
# node in test_pattern mode + stream checker (ArUco, counter, rate, CPU).
# Usage: e2e_test_pattern.sh [install_prefix=/tmp/ws/install] [extra launch args...]
# Output: /runs/e2e/{node.log,checker.log,last_frame.jpg}
PREFIX=${1:-/tmp/ws/install}; shift || true
source /opt/ros/humble/setup.bash
source "$PREFIX/setup.bash"
mkdir -p /runs/e2e
ros2 launch go1_side_camera side_camera.launch.py source:=test_pattern camera_name:=camera_left \
  test_marker_id:=7 publish_rate:=15.0 "$@" > /runs/e2e/node.log 2>&1 &
LAUNCH=$!
sleep 4
timeout 60 ros2 run go1_side_camera check_stream.py --topic /camera_left/image_raw/compressed \
  --duration 12 --marker-id 7 --counter --min-rate 10 --save /runs/e2e/last_frame.jpg \
  > /runs/e2e/checker.log 2>&1
RC=$?
timeout 15 ros2 topic info /camera_left/image_raw/compressed -v > /runs/e2e/topic_info.log 2>&1
kill -INT $LAUNCH; sleep 2; pkill -f side_camera_node
cat /runs/e2e/checker.log
grep -E "Reliability|Durability|Depth|Publisher count" /runs/e2e/topic_info.log | head -5
echo "checker exit code: $RC"
exit $RC
