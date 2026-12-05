#!/bin/bash
# Self-check of the head container. Does not move the robot and sends no commands.
#   docker run --rm --network host --privileged -v /dev:/dev <image> check
# Exit code = number of FAIL lines.
source /opt/go1/env.sh
fails=0
ok()   { printf '  [ OK ] %s\n' "$*"; }
warn() { printf '  [WARN] %s\n' "$*"; }
bad()  { printf '  [FAIL] %s\n' "$*"; fails=$((fails + 1)); }

echo "== python / SDK"
python3 -c 'import sys; assert sys.version_info[:2] == (3, 10), sys.version' && ok "python $(python3 -V 2>&1)" || bad "python is not 3.10"
python3 -c 'import robot_interface; from ucl.go1 import Go1Client' 2>/dev/null && ok "FreeDog safety SDK (robot_interface, ucl.go1.Go1Client)" || bad "FreeDog SDK import failed"
python3 -c 'import cv2; cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50); print("opencv", cv2.__version__)' 2>/dev/null | sed 's/^/  [ OK ] /' | grep . || bad "cv2.aruco missing"
python3 -c 'import numpy, yaml' 2>/dev/null && ok "numpy $(python3 -c 'import numpy; print(numpy.__version__)')" || bad "numpy/yaml"
python3 -c 'import go1_gait' 2>/dev/null && ok "go1_gait importable" || warn "go1_gait not importable (PYTHONPATH=$PYTHONPATH)"

echo "== ROS packages"
pkgs="$(ros2 pkg list 2>/dev/null)"
for p in go1_bringup go1_nav go1_aruco go1_mission go1_highlevel go1_gait_bridge ldlidar_stl_ros2 realsense2_camera \
         nav2_bringup nav2_amcl nav2_map_server slam_toolbox compressed_image_transport rmw_cyclonedds_cpp rosbag2_storage_default_plugins; do
    if grep -qx "$p" <<<"$pkgs"; then ok "$p"; else bad "missing ROS package: $p"; fi
done
echo "$pkgs" | grep -qx go1_side_camera && warn "go1_side_camera is in the head image (it should only be in the camera image)"

echo "== RealSense backend"
lrs="$(ls /opt/ros/humble/lib/*/librealsense2.so /opt/ros/humble/lib/librealsense2.so 2>/dev/null | head -1)"
if [ -z "$lrs" ]; then bad "librealsense2.so not found"
else
    lrs="$(readlink -f "$lrs")"
    if [ -f /opt/go1/RS_V4L2_BACKEND ]; then warn "image built with BUILD_LIBREALSENSE=0: RealSense uses the apt V4L2 backend (may fail on the L4T 4.9 kernel)"
    elif grep -aq v4l2_video_md_syncer "$lrs"; then bad "librealsense2 has the V4L2 backend (not RSUSB): $lrs"
    else ok "librealsense2 is RSUSB (no V4L2 backend): $lrs"; fi
fi

echo "== environment"
if [ -n "$ROS_DOMAIN_ID" ]; then ok "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"; else bad "ROS_DOMAIN_ID is not set"; fi
echo "  interfaces: robot=${GO1_ROBOT_IFACE:-<none>} team=${GO1_TEAM_IFACE:-<none>}"
[ -n "$GO1_ROBOT_IFACE" ] && ok "robot LAN interface" || bad "no 192.168.123.x address (robot LAN)"
[ -n "$GO1_TEAM_IFACE" ] && ok "team VLAN interface" || warn "no 10.10.x.x address (team VLAN)"
for ip in 192.168.123.10 192.168.123.161 192.168.123.14 192.168.123.15; do
    if ping -c1 -W1 "$ip" >/dev/null 2>&1; then ok "ping $ip"; else warn "no ping reply from $ip"; fi
done
[ -w "$GO1_DATA_DIR" ] && ok "data dir $GO1_DATA_DIR is writable" || bad "data dir $GO1_DATA_DIR is not writable"

echo "== devices"
ls /dev/ttyUSB* >/dev/null 2>&1 && ok "serial: $(ls /dev/ttyUSB* | tr '\n' ' ')" || warn "no /dev/ttyUSB* (lidar adapter not seen)"
if command -v lsusb >/dev/null; then
    lsusb | grep -qi "8086:" && ok "Intel USB device present (RealSense?)" || warn "no Intel (8086) USB device"
fi
if command -v rs-enumerate-devices >/dev/null; then
    timeout 15 rs-enumerate-devices -s 2>&1 | head -8 | sed 's/^/  rs: /'
fi

echo "== time"
chronyc tracking 2>/dev/null | grep -E "Leap|System time" | sed 's/^/  /' || true
date -u "+  UTC now: %Y-%m-%d %H:%M:%S"

echo; if [ "$fails" -eq 0 ]; then echo "check: no FAIL lines"; else echo "check: $fails FAIL line(s)"; fi
exit "$fails"
