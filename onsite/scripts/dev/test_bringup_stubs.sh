#!/usr/bin/env bash
# Offline test of go1_bringup launch files with STUB packages (no hardware, no other packages needed).
# Runs inside a ROS 2 Humble container with the repo mounted at /repo (see AGENT_RULES / README).
#   docker exec onsite-platform bash -lc "/repo/onsite/scripts/dev/test_bringup_stubs.sh"
set -eo pipefail
source /opt/ros/humble/setup.bash
WS=/tmp/ws_bringup
STUB=/tmp/stub
rm -rf "$STUB" "$WS"; mkdir -p "$STUB" "$WS" /tmp/data/bags; cd "$WS"

# --- stub packages: launch files echo their arguments, executables echo their parameters ---
mkpkg() { mkdir -p "$STUB/share/$1/launch" "$STUB/lib/$1" "$STUB/share/ament_index/resource_index/packages"; : > "$STUB/share/ament_index/resource_index/packages/$1"; }
stub_launch() {  # pkg file args...
  local pkg=$1 file=$2; shift 2
  mkpkg "$pkg"
  {
    echo "from launch import LaunchDescription"
    echo "from launch.actions import DeclareLaunchArgument, LogInfo"
    echo "from launch.substitutions import LaunchConfiguration as L"
    echo "def generate_launch_description():"
    echo "    return LaunchDescription(["
    for a in "$@"; do echo "        DeclareLaunchArgument('$a', default_value='UNSET'),"; done
    printf "        LogInfo(msg=['STUB $pkg/$file:'"
    for a in "$@"; do printf ", ' $a=', L('$a')"; done
    echo "]),"
    echo "    ])"
  } > "$STUB/share/$pkg/launch/$file"
}
stub_launch go1_highlevel highlevel.launch.py use_sim_time enable_motion
stub_launch go1_gait_bridge gait.launch.py use_sim_time enable_motion
stub_launch go1_nav mapping.launch.py use_sim_time
stub_launch go1_nav navigation.launch.py use_sim_time map
stub_launch go1_aruco aruco.launch.py use_sim_time results_dir
stub_launch go1_mission mission.launch.py use_sim_time results_dir route
stub_exe() {  # pkg exe
  mkpkg "$1"
  cat > "$STUB/lib/$1/$2" <<'PY'
#!/usr/bin/env python3
import sys, time, rclpy
from rclpy.node import Node
rclpy.init(args=sys.argv)
n = Node('stub', allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True)
p = {k: (v.value) for k, v in n.get_parameters_by_prefix('').items()}
print('STUBEXE', sys.argv[0].split('/')[-1], n.get_name(), p, flush=True)
time.sleep(30)
PY
  chmod +x "$STUB/lib/$1/$2"
}
stub_exe ldlidar_stl_ros2 ldlidar_stl_ros2_node
stub_exe realsense2_camera realsense2_camera_node
# image_transport / tf2_ros come from the real ROS install

colcon build --base-paths /repo/onsite/ros2_ws/src --build-base $WS/build --install-base $WS/install \
  --packages-select go1_bringup 2>&1 | tail -3
source $WS/install/setup.bash
export AMENT_PREFIX_PATH="$STUB:$AMENT_PREFIX_PATH"
export GO1_DATA_DIR=/tmp/data

run() { echo; echo "=== $*"; timeout "${T:-6}" "$@" 2>&1 | grep -E "STUB|go1_bringup|Error|error|Traceback|RuntimeError|static_transform|bag|ERROR" | grep -v "^\s*$" | head -${N:-25} || true; }

for f in sensors robot mapping navigation task1 task2 bag; do
  echo "=== show-args $f"; ros2 launch go1_bringup $f.launch.py --show-args 2>&1 | grep -c "^    '" || true
done
T=8 run ros2 launch go1_bringup sensors.launch.py lidar_model:=LD06 lidar_port:=/dev/ttyUSB1 rs_enable_depth:=true
T=8 N=30 run ros2 launch go1_bringup robot.launch.py mode:=stock enable_motion:=false enable_sensors:=false
T=8 run ros2 launch go1_bringup robot.launch.py mode:=rl enable_motion:=true enable_sensors:=false
T=8 run ros2 launch go1_bringup robot.launch.py mode:=bogus enable_sensors:=false
T=8 run ros2 launch go1_bringup navigation.launch.py enable_robot:=false map:=/data/maps/x.yaml route:=/data/routes/r.yaml enable_bag:=false
T=8 run ros2 launch go1_bringup mapping.launch.py enable_robot:=false
T=8 run ros2 launch go1_bringup task1.launch.py enable_sensors:=false enable_motion:=true mode:=stock
T=8 run ros2 launch go1_bringup task2.launch.py enable_robot:=false enable_bag:=false
# missing package must fail loudly when the part is enabled
AMENT_PREFIX_PATH="${AMENT_PREFIX_PATH//$STUB:/}" T=8 run ros2 launch go1_bringup mapping.launch.py enable_robot:=false
# bag: needs real topics; record 3 s of a dummy publisher
echo; echo "=== bag"
( ros2 topic pub -r 5 /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1 & echo $! > /tmp/pub.pid )
sleep 1
timeout -s INT 6 ros2 launch go1_bringup bag.launch.py bag_name:=t1 bag_dir:=/tmp/data/bags 2>&1 | grep -E "recording|Error|error" | head
kill "$(cat /tmp/pub.pid)" 2>/dev/null || true
ls /tmp/data/bags/t1 2>&1 | head; ros2 bag info /tmp/data/bags/t1 2>&1 | grep -E "Duration|cmd_vel|Storage" | head
