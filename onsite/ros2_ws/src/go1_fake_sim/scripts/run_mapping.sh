#!/bin/bash
# Mapping rehearsal: sim (training layout, drifting odometry) + mapping.launch.py,
# scripted operator drives the whole course, save_map, clean_map, compare with truth.
#   run_mapping.sh OUTDIR [RTF] [SEED] [YAW_BIAS]
OUT=$1; RTF=${2:-1.0}; SEED=${3:-0}; YAW_BIAS=${4:-0.004}
source /opt/ros/humble/setup.bash
source /tmp/ws/install/setup.bash
mkdir -p "$OUT"
WORLD=$(ros2 pkg prefix go1_fake_sim)/share/go1_fake_sim/worlds/course.yaml
ros2 launch go1_fake_sim sim.launch.py layout:=training seed:=$SEED drift:=true \
  real_time_factor:=$RTF yaw_bias:=$YAW_BIAS > "$OUT/sim_mapping.log" 2>&1 &
SIM=$!
sleep 3
ros2 launch go1_nav mapping.launch.py use_sim_time:=true > "$OUT/slam.log" 2>&1 &
SLAM=$!
sleep 5
timeout 1500 ros2 run go1_fake_sim scripted_teleop --ros-args -p use_sim_time:=true \
  -p world:=$WORLD -p landmarks:=$OUT/landmarks.json > "$OUT/teleop.log" 2>&1
tail -1 "$OUT/teleop.log"
sleep 3
ros2 run go1_nav save_map --ros-args -p use_sim_time:=true -p dir:=$OUT -p name:=course \
  2>&1 | tail -2
ros2 topic echo --once /sim/status std_msgs/msg/String 2>/dev/null | head -1 | cut -c1-300
kill -INT $SLAM $SIM; sleep 3; kill -9 $SLAM $SIM 2>/dev/null
pkill -9 -f "async_slam_toolbox_node|lib/go1_fake_sim/fake_sim|lib/go1_nav/scan_filter" 2>/dev/null
ros2 run go1_nav clean_map $OUT/course.yaml -o $OUT/course_clean --regions-yaml $WORLD
for M in course course_clean; do
  ros2 run go1_fake_sim map_compare --world $WORLD --layout training --map $OUT/$M.yaml \
    --png $OUT/${M}_vs_truth.png --json $OUT/${M}_metrics.json | tr -d '\n '; echo
done
