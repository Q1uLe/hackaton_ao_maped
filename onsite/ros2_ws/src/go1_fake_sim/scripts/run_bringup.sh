#!/bin/bash
# Seam check of the top-level entry point: go1_bringup navigation.launch.py (robot part
# off, the fake simulator plays the robot) with go1_nav + go1_aruco + go1_mission + bag.
#   run_bringup.sh MAPDIR OUT
MAPDIR=$1; OUT=$2; LAYOUT=scored_b; SEED=5
source /opt/ros/humble/setup.bash
source /tmp/ws/install/setup.bash
mkdir -p $OUT/results
S=/repo/onsite/ros2_ws/src/go1_fake_sim/scripts
WORLD=$(ros2 pkg prefix go1_fake_sim)/share/go1_fake_sim/worlds/course.yaml
python3 $S/make_route.py $LAYOUT $MAPDIR/landmarks.json $OUT/route.yaml > /dev/null
ros2 launch go1_fake_sim sim.launch.py layout:=$LAYOUT seed:=$SEED drift:=true > $OUT/sim.log 2>&1 &
sleep 3
ros2 run go1_fake_sim fake_cameras --ros-args -p use_sim_time:=true -p world:=$WORLD \
  -p layout:=$LAYOUT -p seed:=$SEED > $OUT/cams.log 2>&1 &
ros2 launch go1_bringup navigation.launch.py use_sim_time:=true enable_robot:=false \
  map:=$MAPDIR/course_clean.yaml route:=$OUT/route.yaml results_dir:=$OUT/results \
  initial_x:=0.0 initial_y:=0.0 initial_yaw:=0.0 bag_dir:=$OUT/bags bag_name:=attempt \
  > $OUT/bringup.log 2>&1 &
sleep 40
ros2 node list 2>/dev/null | sort > $OUT/nodes.txt
ros2 topic info /cmd_vel -v 2>/dev/null | grep -E "Node name|Endpoint type" > $OUT/cmd_vel_info.txt
ros2 topic info /goal_pose -v 2>/dev/null | grep -E "Node name|Endpoint type" > $OUT/goal_pose_info.txt
timeout 1200 ros2 run go1_fake_sim mission_rehearsal --ros-args -p use_sim_time:=true \
  -p world:=$WORLD -p landmarks:=$MAPDIR/landmarks.json -p results_dir:=$OUT/results \
  -p output:=$OUT/result.json -p label:=bringup_$LAYOUT > $OUT/rehearsal.log 2>&1
grep MISSION_RESULT $OUT/rehearsal.log | cut -c1-500
pkill -INT -f "ros2 bag record"; sleep 8
pkill -INT -f "lib/go1_|lib/nav2_|ros2 launch"; sleep 5
pkill -9 -f "lib/go1_|lib/nav2_|ros2 launch" 2>/dev/null; sleep 1
ros2 bag info $OUT/bags/attempt > $OUT/bag_info.txt 2>&1
echo BRINGUP_DONE
