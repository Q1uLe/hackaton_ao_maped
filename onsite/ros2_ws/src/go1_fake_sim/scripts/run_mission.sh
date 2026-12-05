#!/bin/bash
# Integration rehearsal: fake_sim + fake_cameras + go1_nav navigation + go1_aruco +
# go1_mission; ONE /goal_pose at the finish from mission_rehearsal.
#   run_mission.sh LAYOUT SEED MAPDIR OUT [YAW_BIAS]
#   ODOMETRY=lidar run_mission.sh ...   -> go1_nav lidar_odom instead of the legged odometry
LAYOUT=$1; SEED=$2; MAPDIR=$3; OUT=$4; YAW_BIAS=${5:-0.004}; ODOMETRY=${ODOMETRY:-driver}
SIMODOM=""
[ "$ODOMETRY" = lidar ] && SIMODOM="odom_tf:=false odom_topic:=odom_driver"
source /opt/ros/humble/setup.bash
source /tmp/ws/install/setup.bash
TAG=${LAYOUT}_s${SEED}
mkdir -p $OUT/results_$TAG
S=/repo/onsite/ros2_ws/src/go1_fake_sim/scripts
WORLD=$(ros2 pkg prefix go1_fake_sim)/share/go1_fake_sim/worlds/course.yaml
python3 $S/make_route.py $LAYOUT $MAPDIR/landmarks.json $OUT/route_$TAG.yaml > /dev/null
ros2 launch go1_fake_sim sim.launch.py layout:=$LAYOUT seed:=$SEED drift:=true yaw_bias:=$YAW_BIAS $SIMODOM \
  > $OUT/sim_$TAG.log 2>&1 &
sleep 3
ros2 run go1_fake_sim fake_cameras --ros-args -p use_sim_time:=true -p world:=$WORLD \
  -p layout:=$LAYOUT -p seed:=$SEED > $OUT/cams_$TAG.log 2>&1 &
ros2 launch go1_nav navigation.launch.py use_sim_time:=true map:=$MAPDIR/course_clean.yaml \
  odometry:=$ODOMETRY > $OUT/nav_$TAG.log 2>&1 &
ros2 launch go1_aruco aruco.launch.py use_sim_time:=true results_dir:=$OUT/results_$TAG \
  > $OUT/aruco_$TAG.log 2>&1 &
ros2 launch go1_mission mission.launch.py use_sim_time:=true route:=$OUT/route_$TAG.yaml \
  results_dir:=$OUT/results_$TAG > $OUT/mission_$TAG.log 2>&1 &
timeout 1200 ros2 run go1_fake_sim mission_rehearsal --ros-args -p use_sim_time:=true \
  -p world:=$WORLD -p landmarks:=$MAPDIR/landmarks.json -p results_dir:=$OUT/results_$TAG \
  -p output:=$OUT/result_$TAG.json -p label:=$TAG > $OUT/rehearsal_$TAG.log 2>&1
grep MISSION_RESULT $OUT/rehearsal_$TAG.log | cut -c1-700
pkill -INT -f "lib/go1_|lib/nav2_|ros2 launch"; sleep 5
pkill -9 -f "lib/go1_|lib/nav2_|ros2 launch" 2>/dev/null; sleep 1
