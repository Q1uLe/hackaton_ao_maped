#!/bin/bash
# Runs INSIDE the rehearsal stack container (network "none", DDS on loopback only).
# 2D simulator + fake cameras + go1_bringup navigation.launch.py (robot part off: Nav2/AMCL + ArUco + mission).
# Env: LAYOUT (scored_a|scored_b|scored_c), SEED, INITIAL="x y yaw" (AMCL start pose in the map frame),
#      ENABLE_BAG (false), AUTO_GOAL (0; 1 = mission_rehearsal publishes the finish goal itself, for self-tests).
# Mounts: /map (course_clean.yaml + landmarks.json), /out (logs, route, results), /repo (read-only).
set -u
LAYOUT=${LAYOUT:-scored_b}; SEED=${SEED:-5}; read -r IX IY IYAW <<<"${INITIAL:-0.0 0.0 0.0}"
OUT=/out; mkdir -p $OUT/results
S=/repo/onsite/ros2_ws/src/go1_fake_sim/scripts
WORLD=$(ros2 pkg prefix go1_fake_sim)/share/go1_fake_sim/worlds/course.yaml
python3 $S/make_route.py $LAYOUT /map/landmarks.json $OUT/route.yaml > /dev/null || exit 1
echo "[stack] layout=$LAYOUT seed=$SEED initial=($IX, $IY, $IYAW) route=$OUT/route.yaml"
ros2 launch go1_fake_sim sim.launch.py layout:=$LAYOUT seed:=$SEED drift:=true > $OUT/sim.log 2>&1 &
sleep 3
ros2 run go1_fake_sim fake_cameras --ros-args -p use_sim_time:=true -p world:=$WORLD \
  -p layout:=$LAYOUT -p seed:=$SEED > $OUT/cams.log 2>&1 &
ros2 launch go1_bringup navigation.launch.py use_sim_time:=true enable_robot:=false \
  enable_bag:=${ENABLE_BAG:-false} bag_dir:=$OUT/bags bag_name:=rehearsal \
  map:=/map/course_clean.yaml route:=$OUT/route.yaml results_dir:=$OUT/results \
  initial_x:=$IX initial_y:=$IY initial_yaw:=$IYAW > $OUT/bringup.log 2>&1 &
echo "[stack] started; logs in $OUT"
if [ "${AUTO_GOAL:-0}" = "1" ]; then
  sleep 30
  timeout 900 ros2 run go1_fake_sim mission_rehearsal --ros-args -p use_sim_time:=true \
    -p world:=$WORLD -p landmarks:=/map/landmarks.json -p results_dir:=$OUT/results \
    -p output:=$OUT/result.json -p label:=operator_$LAYOUT > $OUT/rehearsal.log 2>&1
  grep MISSION_RESULT $OUT/rehearsal.log | cut -c1-600
  echo "[stack] AUTO_GOAL done"
fi
wait
