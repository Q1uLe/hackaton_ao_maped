#!/bin/bash
# Step 3 smoke test: SLAM map built on the fly + Nav2 -> a nearby goal (navigate_to_pose action).
#   GOAL_X=2.5 GOAL_Y=0 bash onsite/gazebo/scripts/smoke_run.sh
# Needs: simulator up (CAMS=none is enough), stack container built (stack_up.sh).
set -uo pipefail
cd "$(dirname "$0")/../../.."
OUT=${OUT:-/runs/smoke_$(date +%H%M%S)}
IN=onsite/gazebo/scripts/in_stack.sh
WORLD=${WORLD:-/runs/worlds/current.world}
docker exec onsite-gazebo mkdir -p "$OUT"
bash onsite/gazebo/scripts/stack_stop.sh >/dev/null
DOCKER_EXEC_OPTS=-d bash $IN "ros2 launch go1_gazebo_bridge smoke.launch.py odom_source:=${ODOM:-lidar} > $OUT/launch.log 2>&1"
sleep ${WARMUP:-25}
bash $IN "ros2 run go1_gazebo_bridge gt_monitor --ros-args -p use_sim_time:=true -p mode:=nav2 \
  -p goal_x:=${GOAL_X:-2.5} -p goal_y:=${GOAL_Y:-0.0} -p goal_yaw:=${GOAL_YAW:-0.0} -p goal_tolerance:=0.3 \
  -p timeout_s:=${TIMEOUT:-240.0} -p world_file:=$WORLD -p label:=smoke -p out_json:=$OUT/result.json" 2>&1 | grep -v "^$" | tail -5
bash onsite/gazebo/scripts/stack_stop.sh >/dev/null
docker exec onsite-gazebo cat "$OUT/result.json"
