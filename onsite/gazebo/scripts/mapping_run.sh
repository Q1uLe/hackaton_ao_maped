#!/bin/bash
# Training-run rehearsal in Gazebo: SLAM (go1_nav mapping.launch.py) while a scripted operator drives the
# course, then go1_nav save_map, then go1_nav clean_map over the central room (movable obstacles), then
# map quality vs the world geometry (go1_fake_sim map_compare, read-only use).
#   bash onsite/gazebo/scripts/mapping_run.sh          # -> /runs/maps/course.{pgm,yaml}, course_clean.*
# Needs: a FRESHLY started simulator (robot at the spawn pose: map frame == world frame; CAMS=none is enough),
# stack container built (stack_up.sh). Run on the REMOTE host.
set -uo pipefail
cd "$(dirname "$0")/../../.."
IN=onsite/gazebo/scripts/in_stack.sh
OUT=${OUT:-/runs/mapping_$(date +%H%M%S)}
MAPS=${MAPS:-/runs/maps}
NAME=${MAP_NAME:-course}
WORLD=${WORLD:-/runs/worlds/current.world}
# Operator route (map == world frame): start corridor, loop around the central-room obstacles,
# descending / bottom / ascending corridors, final corridor through the baffle gaps, finish.
ROUTE=${ROUTE:-"[2.8,0.0, 4.0,0.0, 4.1,1.5, 6.1,1.65, 8.1,1.5, 8.1,-1.5, 6.1,-1.6, 4.1,-1.5, 6.1,-1.6, 8.1,-1.5, 8.1,0.0, 9.5,0.0, 10.7,0.0, 10.7,-3.8, 14.8,-3.8, 14.8,0.0, 15.6,-0.15, 16.3,-0.17, 17.2,0.0, 18.1,0.17, 19.0,0.0, 19.9,-0.17, 20.8,0.0, 22.7,0.0]"}
docker exec onsite-gazebo mkdir -p "$OUT" "$MAPS"
bash onsite/gazebo/scripts/stack_stop.sh >/dev/null
DOCKER_EXEC_OPTS=-d bash $IN "ros2 launch go1_gazebo_bridge mapping.launch.py odom_source:=${ODOM:-lidar} > $OUT/launch.log 2>&1"
DOCKER_EXEC_OPTS=-d bash $IN "ros2 run go1_gazebo_bridge gt_monitor --ros-args -p use_sim_time:=true -p mode:=watch \
  -p timeout_s:=3000.0 -p world_file:=$WORLD -p label:=mapping -p goal_x:=22.7 -p out_json:=$OUT/result.json > $OUT/monitor.log 2>&1"
sleep ${WARMUP:-20}
T0=$(date +%s)
bash $IN "ros2 run go1_gazebo_bridge scripted_driver --ros-args -p use_sim_time:=true -p waypoints:='$ROUTE' \
  -p linear_speed:=${SPEED:-0.25} > $OUT/driver.log 2>&1"
echo "driver finished after $(( $(date +%s) - T0 )) s wall"; tail -2 /srv/samvel-work/runs/gazebo/${OUT#/runs/}/driver.log
sleep 5
bash $IN "ros2 run go1_nav save_map --ros-args -p use_sim_time:=true -p dir:=$MAPS -p name:=$NAME 2>&1 | tail -3"
docker exec onsite-gazebo pkill -INT -f gt_monitor; sleep 3
bash onsite/gazebo/scripts/stack_stop.sh >/dev/null
# clean the movable obstacles of the central room (rectangle inside the room walls x 3.25..8.85, y +-2.25)
bash $IN "ros2 run go1_nav clean_map $MAPS/$NAME.yaml -o $MAPS/${NAME}_clean --rect 3.35 -2.15 8.75 2.15 2>&1 | tail -3"
# map quality vs ground truth geometry (course.yaml of go1_fake_sim == course_w10.world)
for m in $NAME ${NAME}_clean; do
  docker exec onsite-gazebo bash -c "cd /repo/onsite/ros2_ws/src/go1_fake_sim && python3 -B -m go1_fake_sim.map_compare \
    --world worlds/course.yaml --map $MAPS/$m.yaml --json $OUT/compare_$m.json --png $OUT/compare_$m.png --layout ${CMP_LAYOUT:-none} 2>&1 | tail -2"
done
docker exec onsite-gazebo cat "$OUT/result.json" | python3 -c 'import json,sys; r=json.load(sys.stdin); print({k: r.get(k) for k in ("end_reason","path_length_gt_m","contacts","localization_error_map_vs_gt","odom_drift_end")})'
