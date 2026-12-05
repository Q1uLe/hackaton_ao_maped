#!/bin/bash
# Scored-run rehearsal in Gazebo: go1_bringup navigation.launch.py (enable_robot:=false) = go1_nav
# localization on the saved cleaned map + Nav2, go1_aruco, go1_mission (survey route with a spin in the
# central room), bag; gt_monitor plays the operator (ONE /goal_pose at the course finish) and the referee.
#   WORLD_LAYOUT=scored_g CAMS=all bash onsite/gazebo/scripts/sim_up.sh     # fresh simulator first!
#   bash onsite/gazebo/scripts/scored_run.sh                                 # -> /runs/scored_HHMMSS/
# Env: MAP (default /runs/maps/course_clean.yaml), ROUTE, GOAL_X/Y/YAW (22.7 0 0), ODOM (lidar),
#      NAV_PARAMS (Nav2 yaml for A/B, default: go1_bringup as on the robot), ARUCO, BAG, CAMERAS (true/false),
#      TIMEOUT (sim s, 1500), KEEP_BAG=1 to keep the bag (default: only `ros2 bag info` is kept).
set -uo pipefail
cd "$(dirname "$0")/../../.."
IN=onsite/gazebo/scripts/in_stack.sh
TAG=scored_$(date +%H%M%S)
OUT=${OUT:-/runs/$TAG}
MAP=${MAP:-/runs/maps/course_clean.yaml}
ROUTE=${ROUTE:-/repo/onsite/gazebo/config/route_gazebo.yaml}
WORLD=${WORLD:-/runs/worlds/current.world}
docker exec onsite-gazebo mkdir -p "$OUT/results" /runs/bags
bash onsite/gazebo/scripts/stack_stop.sh >/dev/null
df -h / | tail -1
# an empty "nav_params:=" is rejected by ros2 launch: pass it only when set
NP=""; [ -n "${NAV_PARAMS:-}" ] && NP="nav_params:=$NAV_PARAMS"
DOCKER_EXEC_OPTS=-d bash $IN "ros2 launch go1_gazebo_bridge scored.launch.py map:=$MAP route:=$ROUTE \
  results_dir:=$OUT/results bag_dir:=/runs/bags bag_name:=$TAG odom_source:=${ODOM:-lidar} \
  enable_bag:=${BAG:-true} enable_aruco:=${ARUCO:-true} $NP \
  cameras:=${CAMERAS:-true} > $OUT/launch.log 2>&1"
sleep ${WARMUP:-40}
if ! docker exec onsite-gazebo pgrep -f "ros2 launch go1_gazebo_bridge scored" >/dev/null; then
  echo "scored.launch.py is not running:" >&2; docker exec onsite-gazebo tail -5 "$OUT/launch.log" >&2; exit 7
fi
T0=$(date +%s)
bash $IN "ros2 run go1_gazebo_bridge gt_monitor --ros-args -p use_sim_time:=true -p mode:=mission \
  -p goal_x:=${GOAL_X:-22.7} -p goal_y:=${GOAL_Y:-0.0} -p goal_yaw:=${GOAL_YAW:-0.0} -p goal_tolerance:=0.5 \
  -p timeout_s:=${TIMEOUT:-1500.0} -p world_file:=$WORLD -p label:=$TAG -p out_json:=$OUT/result.json \
  > $OUT/monitor.log 2>&1"
echo "monitor finished after $(( $(date +%s) - T0 )) s wall; free disk: $(df -h / | tail -1 | awk '{print $4}')"
bash onsite/gazebo/scripts/stack_stop.sh >/dev/null
bash $IN "ros2 bag info /runs/bags/$TAG > $OUT/bag_info.txt 2>&1; du -sh /runs/bags/$TAG >> $OUT/bag_info.txt"
[ "${BAG:-true}" = true ] && [ "${KEEP_BAG:-0}" != 1 ] && docker exec onsite-gazebo rm -rf "/runs/bags/$TAG"
docker exec onsite-gazebo bash -c "grep -h 'FINAL ARUCO IDS' $OUT/launch.log | tail -1"
docker exec onsite-gazebo cat "$OUT/result.json" | python3 -c '
import json, sys
r = json.load(sys.stdin)
keys = ("end_reason", "goal_reached", "final_distance_to_goal_m", "final_yaw_error_deg", "duration_sim_s",
        "duration_wall_s", "rtf", "path_length_gt_m", "localization_error_map_vs_gt", "odom_drift_end")
for k in keys: print(k, r.get(k))
print("contacts", r["contacts"]["episodes"], r["contacts"]["list"], "min_clearance", r["contacts"]["min_clearance_m"])
a = r["aruco"]; print("aruco correct", a["n_found_correct"], "/", a["n_world"], a["found_correct"], "wrong", a["wrong_ids"], "missed", a["missed"])
print("mission", r["mission"]["final_state"].get("state"), r["mission"]["final_state"].get("skipped"))'
