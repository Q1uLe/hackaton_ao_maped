#!/bin/bash
# Scored-run rehearsal: sim (layout, seed, drift) + navigation.launch.py with MAP,
# then nav_rehearsal sends GOALS. Usage:
#   run_scored.sh LAYOUT SEED MAP OUTDIR [GOALS] [RTF] [PARAMS_FILE]
set +u
LAYOUT=$1; SEED=$2; MAP=$3; OUT=$4
GOALS=${5:-"[22.7, 0.0, 0.0, 0.0]"}
RTF=${6:-1.0}
PARAMS=${7:-}
YAW_BIAS=${8:-0.004}
LANDMARKS=${LANDMARKS:-$(dirname $MAP)/landmarks.json}
source /opt/ros/humble/setup.bash
source /tmp/ws/install/setup.bash
mkdir -p "$OUT"
TAG=${LAYOUT}_s${SEED}
SHARE=$(ros2 pkg prefix go1_fake_sim)/share/go1_fake_sim
EXTRA=""
[ -n "$PARAMS" ] && EXTRA="params_file:=$PARAMS"
ros2 launch go1_fake_sim sim.launch.py layout:=$LAYOUT seed:=$SEED drift:=true \
  real_time_factor:=$RTF yaw_bias:=$YAW_BIAS > "$OUT/sim_$TAG.log" 2>&1 &
SIM=$!
sleep 3
ros2 launch go1_nav navigation.launch.py use_sim_time:=true map:=$MAP $EXTRA \
  > "$OUT/nav_$TAG.log" 2>&1 &
NAV=$!
timeout 1500 ros2 run go1_fake_sim nav_rehearsal --ros-args -p use_sim_time:=true \
  -p "goals:=$GOALS" -p output:=$OUT/result_$TAG.json -p label:=$TAG -p landmarks:=$LANDMARKS \
  > "$OUT/rehearsal_$TAG.log" 2>&1
grep REHEARSAL_RESULT "$OUT/rehearsal_$TAG.log" | cut -c1-600
kill -INT $NAV $SIM 2>/dev/null; sleep 4
kill -9 $NAV $SIM 2>/dev/null
pkill -9 -f "lib/go1_nav/|lib/nav2_|lib/go1_fake_sim/fake_sim" 2>/dev/null
sleep 1
