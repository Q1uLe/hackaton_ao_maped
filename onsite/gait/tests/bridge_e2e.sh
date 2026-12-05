#!/bin/bash
# ROS 2 end-to-end: emulator + `ros2 launch go1_gait_bridge gait.launch.py` + service + /cmd_vel.
# Needs: colcon-built go1_gait_bridge sourced. Usage: bash tests/bridge_e2e.sh /runs/bridge
OUT=${1:-/runs/bridge}; mkdir -p "$OUT"
GAIT=$(cd "$(dirname "$0")/.." && pwd)
export PYTHONDONTWRITEBYTECODE=1
ros2 daemon stop > /dev/null 2>&1; ros2 daemon start > /dev/null 2>&1
python3 "$GAIT/sim/emulator.py" --tick-locked --port 18507 --control-port 18508 --gt-log "$OUT/gt.jsonl" > "$OUT/emu.log" 2>&1 &
EMU=$!
sleep 2
echo '{"sdk": {"peer": ["127.0.0.1", 18507], "local": ["127.0.0.1", 18590]}}' > "$OUT/e2e.json"
ros2 launch go1_gait_bridge gait.launch.py gait_dir:="$GAIT" config:="$OUT/e2e.json" enable_motion:=true \
  runtime_args:="--kp 45 --kd 1.0 --no-residual" > "$OUT/launch.log" 2>&1 &
LAUNCH=$!
sleep 6
timeout 5 ros2 topic echo --once /joint_states sensor_msgs/msg/JointState > "$OUT/joint_states.txt" 2>&1
timeout 5 ros2 topic echo --once /imu/data sensor_msgs/msg/Imu > "$OUT/imu.txt" 2>&1
ros2 service call /gait_bridge/stand_up std_srvs/srv/Trigger > "$OUT/stand_up.txt" 2>&1
sleep 8
timeout 8 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.4}}" > /dev/null 2>&1 &
sleep 5
timeout 5 ros2 topic echo --once /gait_bridge/state std_msgs/msg/String > "$OUT/state_walking.txt" 2>&1
sleep 4
sleep 6
timeout 5 ros2 topic echo --once /gait_bridge/state std_msgs/msg/String > "$OUT/state_after_timeout.txt" 2>&1
ros2 service call /gait_bridge/estop std_srvs/srv/Trigger > "$OUT/estop.txt" 2>&1
sleep 1
timeout 5 ros2 topic echo --once /gait_bridge/state std_msgs/msg/String > "$OUT/state_estop.txt" 2>&1
kill -INT $LAUNCH; sleep 3; kill -INT $EMU; sleep 1
python3 - "$OUT/gt.jsonl" <<'PY'
import json, sys
g = [json.loads(l) for l in open(sys.argv[1])]
print(f"ground truth: max x = {max(s['x'] for s in g):.2f} m, max z = {max(s['z'] for s in g):.3f} m")
PY
for f in joint_states imu stand_up state_walking state_after_timeout estop state_estop; do echo "== $f"; head -c 600 "$OUT/$f.txt"; echo; done
