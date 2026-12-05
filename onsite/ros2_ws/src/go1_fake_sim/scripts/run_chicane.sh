#!/bin/bash
# Controller A/B on the tight part of the course (tests only): start in the ascending corridor
# (14.8, -1.2, facing north), turn into the final corridor, pass the three baffles (gaps
# 0.65 m) and stop at the finish (22.7, 0, 0). Harsh sim (hard:=true) by default.
#   run_chicane.sh LABEL NAV2_PARAMS SEED MAPDIR OUT [HARD] [ODOMETRY]
LABEL=$1; PARAMS=$2; SEED=$3; MAPDIR=$4; OUT=$5; HARD=${6:-true}; ODOM=${7:-driver}
SIMODOM=""
[ "$ODOM" = lidar ] && SIMODOM="odom_tf:=false odom_topic:=odom_driver"
source /opt/ros/humble/setup.bash
source /tmp/ws/install/setup.bash
TAG=${LABEL}_s${SEED}
mkdir -p $OUT
read IX IY IYAW < <(python3 - $MAPDIR/landmarks.json <<'PY'
import json, math, sys
lms = json.load(open(sys.argv[1]))
x, y, yaw = 14.8, -1.2, math.pi / 2
lm = min(lms, key=lambda m: math.hypot(m['gt'][0] - x, m['gt'][1] - y))
gx, gy, gyaw = lm['gt']; mx, my, myaw = lm['map']
c, s = math.cos(gyaw), math.sin(gyaw)
lx, ly = c * (x - gx) + s * (y - gy), -s * (x - gx) + c * (y - gy)
c, s = math.cos(myaw), math.sin(myaw)
print(f'{mx + c * lx - s * ly:.3f} {my + s * lx + c * ly:.3f} {myaw + yaw - gyaw:.3f}')
PY
)
ros2 launch go1_fake_sim sim.launch.py layout:=training seed:=$SEED drift:=true hard:=$HARD \
  start_x:=14.8 start_y:=-1.2 start_yaw:=1.5708 $SIMODOM > $OUT/sim_$TAG.log 2>&1 &
sleep 3
ros2 launch go1_nav navigation.launch.py use_sim_time:=true map:=$MAPDIR/course_clean.yaml \
  params_file:=$PARAMS odometry:=$ODOM initial_x:=$IX initial_y:=$IY initial_yaw:=$IYAW > $OUT/nav_$TAG.log 2>&1 &
timeout 400 ros2 run go1_fake_sim nav_rehearsal --ros-args -p use_sim_time:=true \
  -p "goals:=[22.7, 0.0, 0.0, 0.0]" -p goal_timeout:=180.0 -p output:=$OUT/result_$TAG.json \
  -p label:=$TAG -p landmarks:=$MAPDIR/landmarks.json > $OUT/rehearsal_$TAG.log 2>&1
python3 - $OUT/result_$TAG.json $OUT/nav_$TAG.log <<'PY'
import json, sys
try:
    r = json.load(open(sys.argv[1]))
except Exception:
    print('CHICANE', sys.argv[1], 'NO RESULT'); sys.exit()
log = open(sys.argv[2], errors='replace').read()
leg = r['legs'][-1]
print('CHICANE ' + json.dumps(dict(
    label=r['label'], nav=leg.get('result'), reached=r['goal_reached'], err_xy=r['final_err_xy'],
    err_yaw=r['final_err_yaw_deg'], collisions=r['collisions'], min_clear=r['min_clearance'],
    t=r['duration'], recoveries=r['recoveries'], stalls=r['stalls_over_3s'],
    collision_ahead=log.count('collision ahead'), patience=log.count('patience exceeded'),
    tick=log.count('tick rate'))))
PY
pkill -INT -f "lib/go1_|lib/nav2_|ros2 launch"; sleep 4
pkill -9 -f "lib/go1_|lib/nav2_|ros2 launch" 2>/dev/null; sleep 1
