#!/bin/bash
# Course run with the optional navigation inputs (tests only):
#   run_options.sh LAYOUT SEED MAPDIR OUT ODOMETRY DEPTH [GOALS]
#     ODOMETRY = driver | lidar   (lidar: sim legged odometry -> /odom_driver without TF,
#                                  go1_nav lidar_odom owns /odom + TF)
#     DEPTH    = true | false     (true: fake_depth + go1_nav depth_obstacles + depth_layer)
# nav_rehearsal drives to GOALS (default: the finish); odom_eval scores /odom and
# /odom_driver against ground truth; CPU of lidar_odom / depth_obstacles from ps.
LAYOUT=$1; SEED=$2; MAPDIR=$3; OUT=$4; ODOM=${5:-driver}; DEPTH=${6:-false}
GOALS=${7:-"[22.7, 0.0, 0.0, 0.0]"}
source /opt/ros/humble/setup.bash
source /tmp/ws/install/setup.bash
TAG=${LAYOUT}_s${SEED}_${ODOM}_depth${DEPTH}
mkdir -p $OUT
WORLD=$(ros2 pkg prefix go1_fake_sim)/share/go1_fake_sim/worlds/course.yaml
SIMODOM=""
[ "$ODOM" = lidar ] && SIMODOM="odom_tf:=false odom_topic:=odom_driver"
ros2 launch go1_fake_sim sim.launch.py layout:=$LAYOUT seed:=$SEED drift:=true $SIMODOM \
  > $OUT/sim_$TAG.log 2>&1 &
sleep 3
if [ "$DEPTH" = true ]; then
  ros2 run go1_fake_sim fake_depth --ros-args -p use_sim_time:=true -p world:=$WORLD \
    -p layout:=$LAYOUT -p seed:=$SEED > $OUT/depth_$TAG.log 2>&1 &
fi
ros2 run go1_fake_sim odom_eval --ros-args -p use_sim_time:=true -p output:=$OUT/odom_$TAG.json \
  > $OUT/odomeval_$TAG.log 2>&1 &
EVAL=$!
ros2 launch go1_nav navigation.launch.py use_sim_time:=true map:=$MAPDIR/course_clean.yaml \
  odometry:=$ODOM depth_obstacles:=$DEPTH > $OUT/nav_$TAG.log 2>&1 &
timeout 900 ros2 run go1_fake_sim nav_rehearsal --ros-args -p use_sim_time:=true \
  -p "goals:=$GOALS" -p output:=$OUT/result_$TAG.json -p label:=$TAG \
  -p landmarks:=$MAPDIR/landmarks.json > $OUT/rehearsal_$TAG.log 2>&1
grep REHEARSAL_RESULT $OUT/rehearsal_$TAG.log | cut -c1-600
# CPU share of one core over the process lifetime
ps -eo times=,etimes=,args= | awk '/lib\/go1_nav\/(lidar_odom|depth_obstacles|scan_filter)/ && !/awk/ \
  {split($3,a,"/"); printf "CPU %s %.1f%%\n", a[length(a)], 100*$1/($2>0?$2:1)}' | tee $OUT/cpu_$TAG.txt
grep -h "ms CPU" $OUT/nav_$TAG.log | tail -2 | cut -c1-300 >> $OUT/cpu_$TAG.txt
kill -INT $EVAL; sleep 2
grep ODOM_EVAL $OUT/odomeval_$TAG.log
pkill -INT -f "lib/go1_|lib/nav2_|ros2 launch"; sleep 5
pkill -9 -f "lib/go1_|lib/nav2_|ros2 launch" 2>/dev/null; sleep 1
echo OPTIONS_DONE $TAG
