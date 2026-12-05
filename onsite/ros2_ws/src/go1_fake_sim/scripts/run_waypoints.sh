#!/bin/bash
# Mission-like run: sequential NavigateToPose through the viewpoints of waypoint_route
# (360 deg Spin at the room viewpoint), layout scored_a, drifting odometry, with the
# bag recorder running (checks record.launch.py and CPU use of the stack).
#   run_waypoints.sh MAP OUTDIR
MAP=$1; OUT=$2
source /opt/ros/humble/setup.bash
source /tmp/ws/install/setup.bash
mkdir -p $OUT
G="[5.5, 1.6, 0.0, 0.0, 5.0, -1.5, 0.0, 1.0, 10.7, -2.4, -1.5708, 0.0, 12.75, -3.8, 0.0, 0.0, 22.7, 0.0, 0.0, 0.0]"
ros2 launch go1_nav record.launch.py dir:=$OUT/bag prefix:=waypoints > $OUT/record.log 2>&1 &
REC=$!
( sleep 90; ps -eo pcpu,rss,args --sort=-pcpu | grep -E "lib/(nav2|go1|slam)" | grep -v grep \
  | awk '{printf "%5s%% %6.0fMB %s\n", $1, $2/1024, $3}' > $OUT/cpu_at_90s.txt ) &
bash /repo/onsite/ros2_ws/src/go1_fake_sim/scripts/run_scored.sh scored_a 7 $MAP $OUT "$G" 1.0 "" 0.004
pkill -INT -f 'ros2 bag record'; sleep 8; kill -INT $REC 2>/dev/null; sleep 2
ros2 bag info $(ls -d $OUT/bag/waypoints_* | tail -1) > $OUT/bag_info.txt 2>&1
head -12 $OUT/bag_info.txt
cat $OUT/cpu_at_90s.txt
