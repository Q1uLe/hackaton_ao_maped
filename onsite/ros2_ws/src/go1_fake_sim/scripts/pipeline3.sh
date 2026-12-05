#!/bin/bash
# regression after costmap/scan_filter changes (RPP): 3 runs + CPU sample
S=/repo/onsite/ros2_ws/src/go1_fake_sim/scripts
M=/runs/r1_mapping/course_clean.yaml
G="[22.7, 0.0, 0.0, 0.0]"
( sleep 80; ps -eo pcpu,rss,args --sort=-pcpu | grep -E "python3|lib/" | grep -v grep | head -14 \
  | awk '{n=split($3,a,"/"); printf "%5s%% %6.0fMB %s\n", $1, $2/1024, a[n]}' > /runs/r3_cpu.txt ) &
bash $S/run_scored.sh scored_b 2 $M /runs/r3_scored "$G" 1.0 "" -0.004 > /runs/r3_pipeline.log 2>&1
bash $S/run_scored.sh random 11 $M /runs/r3_scored "$G" 1.0 "" -0.006 >> /runs/r3_pipeline.log 2>&1
bash $S/run_scored.sh random 14 $M /runs/r3_scored "$G" 1.0 "" 0.005 >> /runs/r3_pipeline.log 2>&1
bash $S/run_scored.sh random 15 $M /runs/r3_scored "$G" 1.0 "" -0.002 >> /runs/r3_pipeline.log 2>&1
echo PIPELINE_DONE >> /runs/r3_pipeline.log
