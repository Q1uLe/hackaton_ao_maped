#!/bin/bash
# waypoint run (with bag + CPU sample) and DWB comparison on the r1 map
S=/repo/onsite/ros2_ws/src/go1_fake_sim/scripts
M=/runs/r1_mapping/course_clean.yaml
D=/tmp/ws/install/go1_nav/share/go1_nav/config/nav2_dwb.yaml
G="[22.7, 0.0, 0.0, 0.0]"
bash $S/run_waypoints.sh $M /runs/r2_waypoints > /runs/r2_pipeline.log 2>&1
bash $S/run_scored.sh scored_a 1 $M /runs/r2_dwb "$G" 1.0 $D 0.004 >> /runs/r2_pipeline.log 2>&1
bash $S/run_scored.sh scored_b 2 $M /runs/r2_dwb "$G" 1.0 $D -0.004 >> /runs/r2_pipeline.log 2>&1
bash $S/run_scored.sh random 11 $M /runs/r2_dwb "$G" 1.0 $D -0.006 >> /runs/r2_pipeline.log 2>&1
echo PIPELINE_DONE >> /runs/r2_pipeline.log
