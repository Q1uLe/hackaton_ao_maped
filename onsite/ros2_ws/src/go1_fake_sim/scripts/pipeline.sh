#!/bin/bash
# Full rehearsal pipeline (detached): mapping -> 6 scored runs (RPP) -> waypoint run.
#   pipeline.sh TAG   (outputs under /runs/TAG_*)
T=${1:-p}
S=/repo/onsite/ros2_ws/src/go1_fake_sim/scripts
bash $S/run_mapping.sh /runs/${T}_mapping 1.5 0 0.004 > /runs/${T}_pipeline.log 2>&1
bash $S/batch_scored.sh /runs/${T}_mapping/course_clean.yaml /runs/${T}_scored >> /runs/${T}_pipeline.log 2>&1
bash $S/run_waypoints.sh /runs/${T}_mapping/course_clean.yaml /runs/${T}_waypoints >> /runs/${T}_pipeline.log 2>&1
echo PIPELINE_DONE >> /runs/${T}_pipeline.log
