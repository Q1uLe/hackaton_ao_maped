#!/bin/bash
# integration rehearsal on three layouts (detached): batch_mission.sh MAPDIR OUT
S=/repo/onsite/ros2_ws/src/go1_fake_sim/scripts
bash $S/run_mission.sh scored_a 1 $1 $2 0.004
bash $S/run_mission.sh scored_b 2 $1 $2 -0.004
bash $S/run_mission.sh scored_c 3 $1 $2 0.006
echo BATCH_DONE
