#!/bin/bash
# 5+ scored-run rehearsals on the cleaned SLAM map: different layouts/seeds/yaw drift.
#   batch_scored.sh MAP OUTDIR [PARAMS_FILE] [RTF]
MAP=$1; OUT=$2; PARAMS=${3:-}; RTF=${4:-1.0}
S=/repo/onsite/ros2_ws/src/go1_fake_sim/scripts/run_scored.sh
G="[22.7, 0.0, 0.0, 0.0]"
bash $S scored_a 1 $MAP $OUT "$G" $RTF "$PARAMS" 0.004
bash $S scored_b 2 $MAP $OUT "$G" $RTF "$PARAMS" -0.004
bash $S scored_c 3 $MAP $OUT "$G" $RTF "$PARAMS" 0.006
bash $S random 11 $MAP $OUT "$G" $RTF "$PARAMS" -0.006
bash $S random 12 $MAP $OUT "$G" $RTF "$PARAMS" 0.003
bash $S random 13 $MAP $OUT "$G" $RTF "$PARAMS" -0.003
