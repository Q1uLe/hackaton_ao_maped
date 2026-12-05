#!/bin/bash
# 8 seeded in-process courses per setting for the on-site preset (config/policy_onsite.json).
OUT=${1:-/runs/offline_onsite}; mkdir -p "$OUT"; cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
S="--seeds 1 2 3 4 5 6 7 8 --config config/policy_onsite.json"
K45="--set policy.kp=45 --set policy.kd=1.0"; K20="--set policy.kp=20 --set policy.kd=0.5"
LOW="--v 0.4 --w-turn 0.5 --v-arc 0.4 --w-arc 0.105"
run() { eval "python3 tests/offline_course.py --label $1 $S ${@:2}" >> "$OUT/offline.jsonl" 2>>"$OUT/offline.err"; }
run team_off $K45
run team_turns $K45 --set command.heading_mode=\"turns\"
run low_off $K45 $LOW
run low_turns $K45 $LOW --set command.heading_mode=\"turns\"
run team_off_kp20 $K20
run pre_team_track --config config/policy_pretrained.json $K45 --set command.heading_mode=\"track\"
run t3_team_off --config config/policy_t3.json $K45
echo ALLDONE >> "$OUT/offline.jsonl"
