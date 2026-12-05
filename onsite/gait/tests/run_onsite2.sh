#!/bin/bash
# Matrix 2: on-site preset with the team-evaluator-compatible runtime settings
# (config/policy_onsite.json: team STAND pose, step commands, stop -> STAND, heading off).
OUT=${1:-/runs/onsite2}
mkdir -p "$OUT"; cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
TEAM="--v 0.6 --w-turn 0.55 --v-arc 0.525 --w-arc 0.15 --turn-mode visual --turn-lead-s 0"
LOW="--v 0.4 --w-turn 0.5 --v-arc 0.4 --w-arc 0.105 --turn-mode visual --turn-lead-s 0"
G45="--kp 45 --kd 1.0"; G20="--kp 20 --kd 0.5"
PAY="--emu=--payload-kg=3 --emu=--strength=0.85 --emu=--noise=1"
jobs_list=(
  "onsite_team_kp45|--policy onsite $G45 $TEAM"
  "onsite_team_kp45_turns|--policy onsite $G45 $TEAM --set command.heading_mode=\"turns\" --turn-mode timed"
  "onsite_low_kp45|--policy onsite $G45 $LOW"
  "onsite_team_kp20|--policy onsite $G20 $TEAM"
  "onsite_team_kp45_100hz|--policy onsite $G45 $TEAM --config config/jetson_100hz.json --emu=--dt=0.01 --emu=--substeps=5"
  "onsite_team_kp45_payload|--policy onsite $G45 $TEAM $PAY"
  "pre_team_kp45_timed|--policy pretrained $G45 --v 0.6 --w-turn 0.55 --v-arc 0.525 --w-arc 0.15 --turn-mode timed"
  "pre_low_kp45_timed|--policy pretrained $G45 --v 0.4 --w-turn 0.5 --v-arc 0.4 --w-arc 0.105 --turn-mode timed"
  "t3_team_kp45_off|--policy t3 $G45 $TEAM --set command.heading_mode=\"off\""
  "pre_team_kp20_timed|--policy pretrained $G20 --v 0.6 --w-turn 0.55 --v-arc 0.525 --w-arc 0.15 --turn-mode timed"
)
[ -n "$ONLY" ] && jobs_list=("${jobs_list[@]:$ONLY}")
i=0
for job in "${jobs_list[@]}"; do
  name=${job%%|*}; args=${job#*|}
  eval "timeout 1500 python3 tests/scenario.py --name $name --out $OUT --port-offset $((i % 2 * 200)) $args" \
    > "$OUT/$name.stdout" 2>&1 &
  i=$((i + 1))
  if (( i % 2 == 0 )); then wait; fi
done
wait
echo ALLDONE
