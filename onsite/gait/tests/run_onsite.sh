#!/bin/bash
# On-site policy matrix (tick-locked emulator, full UDP + FreeDog chain). Two runs in parallel.
OUT=${1:-/runs/onsite}
mkdir -p "$OUT"; cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
TEAM="--v 0.6 --w-turn 0.55 --v-arc 0.525 --w-arc 0.15 --turn-mode visual"
LOW="--v 0.4 --w-turn 0.5 --w-arc 0.105 --turn-mode visual"
G45="--kp 45 --kd 1.0"; G20="--kp 20 --kd 0.5"
PAY="--emu=--payload-kg=3 --emu=--strength=0.85 --emu=--noise=1"
jobs_list=(
  "pre_team_kp45|--policy pretrained $G45 $TEAM"
  "pre_low_kp45|--policy pretrained $G45 $LOW"
  "onsite_team_kp45_off|--policy onsite $G45 $TEAM --set command.heading_mode=\"off\""
  "onsite_team_kp45_turns|--policy onsite $G45 $TEAM --set command.heading_mode=\"turns\""
  "onsite_team_kp45_track|--policy onsite $G45 $TEAM --set command.heading_mode=\"track\""
  "onsite_low_kp45_off|--policy onsite $G45 $LOW --set command.heading_mode=\"off\""
  "onsite_low_kp45_turns|--policy onsite $G45 $LOW --set command.heading_mode=\"turns\""
  "t3_team_kp45_turns|--policy t3 $G45 $TEAM --set command.heading_mode=\"turns\""
  "onsite_team_kp20_off|--policy onsite $G20 $TEAM --set command.heading_mode=\"off\""
  "pre_team_kp20|--policy pretrained $G20 $TEAM"
)
[ -n "$ONLY" ] && jobs_list=("${jobs_list[@]:$ONLY}")
i=0
for job in "${jobs_list[@]}"; do
  name=${job%%|*}; args=${job#*|}
  eval "timeout 1200 python3 tests/scenario.py --name $name --out $OUT --port-offset $((i % 2 * 200)) $args" \
    > "$OUT/$name.stdout" 2>&1 &
  i=$((i + 1))
  if (( i % 2 == 0 )); then wait; fi
done
wait
echo ALLDONE
