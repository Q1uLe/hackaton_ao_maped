#!/bin/bash
# Which runtime difference makes the on-site policy behave differently from the team's evaluator?
OUT=${1:-/runs/ablation}; mkdir -p "$OUT"; cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
B="--config config/policy_onsite.json --set policy.kp=45 --set policy.kd=1.0 --set command.heading_mode=\"off\""
NORAMP="--set command.accel=[100,100,100]"
NOLIM="--set limits.joint_margin=0.0 --set limits.max_target_rate=1000"
TSTAND="--set pose.stand=[0,0.8536,-1.7072,0,0.8536,-1.7072,0,0.8536,-1.7072,0,0.8536,-1.7072] --set pose.stand_kd=2.0"
NOBLEND="--set pose.walk_blend_s=0.0"
STOPSTAND="--set command.auto_stand_after_s=0.02 --set command.auto_stand_max_s=0.02"
run() { eval "python3 tests/offline_course.py --seeds 1 2 3 4 --label $1 $B ${@:2}" >> "$OUT/ablation.jsonl" 2>>"$OUT/ablation.err"; }
for job in ${JOBS:-base noramp nolimits team_stand noblend stop_to_stand all base_standing all_standing}; do
  case $job in
    base) run base ;;
    noramp) run noramp $NORAMP ;;
    nolimits) run nolimits $NOLIM ;;
    team_stand) run team_stand $TSTAND ;;
    noblend) run noblend $NOBLEND ;;
    stop_to_stand) run stop_to_stand $STOPSTAND ;;
    all) run all $NORAMP $NOLIM $TSTAND $NOBLEND $STOPSTAND ;;
    base_standing) run base_standing --start standing ;;
    all_standing) run all_standing --start standing $NORAMP $NOLIM $TSTAND $NOBLEND $STOPSTAND ;;
    turns) run turns --set command.heading_mode=\"turns\" ;;
    team_stand_turns) run team_stand_turns $TSTAND --set command.heading_mode=\"turns\" ;;
    team_stand_noramp) run team_stand_noramp $TSTAND $NORAMP ;;
    ts_nb) run ts_nb $TSTAND $NOBLEND ;;
    ts_nb_nr) run ts_nb_nr $TSTAND $NOBLEND $NORAMP ;;
    ts_nb_ss) run ts_nb_ss $TSTAND $NOBLEND $STOPSTAND ;;
    ts_nb_nr_ss) run ts_nb_nr_ss $TSTAND $NOBLEND $NORAMP $STOPSTAND ;;
    ts_nb_nr_ss_turns) run ts_nb_nr_ss_turns $TSTAND $NOBLEND $NORAMP $STOPSTAND --set command.heading_mode=\"turns\" ;;
    ts_nb_ss_fastblend) run ts_nb_ss_fastblend $TSTAND $NOBLEND $STOPSTAND --set pose.stop_blend_s=0.0 ;;
    ts_nb_nr_ss_fb) run ts_nb_nr_ss_fb $TSTAND $NOBLEND $NORAMP $STOPSTAND --set pose.stop_blend_s=0.0 ;;
  esac
done
echo ALLDONE >> "$OUT/ablation.jsonl"
