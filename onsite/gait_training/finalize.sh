#!/usr/bin/env bash
# Run inside a container with /repo and /runs mounted, after training has stopped (3 CPUs):
#   bash /repo/onsite/gait_training/finalize.sh [RUN] [WORKERS] [SEEDS]
# 1) scores checkpoints not yet scored (select suite, seeds 5100+, runtime mirror),
# 2) evaluates WTW / residual_8h / residual_onsite on the full on-site suite (report seeds 7100+),
# 3) full-chain check through the robot runtime + UDP emulator (onsite/gait/tests/scenario.py),
# 4) regenerates the evidence pack into /runs/evidence.
set -uo pipefail
RUN=${1:-/runs/train_v2}
WORKERS=${2:-3}
SEEDS=${3:-2}
export PYTHONPATH=/runs/pydeps2:/runs/pydeps:${PYTHONPATH:-}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cd /repo/onsite/gait_training
python3 select_checkpoints.py --run "$RUN" --workers "$WORKERS" --include-initial --include-wtw
BEST="$RUN/best_selected.npz"
mkdir -p /runs/evidence /runs/eval
cp "$BEST" /runs/evidence/residual_onsite.npz
python3 scenario_eval.py --policies wtw=none residual_8h=orig "residual_8h_turns=orig@turns" "residual_onsite=$BEST" \
  --suite full --seeds "$SEEDS" --first-seed 7100 --workers "$WORKERS" --out /runs/eval/report.json \
  > /runs/eval/report.log 2>&1
# full chain (runtime -> SDK send_safe -> MuJoCo UDP emulator), same gains, heading_mode track
FC=/runs/fullchain
mkdir -p "$FC"
cd /repo/onsite/gait
export PYTHONPATH=/runs/pydeps_fd
run_fc() {  # name, extra args...
  local name=$1; shift
  timeout 1200 python3 tests/scenario.py --name "$name" --out "$FC" "$@" > "$FC/$name.stdout" 2>&1
  echo "fullchain $name exit=$?"
}
for gains in "45 1.0" "30 0.7"; do
  set -- $gains
  run_fc "pretrained_kp$1" --no-residual --kp "$1" --kd "$2" --set command.heading_mode=track
  run_fc "residual8h_kp$1" --kp "$1" --kd "$2" --residual-scale 0.35 --set command.heading_mode=track
  run_fc "onsite_kp$1" --kp "$1" --kd "$2" --residual-scale 0.35 --set command.heading_mode=track \
    --set "policy.residual_weights=$BEST"
done
run_fc "pretrained_kp45_100hz" --no-residual --kp 45 --kd 1.0 --set command.heading_mode=track \
  --set loop.period_s=0.01 --set loop.policy_decimation=2
run_fc "onsite_kp45_100hz" --kp 45 --kd 1.0 --residual-scale 0.35 --set command.heading_mode=track \
  --set "policy.residual_weights=$BEST" --set loop.period_s=0.01 --set loop.policy_decimation=2
cd /repo/onsite/gait_training
export PYTHONPATH=/runs/pydeps2:/runs/pydeps
python3 make_evidence.py --run "$RUN" --report /runs/eval/report.json --fullchain "$FC" --out /runs/evidence
sha256sum "$BEST" /repo/participant/t3/weights/residual.npz | tee /runs/evidence/weights_sha256.txt
echo "done: /runs/evidence"
