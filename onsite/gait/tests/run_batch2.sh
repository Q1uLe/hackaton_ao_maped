#!/bin/bash
# Heading-mode variants for the residual, 100 Hz Jetson profile, re-run of fixed fault cases.
OUT=${1:-/runs/batch2}
mkdir -p "$OUT"; cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
for mode in off hold; do
  timeout 900 python3 tests/scenario.py --name residual_kp45_heading_$mode --kp 45 --kd 1.0 \
    --set "command.heading_mode=\"$mode\"" --out "$OUT" > "$OUT/res_$mode.stdout" 2>&1; echo "residual heading=$mode exit=$?"
done
timeout 900 python3 tests/scenario.py --name pretrained_kp45_100hz --no-residual --kp 45 --kd 1.0 \
  --set loop.period_s=0.01 --set loop.policy_decimation=2 --set sdk.state_timeout=0.03 --set sdk.command_timeout=0.03 \
  --set sdk.resync_after_s=0.03 --set sdk.resync_min_interval_s=0.05 --set loop.spin_s=0 \
  --emu=--dt=0.01 --emu=--substeps=5 --out "$OUT" > "$OUT/100hz.stdout" 2>&1; echo "100hz exit=$?"
timeout 900 python3 tests/scenario.py --name pretrained_kp45_payload3_strength085_noise --no-residual --kp 45 --kd 1.0 \
  --emu=--payload-kg=3 --emu=--strength=0.85 --emu=--noise=1 --out "$OUT" > "$OUT/robust.stdout" 2>&1; echo "robust exit=$?"
timeout 900 python3 tests/faults.py --out "$OUT/faults" --only command_timeout --only baseline_straight > "$OUT/faults.stdout" 2>&1; echo "faults exit=$?"
echo ALLDONE
