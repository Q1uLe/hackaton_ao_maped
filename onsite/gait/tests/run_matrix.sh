#!/bin/bash
# Scenario matrix (policy x gains) + fault injection. Usage: bash tests/run_matrix.sh /runs/matrix
set -u
OUT=${1:-/runs/matrix}
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
for res in pretrained residual; do
  for gains in "45 1.0" "20 0.5"; do
    set -- $gains
    extra=""; [ "$res" = pretrained ] && extra="--no-residual"
    name="${res}_kp$1_kd$2"
    timeout 900 python3 tests/scenario.py --name "$name" --kp "$1" --kd "$2" $extra --out "$OUT" > "$OUT/$name.stdout" 2>&1
    echo "$name exit=$?"
  done
done
timeout 1500 python3 tests/faults.py --out "$OUT/faults" > "$OUT/faults.stdout" 2>&1
echo "faults exit=$?"
