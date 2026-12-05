#!/bin/bash
OUT=${1:-/runs/batch3}
mkdir -p "$OUT"; cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
python3 -m unittest discover -s tests -p "test_*.py" > "$OUT/unittest.txt" 2>&1; echo "unittest exit=$?"
for gains in "45 1.0" "20 0.5"; do set -- $gains
  timeout 900 python3 tests/scenario.py --name residual_auto_kp$1_kd$2 --kp $1 --kd $2 --out "$OUT" > "$OUT/res_$1.stdout" 2>&1; echo "residual auto kp$1 exit=$?"
done
timeout 1500 python3 tests/faults.py --out "$OUT/faults" > "$OUT/faults.stdout" 2>&1; echo "faults exit=$?"
echo ALLDONE
