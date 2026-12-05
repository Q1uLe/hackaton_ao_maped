#!/usr/bin/env bash
# Re-run the RL gait checks (no robot): unit tests, the Task 1 scenario through the whole chain
# (runtime -> SDK send_safe -> MuJoCo emulator), fault injection, and the ROS bridge tests.
# Runs inside the dev container with the repository at /repo:
#   docker exec <container> bash -lc "/repo/onsite/scripts/dev/verify_gait.sh /runs/gait"
set -o pipefail
source /opt/ros/humble/setup.bash
export PYTHONDONTWRITEBYTECODE=1
OUT=${1:-/tmp/verify_gait}
mkdir -p "$OUT"
WHEEL=https://github.com/Urika000/free-dog-unitree-safety/releases/download/v0.1.0-beta.3/free_dog_unitree_safety-0.1.0b3-cp310-cp310-linux_$(uname -m).whl
if ! python3 -c "import robot_interface, ucl.go1" 2>/dev/null; then
  for i in 1 2 3 4 5; do pip3 install --user -q "$WHEEL" && break; sleep 5; done
fi
cd /repo/onsite/gait || exit 1
fail=0

echo "== unit tests"
python3 -m unittest discover -s tests -p "test_*.py" 2>&1 | tail -4 || fail=1

echo "== scenario: pretrained policy, gains 45/1.0"
python3 tests/scenario.py --name verify_pretrained --no-residual --kp 45 --kd 1.0 --out "$OUT/scenario" 2>&1 | tail -25 || fail=1

echo "== fault injection"
python3 tests/faults.py --out "$OUT/faults" 2>&1 | tail -20 || fail=1

echo "== ROS bridge"
PKGS=go1_gait_bridge WS=/tmp/ws_gait bash /repo/onsite/scripts/dev/run_all_tests.sh 2>&1 | tail -6 || fail=1

echo "== results"
ls "$OUT"/scenario "$OUT"/faults 2>/dev/null
echo "verify_gait exit=$fail"
exit $fail
