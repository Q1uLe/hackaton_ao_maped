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

echo "== scenario: team on-site policy, gains 45/1.0, team speeds (0.6 / 0.55 / arc 0.525 with 0.15)"
python3 tests/scenario.py --name verify_onsite --policy onsite --kp 45 --kd 1.0 --v 0.6 --w-turn 0.55 \
  --v-arc 0.525 --w-arc 0.15 --turn-mode visual --turn-lead-s 0 --out "$OUT/scenario" 2>&1 | tail -3 || fail=1

echo "== scenario: pretrained policy, gains 45/1.0, low speeds"
python3 tests/scenario.py --name verify_pretrained --policy pretrained --kp 45 --kd 1.0 --out "$OUT/scenario" 2>&1 | tail -3 || fail=1

python3 - "$OUT/scenario" <<'PY'
import glob, json, os, sys
for f in sorted(glob.glob(os.path.join(sys.argv[1], "*.json"))):
    d = json.load(open(f))
    def g(*ks):
        o = d
        for k in ks:
            o = o.get(k, {}) if isinstance(o, dict) else {}
        return o if not isinstance(o, dict) else None
    print("RESULT %s: straight %.2f m, max lateral %s m, in corridor %s; turn %s deg, drift %s m; arc reached line %s; roll rms %s, pitch rms %s deg; falls %s" % (
        os.path.basename(f), g("straight", "distance_m") or 0, g("straight", "max_lateral_m"), g("straight", "in_corridor"),
        g("turn", "angle_deg"), g("turn", "max_drift_m"), g("arc", "reached_start_line"),
        g("stability", "roll", "rms_deg"), g("stability", "pitch", "rms_deg"), d.get("falls")))
PY

echo "== fault injection"
python3 tests/faults.py --out "$OUT/faults" 2>&1 | tail -20 || fail=1

echo "== ROS bridge"
PKGS=go1_gait_bridge WS=/tmp/ws_gait bash /repo/onsite/scripts/dev/run_all_tests.sh 2>&1 | tail -6 || fail=1

echo "== results"
ls "$OUT"/scenario "$OUT"/faults 2>/dev/null
echo "verify_gait exit=$fail"
exit $fail
