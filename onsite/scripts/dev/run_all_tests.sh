#!/usr/bin/env bash
# Build every on-site ROS package that exists and run its tests. No hardware needed.
# Runs inside a ROS 2 Humble container with the repository mounted at /repo:
#   docker exec <container> bash -lc "/repo/onsite/scripts/dev/run_all_tests.sh"
#   PKGS="go1_mission go1_aruco" .../run_all_tests.sh        only some packages
# Prints one summary line per package and exits non-zero if anything failed.
set -o pipefail   # no `set -u`: the ROS setup files reference unset variables
source /opt/ros/humble/setup.bash
export PYTHONDONTWRITEBYTECODE=1
SRC=/repo/onsite/ros2_ws/src
WS=${WS:-/tmp/ws_all}
WHEEL=https://github.com/Urika000/free-dog-unitree-safety/releases/download/v0.1.0-beta.3/free_dog_unitree_safety-0.1.0b3-cp310-cp310-linux_$(uname -m).whl
ALL="go1_aruco go1_mission go1_highlevel go1_bringup go1_side_camera go1_nav go1_fake_sim go1_gait_bridge"
PKGS=${PKGS:-$ALL}

present=""
for p in $PKGS; do [ -f "$SRC/$p/package.xml" ] && present="$present $p"; done
echo "== packages:$present"

if ! python3 -c "import robot_interface, ucl.go1" 2>/dev/null; then
  echo "== installing the FreeDog SDK wheel"
  for i in 1 2 3 4 5; do pip3 install --user -q "$WHEEL" && break; sleep 5; done
fi
python3 -c "import robot_interface, ucl.go1" 2>/dev/null && echo "== SDK import OK" || echo "== SDK import FAILED (tests that need it will fail)"

mkdir -p "$WS" && cd "$WS"
colcon build --base-paths "$SRC" --build-base "$WS/build" --install-base "$WS/install" \
  --packages-select $present --continue-on-error --event-handlers console_cohesion- \
  --cmake-args -DWITH_UNITREE_SDK=OFF 2>&1 | tail -15
# shellcheck disable=SC1091
source "$WS/install/setup.bash" 2>/dev/null || true

declare -A RESULT
fail=0
for p in $present; do
  if [ ! -d "$WS/install/$p" ]; then RESULT[$p]="BUILD FAILED"; fail=1; continue; fi
  if [ -f "$SRC/$p/CMakeLists.txt" ]; then
    out=$(colcon test --base-paths "$SRC" --build-base "$WS/build" --install-base "$WS/install" \
            --packages-select "$p" --event-handlers console_cohesion- 2>&1 | tail -3)
    res=$(colcon test-result --test-result-base "$WS/build/$p" 2>&1 | tail -1)
    if echo "$res" | grep -qE "0 errors, 0 failures"; then RESULT[$p]="PASS ($res)"; else RESULT[$p]="FAIL ($res)"; fail=1; fi
  elif [ -d "$SRC/$p/test" ] && ls "$SRC/$p"/test/test_*.py >/dev/null 2>&1; then
    out=$(cd "$SRC/$p" && timeout "${TEST_TIMEOUT:-900}" python3 -m pytest -q -p no:cacheprovider test 2>&1 | tail -4)
    last=$(echo "$out" | tail -1)
    if echo "$last" | grep -qE "passed" && ! echo "$last" | grep -qE "failed|error"; then RESULT[$p]="PASS ($last)"; else RESULT[$p]="FAIL ($last)"; fail=1; echo "$out"; fi
  else
    RESULT[$p]="no tests"
  fi
  echo "== $p: ${RESULT[$p]}"
done

echo
echo "===== SUMMARY ====="
for p in $present; do printf '%-18s %s\n' "$p" "${RESULT[$p]}"; done
exit $fail
