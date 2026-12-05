#!/usr/bin/env bash
# Re-run the Task 2 rehearsal in the 2D simulator (no robot): unit tests, mapping, then the full stack
# through go1_bringup (Nav2 + ArUco + mission + bag) and one more mission run on another obstacle layout.
# Runs inside the dev container with the repository at /repo and an output directory, for example:
#   docker exec <container> bash -lc "/repo/onsite/scripts/dev/verify_nav.sh /runs/nav_verify"
set -o pipefail
source /opt/ros/humble/setup.bash
export PYTHONDONTWRITEBYTECODE=1
OUT=${1:-/tmp/verify_nav}
S=/repo/onsite/ros2_ws/src/go1_fake_sim/scripts
mkdir -p "$OUT"

echo "== unit tests"
PKGS="go1_nav go1_fake_sim go1_mission go1_aruco go1_bringup" WS=/tmp/ws_tests bash /repo/onsite/scripts/dev/run_all_tests.sh 2>&1 | sed -n '/===== SUMMARY/,$p'

echo "== build for the rehearsal"
bash "$S/build.sh" 2>&1 | tail -2

echo "== mapping rehearsal (scripted operator, slam_toolbox, save, clean)"
bash "$S/run_mapping.sh" "$OUT/mapping" 1.5 0 0.004 2>&1 | tail -6

echo "== full stack through go1_bringup, layout scored_b"
bash "$S/run_bringup.sh" "$OUT/mapping" "$OUT/bringup" 2>&1 | tail -4
echo "-- /cmd_vel endpoints"; cat "$OUT/bringup/cmd_vel_info.txt" 2>/dev/null | paste - - | head -6
echo "-- bag"; grep -E "Duration|Bag size|Messages" "$OUT/bringup/bag_info.txt" 2>/dev/null | head -4

echo "== mission on another layout (scored_a)"
bash "$S/run_mission.sh" scored_a 1 "$OUT/mapping" "$OUT/mission" 0.004 2>&1 | tail -4

echo "== result files"
ls "$OUT"/bringup/result.json "$OUT"/mission 2>/dev/null | head
rm -rf "$OUT"/bringup/bags
echo "verify_nav finished"
