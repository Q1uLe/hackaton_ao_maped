#!/usr/bin/env bash
# Operator rehearsal WITHOUT the robot: 2D simulator + Nav2/AMCL + ArUco + mission in one container,
# RViz2 with our go1.rviz on the desktop. Practise: initial pose, ONE 2D Goal Pose at the finish,
# watch the mission, read the final ArUco list.
#
#   onsite/scripts/operator_rehearsal.sh            # = up: start everything, RViz2 in the foreground
#   onsite/scripts/operator_rehearsal.sh result     # final ArUco list of the last run
#   onsite/scripts/operator_rehearsal.sh status|logs|down
#   onsite/scripts/operator_rehearsal.sh map        # (re)build the simulator map (~15 min, only if none cached)
#   HEADLESS=1 onsite/scripts/operator_rehearsal.sh selftest   # no screen: Xvfb, automatic goal, screenshots
#
# Env: LAYOUT=scored_b (scored_a|scored_b|scored_c), SEED=5, INITIAL="0.0 0.0 0.0" (AMCL start pose given to
#      AMCL; set e.g. "0.5 0.3 0.4" to practise correcting it with 2D Pose Estimate), ENABLE_BAG=false,
#      OPERATOR_DATA (map cache, results; default /srv/samvel-work/runs/operator), OPERATOR_CPUS/OPERATOR_MEM
#      (default per container), STACK_CPUS, RVIZ_CPUS (override per container; selftest on a shared machine:
#      STACK_CPUS=1.3 RVIZ_CPUS=0.5 XVFB_CPUS=0.2 keeps the total at 2 cores).
#
# Network isolation: the stack container runs with --network none (only loopback exists), CycloneDDS is
# pinned to "lo" (docker/operator/cyclonedds_loopback.xml), RViz2 joins the SAME network namespace. No DDS
# packet can reach the Wi-Fi/robot network. ROS_DOMAIN_ID is irrelevant here (default 64).
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../docker/operator" && pwd)/run_lib.sh"

CMD="${1:-up}"
export GO1_BUILD_WS=1     # always rehearse the current code of the repo (built into tmpfs at start)
STACK="$OPERATOR_PREFIX-stack"; RVIZ="$OPERATOR_PREFIX-rviz"; XVFB="$OPERATOR_PREFIX-xvfb"
MAPDIR="$OPERATOR_DATA/map"
OUT="$OPERATOR_DATA/rehearsal"
XVFB_IMAGE="${XVFB_IMAGE:-registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0}"
DDS=(-e CYCLONEDDS_URI=file:///repo/onsite/docker/operator/cyclonedds_loopback.xml -e ROS_DOMAIN_ID="${REHEARSAL_DOMAIN_ID:-64}")

down() { docker rm -f "$RVIZ" "$STACK" "$XVFB" >/dev/null 2>&1 || true; }

ensure_map() {
    if [ -f "$MAPDIR/course_clean.yaml" ] && [ -f "$MAPDIR/landmarks.json" ]; then
        info "map: $MAPDIR/course_clean.yaml (cached)"; return
    fi
    info "no cached map in $MAPDIR: mapping run in the simulator (scripted operator, ~10-20 min) ..."
    mkdir -p "$MAPDIR"; select_image
    docker run --rm --name "$OPERATOR_PREFIX-mapping" --network none "${IMG_ARGS[@]}" "${DDS[@]}" \
        -v "$MAPDIR:/out" "$IMG" /opt/go1/entrypoint_live.sh \
        bash /repo/onsite/ros2_ws/src/go1_fake_sim/scripts/run_mapping.sh /out
    [ -f "$MAPDIR/course_clean.yaml" ] || die "mapping failed, see $MAPDIR/*.log"
    rm -f "$MAPDIR"/course.posegraph "$MAPDIR"/course.data
}

# start_stack NETWORK_ARG AUTO_GOAL
start_stack() {
    select_image
    rm -rf "$OUT"; mkdir -p "$OUT"
    info "starting the simulator stack ($STACK, layout ${LAYOUT:-scored_b}) ..."
    docker run -d --name "$STACK" "$1" "${IMG_ARGS[@]}" "${DDS[@]}" \
        -e LAYOUT="${LAYOUT:-scored_b}" -e SEED="${SEED:-5}" -e INITIAL="${INITIAL:-0.0 0.0 0.0}" \
        -e ENABLE_BAG="${ENABLE_BAG:-false}" -e AUTO_GOAL="$2" \
        -v "$MAPDIR:/map:ro" -v "$OUT:/out" --cpus "${STACK_CPUS:-$OPERATOR_CPUS}" "$IMG" \
        -c 'bash /opt/go1/entrypoint_live.sh bash /repo/onsite/docker/operator/rehearsal_stack.sh > /out/stack.log 2>&1' >/dev/null
    for _ in $(seq 1 120); do
        grep -q "\[stack\] started" "$OUT/stack.log" 2>/dev/null && break
        if grep -q "BUILD FAILED" "$OUT/stack.log" 2>/dev/null || ! docker ps -q -f name="^$STACK$" | grep -q .; then
            cat "$OUT/stack.log" 2>/dev/null; die "stack failed to start"
        fi
        sleep 2
    done
    info "stack is up (logs: $OUT)"
}

# rviz_run DOCKER_RUN_EXTRA... -- command ; RViz2 shares the stack's network namespace
rviz_args() {
    select_image
    RVIZ_ARGS=(--name "$RVIZ" --network "container:$1" "${IMG_ARGS[@]}" "${DDS[@]}" -v "$OUT:/out"
               --cpus "${RVIZ_CPUS:-$OPERATOR_CPUS}" --memory "${RVIZ_MEM:-2g}")
}

print_help() {
    cat <<EOF

===================== REHEARSAL (simulator, no robot) =====================
 In RViz2:
  1. Check: map (grey), red scan on the walls, green AMCL particles compact around the robot,
     both costmaps, three camera panels on the left (ArUco debug images), mission text above the robot.
  2. If the scan does not match the walls: "2D Pose Estimate" -> click at the robot, drag along its heading.
  3. "2D Goal Pose": click at the FINISH (east end of the course, right of the central room), drag
     to set the final heading. ONE click only, then hands off (as in the scored attempt).
  4. Watch: blue planned path (/plan), costmaps, mission text (state, item, unique_ids).
  5. When the mission text shows DONE: close RViz2, then
        $0 result      # final list of unique ArUco IDs
 Stop everything: close RViz2 (the stack is stopped too) or  $0 down
===========================================================================
EOF
}

case "$CMD" in
up)
    docker_ok; x11_args; ensure_map; down
    trap down EXIT
    start_stack --network=none 0
    print_help
    rviz_args "$STACK"
    info "starting RViz2 on DISPLAY=$DISPLAY (first start builds the workspace, ~1 min) ..."
    docker run --rm "${RVIZ_ARGS[@]}" "${X_ARGS[@]}" "$IMG" /opt/go1/entrypoint_live.sh \
        ros2 launch go1_nav rviz.launch.py use_sim_time:=true || true
    info "RViz2 closed. Result of this run:"; "$0" result || true
    ;;
selftest)
    # Headless proof for agents without a screen: Xvfb in its own container (network none); the stack and
    # RViz2 join its network namespace (Xvfb's abstract X socket + loopback DDS). Automatic goal at the finish.
    docker_ok; ensure_map; down
    trap down EXIT
    docker run -d --pull never --name "$XVFB" --network none -u 0 --tmpfs /tmp --log-driver none --cpus "${XVFB_CPUS:-0.2}" --memory 512m \
        --entrypoint Xvfb "$XVFB_IMAGE" :99 -screen 0 1600x1000x24 -nolisten tcp >/dev/null
    start_stack "--network=container:$XVFB" 1
    rviz_args "$XVFB"
    docker run -d "${RVIZ_ARGS[@]}" -e DISPLAY=:99 "$IMG" -c \
        'bash /opt/go1/entrypoint_live.sh ros2 launch go1_nav rviz.launch.py use_sim_time:=true > /out/rviz.log 2>&1' >/dev/null
    shot() {  # xwd from the Xvfb container -> PNG via OpenCV in the stack container
        docker exec "$XVFB" sh -c 'xwd -root -silent -display :99' > "$OUT/$1.xwd" 2>/dev/null || return 0
        docker exec "$STACK" python3 /repo/onsite/docker/operator/xwd2png.py "/out/$1.png" < "$OUT/$1.xwd" || true
        rm -f "$OUT/$1.xwd"
    }
    T0=$(date +%s)
    sleep "${SHOT1_AT:-75}"; shot before_goal
    docker exec -e GO1_BUILD_WS=0 -e GO1_WS=/tmp/ws/install "$STACK" bash /opt/go1/entrypoint_live.sh ros2 topic list --no-daemon --spin-time 3 > "$OUT/topics.txt" 2>/dev/null || true
    for _ in $(seq 1 90); do
        grep -q "AUTO_GOAL done" "$OUT/stack.log" && break
        [ $(( $(date +%s) - T0 )) -ge "${SHOT2_AT:-170}" ] && [ ! -f "$OUT/during.png" ] && shot during
        sleep 10
    done
    shot after_mission
    grep -E "MISSION_RESULT" "$OUT/rehearsal.log" | cut -c1-600 || true
    info "RViz2 log: $OUT/rviz.log ; screenshots: $OUT/*.png"
    grep -iE "error|warn|fail|could not|unable" "$OUT/rviz.log" | sort | uniq -c | sort -rn | head -30 || true
    ;;
result)
    f=$(ls -t "$OUT"/results/*/aruco_ids.json 2>/dev/null | head -1 || true)
    [ -n "$f" ] || die "no result yet in $OUT/results (mission not finished?)"
    echo "file: $f"; cat "$f"; echo
    ;;
status)
    docker ps -a --filter "name=$OPERATOR_PREFIX" --format "table {{.Names}}\t{{.Status}}"
    tail -3 "$OUT/stack.log" 2>/dev/null || true
    ;;
logs)
    ls -la "$OUT"; tail -20 "$OUT/stack.log" "$OUT/bringup.log" 2>/dev/null || true
    ;;
map) docker_ok; ensure_map ;;
down) down; info "stopped" ;;
*) sed -n '2,20p' "$0"; exit 1 ;;
esac
