#!/usr/bin/env bash
# Operator laptop, REAL ROBOT: RViz2 with our go1.rviz, keyboard teleop, route recorder, ArUco dictionary probe.
# Run it in a terminal INSIDE the desktop session of the laptop (not over plain ssh).
#
#   export ROS_DOMAIN_ID=<given by the organisers>
#   export GO1_LAPTOP_IFACE=<interface with the team VLAN address>     # ip -br -4 addr   (e.g. wlp0s20f3)
#   export GO1_HEAD_IP=10.10.<N>.200                                   # head Jetson in the team VLAN
#   onsite/scripts/operator.sh check          # print the settings, test Docker/display; starts no ROS
#   onsite/scripts/operator.sh rviz           # RViz2 + mission state text marker (go1_nav rviz.launch.py)
#   onsite/scripts/operator.sh teleop         # keyboard -> /cmd_vel (w/s/a/d/q/e, space = stop)
#   onsite/scripts/operator.sh route [FILE]   # route_recorder: Publish Point in RViz2 / keys p,s,u,q -> FILE
#   onsite/scripts/operator.sh probe [TOPIC]  # go1_aruco dict_probe on a compressed image topic
#   onsite/scripts/operator.sh topics         # ros2 topic list (DDS sanity check)
#   onsite/scripts/operator.sh shell          # bash in the same container setup
#   onsite/scripts/operator.sh down           # remove the operator containers
#
# Env (optional): OPERATOR_DATA (routes/probe output; default /srv/samvel-work/runs/operator),
#   OPERATOR_MODE=auto|image|lite, OPERATOR_IMAGE (go1-operator:latest), RVIZ_CONFIG (host path of a .rviz),
#   USE_SIM_TIME=false.
# Containers use --network host (DDS must reach the head Jetson) with CycloneDDS restricted to
# $GO1_LAPTOP_IFACE and unicast peer $GO1_HEAD_IP (onsite/config/cyclonedds_laptop.xml). Nothing here
# talks to the robot except ROS 2 topics; teleop publishes /cmd_vel, which moves the robot only if the
# driver on the Jetson runs with enable_motion:=true.
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../docker/operator" && pwd)/run_lib.sh"

CMD="${1:-help}"; shift || true

need_net_env() {
    [ -n "${ROS_DOMAIN_ID:-}" ]    || die "ROS_DOMAIN_ID is not set (given by the organisers): export ROS_DOMAIN_ID=<n>"
    [ -n "${GO1_LAPTOP_IFACE:-}" ] || die "GO1_LAPTOP_IFACE is not set: export GO1_LAPTOP_IFACE=<iface with the 10.10.N.x address> (ip -br -4 addr)"
    [ -n "${GO1_HEAD_IP:-}" ]      || die "GO1_HEAD_IP is not set: export GO1_HEAD_IP=10.10.<N>.200"
    ip -br -4 addr show dev "$GO1_LAPTOP_IFACE" >/dev/null 2>&1 \
        || die "interface $GO1_LAPTOP_IFACE does not exist here; candidates:
$(ip -br -4 addr | grep -v '^lo ')"
    NET_ARGS=(--network host -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" -e GO1_LAPTOP_IFACE="$GO1_LAPTOP_IFACE"
              -e GO1_HEAD_IP="$GO1_HEAD_IP"
              -v "$ONSITE_DIR/config/cyclonedds_laptop.xml:/opt/go1/cyclonedds_laptop.xml:ro"
              -e CYCLONEDDS_URI=file:///opt/go1/cyclonedds_laptop.xml)
}

run() {  # run NAME INTERACTIVE(0|1) cmd...
    local name="$OPERATOR_PREFIX-$1" it=(); shift
    [ "$1" = "1" ] && it=(-it); shift
    docker rm -f "$name" >/dev/null 2>&1 || true
    docker run --rm "${it[@]}" --name "$name" "${IMG_ARGS[@]}" "${NET_ARGS[@]}" "${EXTRA_ARGS[@]}" \
        "$IMG" /opt/go1/entrypoint_live.sh "$@"
}

EXTRA_ARGS=()
case "$CMD" in
check)
    docker_ok
    echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>} GO1_LAPTOP_IFACE=${GO1_LAPTOP_IFACE:-<unset>} GO1_HEAD_IP=${GO1_HEAD_IP:-<unset>}"
    echo "DISPLAY=${DISPLAY:-<unset>} XAUTHORITY=${XAUTHORITY:-<unset>}"
    select_image; need_net_env; x11_args
    info "OK: settings complete. Next: $0 rviz"
    ;;
rviz)
    docker_ok; need_net_env; x11_args; select_image
    cfg_arg=()
    if [ -n "${RVIZ_CONFIG:-}" ]; then
        [ -f "$RVIZ_CONFIG" ] || die "RVIZ_CONFIG=$RVIZ_CONFIG not found"
        EXTRA_ARGS+=(-v "$(cd "$(dirname "$RVIZ_CONFIG")" && pwd)/$(basename "$RVIZ_CONFIG"):/opt/go1/custom.rviz:ro")
        cfg_arg=(rviz_config:=/opt/go1/custom.rviz)
    fi
    EXTRA_ARGS+=("${X_ARGS[@]}")
    info "RViz2: domain $ROS_DOMAIN_ID via $GO1_LAPTOP_IFACE, head $GO1_HEAD_IP, DISPLAY=$DISPLAY"
    run rviz 0 ros2 launch go1_nav rviz.launch.py use_sim_time:="${USE_SIM_TIME:-false}" "${cfg_arg[@]}"
    ;;
teleop)
    docker_ok; need_net_env; select_image
    [ -t 0 ] || die "teleop needs an interactive terminal"
    info "keyboard teleop -> /cmd_vel (the robot moves only if the Jetson driver has enable_motion:=true)"
    run teleop 1 ros2 run go1_highlevel teleop_keyboard "$@"
    ;;
route)
    docker_ok; need_net_env; select_image
    f="${1:-route_$(date +%Y%m%d_%H%M%S).yaml}"
    mkdir -p "$OPERATOR_DATA/routes"; EXTRA_ARGS+=(-v "$OPERATOR_DATA/routes:/routes")
    info "route recorder -> $OPERATOR_DATA/routes/$(basename "$f")  (RViz2 'Publish Point' adds a goto; keys + Enter: p=pose s=spin u=undo q=quit)"
    run route 1 ros2 run go1_mission route_recorder --ros-args -p output:=/routes/"$(basename "$f")"
    info "copy it to the Jetson: scp $OPERATOR_DATA/routes/$(basename "$f") <head>:/data/routes/route.yaml"
    ;;
probe)
    docker_ok; need_net_env; select_image
    run probe 0 ros2 run go1_aruco dict_probe --topic "${1:-/aruco/debug/camera_left/compressed}" --frames "${2:-10}"
    ;;
topics)
    docker_ok; need_net_env; select_image
    run topics 0 bash -c 'ros2 topic list --no-daemon --spin-time 5'
    ;;
shell)
    docker_ok; need_net_env; select_image
    [ -n "${DISPLAY:-}" ] && x11_args && EXTRA_ARGS+=("${X_ARGS[@]}")
    run shell 1 bash
    ;;
down)
    docker ps -aq --filter "name=$OPERATOR_PREFIX-" | xargs -r docker rm -f
    ;;
*)
    sed -n '2,24p' "$0"; [ "$CMD" = help ] || exit 1
    ;;
esac
