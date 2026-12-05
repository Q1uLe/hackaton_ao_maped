#!/usr/bin/env bash
# Start/stop the side-camera container on a body Nano. The Nanos are reachable only from the robot LAN,
# so the connection goes through the head Jetson (ssh -J). Run this from the head Jetson host
# (JUMP is then ignored: set NO_JUMP=1) or from the operator laptop (HEAD_SSH=user@10.10.N.200).
#
#   scripts/run_camera.sh up left  [device_node] [extra launch args...]   # default device_node 0
#   scripts/run_camera.sh up right [device_node] [extra launch args...]
#   scripts/run_camera.sh up both
#   scripts/run_camera.sh down left|right|both | logs left|right | status
#
# Which Nano has which camera and which /dev/video<N> belongs to it is unknown until checked on the robot:
# CAMERA_LEFT_NANO / CAMERA_RIGHT_NANO in config/robot.env, device_node on the command line.
# The image and its environment variables belong to the camera package: onsite/docker/camera/README.md.
# Before the first start free the cameras from the stock Unitree processes (go1_side_camera/tools/free_camera.sh).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

action="${1:-status}"; shift || true
side="${1:-both}"; shift || true

nano_for()  { case "$1" in left) echo "$CAMERA_LEFT_NANO";; right) echo "$CAMERA_RIGHT_NANO";; *) die "side must be left|right|both";; esac; }

remote() {  # remote <nano> <args to camera_up.sh...>
    local nano="$1"; shift
    ssh_body "$nano" "cat > /tmp/go1_camera_up.sh" < "$SCRIPTS_DIR/remote/camera_up.sh"
    ssh_body "$nano" -t "bash /tmp/go1_camera_up.sh $*"
}

do_side() {
    local s="$1" nano; nano="$(nano_for "$s")"
    case "$action" in
        up)     require_domain
                local device="${DEVICE_NODE:-0}"
                remote "$nano" up "camera_$s" "$CAMERA_IMAGE" "$ROS_DOMAIN_ID" "$HEAD_ROBOT_IP" "$device" "$@";;
        down)   remote "$nano" down;;
        logs)   remote "$nano" logs;;
        status) remote "$nano" status;;
        *) die "unknown action $action";;
    esac
}

if [ "$action" = "up" ] && [ $# -ge 1 ] && [[ "$1" =~ ^[0-9]+$ ]]; then DEVICE_NODE="$1"; shift; fi

if [ "$side" = "both" ]; then
    for s in left right; do do_side "$s" "$@"; done
else
    do_side "$side" "$@"
fi
