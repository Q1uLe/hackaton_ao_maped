#!/bin/bash
# Entrypoint of the head image (runs after the base image's /ros2_custom_entrypoint.sh, which maps the
# user and then execs this script).
#
#   docker run ... <image> [mode] [launch arguments]
#
# modes:
#   shell (default) | bash    interactive shell with the full environment
#   sensors | robot | mapping | navigation | task1 | task2 | bag
#                             ros2 launch go1_bringup <mode>.launch.py <arguments>
#   launch <pkg> <file> ...   plain ros2 launch
#   check                     self-check of the image and the environment (no motion, no commands)
#   anything else             executed as a command, e.g.  ros2 topic list
set -e

# shellcheck disable=SC1091
source /opt/go1/env.sh

mkdir -p "$GO1_DATA_DIR"/maps "$GO1_DATA_DIR"/bags "$GO1_DATA_DIR"/results "$GO1_DATA_DIR"/routes 2>/dev/null || \
    echo "[go1] WARNING: cannot create directories in $GO1_DATA_DIR (volume owned by another user?)" >&2

need_domain() {
    if [ -z "${ROS_DOMAIN_ID:-}" ]; then
        echo "[go1] ERROR: ROS_DOMAIN_ID is not set (the organisers assign it). Refusing to start." >&2
        exit 2
    fi
}

banner() {
    echo "[go1] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>} RMW=${RMW_IMPLEMENTATION} DATA=${GO1_DATA_DIR}"
    echo "[go1] DDS interfaces: robot=${GO1_ROBOT_IFACE:-<none found>} team=${GO1_TEAM_IFACE:-<none found>}"
    echo "[go1] CYCLONEDDS_URI=${CYCLONEDDS_URI}"
    if [ -z "${GO1_ROBOT_IFACE}" ]; then echo "[go1] WARNING: no interface in 192.168.123.0/24 (robot LAN)" >&2; fi
    if [ -z "${GO1_TEAM_IFACE}" ]; then echo "[go1] WARNING: no interface in 10.10.0.0/16 (team VLAN)" >&2; fi
}

mode="${1:-shell}"
case "$mode" in
    shell|bash)
        banner
        exec bash
        ;;
    sensors|robot|mapping|navigation|task1|task2|bag)
        shift
        need_domain
        banner
        exec ros2 launch go1_bringup "${mode}.launch.py" "$@"
        ;;
    launch)
        shift
        need_domain
        banner
        exec ros2 launch "$@"
        ;;
    check)
        shift
        exec /opt/go1/check.sh "$@"
        ;;
    *)
        exec "$@"
        ;;
esac
