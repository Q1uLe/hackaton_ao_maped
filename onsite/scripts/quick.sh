#!/usr/bin/env bash
# Fastest way to try things on the robot: NO image build.
# Runs the organisers' base image with this repository mounted. The SDK wheel (and crcmod) are fetched once
# into a host cache directory, SHA256-pinned. Run on the head Jetson, from anywhere in the repository.
#
#   scripts/quick.sh gait [--policy onsite|t3|pretrained] [--kp 45 --kd 1.0] [--enable-motion]   RL gait runtime (Task 1)
#   scripts/quick.sh gait-teleop [--preset team|low]                      its keyboard teleop (2nd terminal)
#   scripts/quick.sh driver [enable_motion:=true]                         stock-gait /cmd_vel driver (Task 2)
#   scripts/quick.sh driver-teleop                                        keyboard teleop for /cmd_vel (2nd terminal)
#   scripts/quick.sh shell                                                shell in the running container (or a new one)
#   scripts/quick.sh down                                                 stop the container
#
# Without --enable-motion / enable_motion:=true NOTHING is sent to the robot: the runtime/driver only wait for telemetry.
# Only ONE of gait / driver may run at a time (low-level and high-level control are mutually exclusive).
#
# Environment:
#   BASE_IMAGE         default registry.lab.home.arpa/base_images/ros2-base-humble-arm64:v1.0.1 (remote copy:
#                      registry.cookcloud.ru/...). If the image is not on the machine it is pulled.
#   ROS_DOMAIN_ID      required for driver / driver-teleop (assigned by the organisers)
#   GO1_CACHE_DIR      default ~/go1-cache (wheel, crcmod, colcon build of go1_highlevel)
#   GO1_HOST_DATA_DIR  default ~/go1_data, mounted as /data
#   GO1_ROBOT_IFACE / GO1_TEAM_IFACE / GO1_OPERATOR_IP   DDS settings (detected if empty), see config/cyclonedds.xml
#   QUICK_NETWORK      docker network, default host (the robot LAN is needed)
#   EXTRA_DOCKER_ARGS  appended to `docker run`, e.g. "--user 1001:1001 --cpus 1"
#   CONTAINER_NAME     default go1-quick
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"      # onsite/
BASE_IMAGE="${BASE_IMAGE:-registry.lab.home.arpa/base_images/ros2-base-humble-arm64:v1.0.1}"
CACHE="${GO1_CACHE_DIR:-$HOME/go1-cache}"
DATA="${GO1_HOST_DATA_DIR:-$HOME/go1_data}"
NAME="${CONTAINER_NAME:-go1-quick}"
NETWORK="${QUICK_NETWORK:-host}"

die() { echo "ERROR: $*" >&2; exit 1; }
usage() { sed -n '2,24p' "${BASH_SOURCE[0]}"; exit 1; }

command -v docker >/dev/null || die "docker is not installed"
if docker info >/dev/null 2>&1; then DOCKER=(docker)
elif sudo -n docker info >/dev/null 2>&1; then DOCKER=(sudo docker)
else die "cannot talk to the Docker daemon (user not in the docker group; try sudo or ask the organisers)"; fi

running() { "${DOCKER[@]}" ps --format '{{.Names}}' | grep -qx "$NAME"; }
tty_flags() { if [ -t 0 ] && [ -t 1 ]; then echo "-it"; else echo "-i"; fi; }

ensure_image() {
    "${DOCKER[@]}" image inspect "$BASE_IMAGE" >/dev/null 2>&1 && return 0
    echo "Base image $BASE_IMAGE is not on this machine, pulling..."
    if ! "${DOCKER[@]}" pull "$BASE_IMAGE"; then
        echo "ERROR: cannot get the base image $BASE_IMAGE." >&2
        echo "  Images present:" >&2; "${DOCKER[@]}" images --format '    {{.Repository}}:{{.Tag}}' | head -15 >&2
        echo "  Options: BASE_IMAGE=registry.cookcloud.ru/base_images/ros2-base-humble-arm64:v1.0.1 (internet) or" >&2
        echo "           BASE_IMAGE=registry.lab.home.arpa/... (local registry; docker login first), or load it from a file:" >&2
        echo "           docker load < ros2-base-humble-arm64.tar   (see scripts/deploy.sh ship)." >&2
        exit 1
    fi
}

iface_with() { ip -o -4 addr show 2>/dev/null | awk -v p="$1" '{split($4,a,"/"); if (index(a[1],p)==1) {print $2; exit}}'; }

start() {  # start <inner args...>
    ensure_image
    mkdir -p "$CACHE" "$DATA"/maps "$DATA"/bags "$DATA"/results "$DATA"/routes
    [ -f "$HERE/gait/go1_gait/run.py" ] || die "$HERE/gait/go1_gait/run.py not found: run this script from the repository (onsite/)"
    "${DOCKER[@]}" rm -f "$NAME" >/dev/null 2>&1 || true
    local robot_if="${GO1_ROBOT_IFACE:-$(iface_with 192.168.123.)}" team_if="${GO1_TEAM_IFACE:-$(iface_with 10.10.)}"
    [ -n "$robot_if" ] || echo "WARNING: no 192.168.123.x address on this host: the robot LAN is not configured (ip -br addr)" >&2
    # seccomp=unconfined: old Docker on JetPack 4.6 breaks Ubuntu 22.04 userland otherwise (clone3/faccessat2).
    # shellcheck disable=SC2086
    exec "${DOCKER[@]}" run --rm $(tty_flags) --init --name "$NAME" --network "$NETWORK" --ipc host \
        --security-opt seccomp=unconfined \
        -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-}" \
        -e GO1_ROBOT_IFACE="$robot_if" -e GO1_TEAM_IFACE="$team_if" -e GO1_OPERATOR_IP="${GO1_OPERATOR_IP:-}" \
        -e GO1_OVERLAY=/cache/ws -e GO1_DATA_DIR=/data -e HOME=/tmp/home -e TZ="${TZ:-UTC}" \
        -v "$HERE/gait":/opt/go1/gait:ro \
        -v "$HERE/ros2_ws/src":/ws/src:ro \
        -v "$HERE/scripts/remote":/opt/go1/scripts:ro \
        -v "$HERE/config":/opt/go1/config:ro \
        -v "$HERE/docker/head/env.sh":/opt/go1/env.sh:ro \
        -v "$CACHE":/cache -v "$DATA":/data \
        ${EXTRA_DOCKER_ARGS:-} \
        --entrypoint bash "$BASE_IMAGE" /opt/go1/scripts/quick_inner.sh "$@"
}

attach() {  # attach <inner args...>: run in the already running container
    running || die "container $NAME is not running: start gait or driver first (scripts/quick.sh gait|driver)"
    # shellcheck disable=SC2046
    exec "${DOCKER[@]}" exec $(tty_flags) "$NAME" bash /opt/go1/scripts/quick_inner.sh "$@"
}

cmd="${1:-}"; shift || true
case "$cmd" in
    driver|driver-teleop)
        [ -n "${ROS_DOMAIN_ID:-}" ] || die "ROS_DOMAIN_ID is not set (assigned by the organisers): export ROS_DOMAIN_ID=<n>"
        if [ "$cmd" = driver ]; then
            running && die "container $NAME is already running (scripts/quick.sh down). Gait runtime and driver must not run together."
            start "$cmd" "$@"
        else attach "$cmd" "$@"; fi;;
    gait)
        running && die "container $NAME is already running (scripts/quick.sh down). Gait runtime and driver must not run together."
        start "$cmd" "$@";;
    gait-teleop) attach "$cmd" "$@";;
    shell) if running; then attach shell; else start shell; fi;;
    down)  "${DOCKER[@]}" stop "$NAME" >/dev/null 2>&1 && echo "stopped $NAME" || echo "$NAME is not running";;
    *) usage;;
esac
