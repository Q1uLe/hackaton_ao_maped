#!/usr/bin/env bash
# Run the head image on the head Jetson (host network, devices, one data directory).
#
#   scripts/run_head.sh check                          self-check (no motion)
#   scripts/run_head.sh shell                          shell (exec into the running container if there is one)
#   scripts/run_head.sh robot mode:=stock enable_motion:=true
#   scripts/run_head.sh mapping enable_motion:=true
#   scripts/run_head.sh navigation map:=/data/maps/poligon.yaml route:=/data/routes/route.yaml bag_name:=scored_1 enable_motion:=true
#   scripts/run_head.sh task1 enable_motion:=true
#   scripts/run_head.sh sensors | bag | launch <pkg> <file> [args] | <any command>
#   scripts/run_head.sh down | logs | status
#
# Environment (all optional except ROS_DOMAIN_ID):
#   ROS_DOMAIN_ID        assigned by the organisers
#   HEAD_IMAGE           image to run (default from config/robot.env)
#   GO1_HOST_DATA_DIR    host directory with maps/ bags/ results/ routes/  (mounted to /data)
#   GO1_ROBOT_IFACE, GO1_TEAM_IFACE   DDS interfaces; empty = detected in the container
#   GO1_OPERATOR_IP      operator laptop IP (unicast DDS discovery)
#   RUN_AS=root|host     root (default): needed for RealSense via libusb. host: files in data dir belong to you
#   DETACH=1             run in the background (docker logs -f go1-head)
#   EXTRA_DOCKER_ARGS    appended to docker run, e.g. "-v $PWD/gait:/opt/go1/gait" for live gait edits
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

NAME="${CONTAINER_NAME:-go1-head}"
DOCKER="$(docker_cmd)"
cmd="${1:-shell}"

case "$cmd" in
    down)   $DOCKER stop "$NAME" >/dev/null 2>&1 && info "stopped $NAME" || info "$NAME is not running"; exit 0;;
    logs)   exec $DOCKER logs -f --tail 100 "$NAME";;
    status) $DOCKER ps -a --filter "name=^${NAME}$" --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}'; exit 0;;
esac

if [ "$cmd" = "shell" ] && $DOCKER ps --format '{{.Names}}' | grep -qx "$NAME"; then
    info "container $NAME is running: opening a root shell in it"
    exec $DOCKER exec -it -e KEEP_ROOT=1 -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-}" "$NAME" /opt/go1/entrypoint.sh shell
fi

if [ "$cmd" != "check" ] && [ "$cmd" != "shell" ]; then require_domain; fi

DATA="$GO1_HOST_DATA_DIR"
mkdir -p "$DATA"/maps "$DATA"/bags "$DATA"/results "$DATA"/routes

# Long-running launches get the fixed name (one at a time); one-off commands and shells do not.
case "$cmd" in
    sensors|robot|mapping|navigation|task1|task2|bag|launch)
        if $DOCKER ps -a --format '{{.Names}}' | grep -qx "$NAME"; then
            die "container $NAME already exists. Stop it first: scripts/run_head.sh down  (or: $DOCKER rm -f $NAME)"
        fi
        NAME_ARGS=(--rm --name "$NAME");;
    *)  NAME_ARGS=(--rm);;
esac

if [ "${RUN_AS:-root}" = "host" ]; then uid="$(id -u)"; gid="$(id -g)"; else uid=0; gid=0; fi

args=(run ${NAME_ARGS[@]+"${NAME_ARGS[@]}"} --init
      --network host --ipc host --privileged
      -v /dev:/dev
      -v "$DATA":/data
      -e "HOST_UID=$uid" -e "HOST_GID=$gid"
      -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-}"
      -e "GO1_ROBOT_IFACE=${GO1_ROBOT_IFACE:-}" -e "GO1_TEAM_IFACE=${GO1_TEAM_IFACE:-}"
      -e "GO1_OPERATOR_IP=${GO1_OPERATOR_IP:-}"
      -e "GO1_BODY_NANO_1=$GO1_BODY_NANO_1" -e "GO1_BODY_NANO_2=$GO1_BODY_NANO_2"
      -e "TZ=${TZ:-UTC}")
# an explicit CYCLONEDDS_URI from the host wins over the image default
if [ -n "${CYCLONEDDS_URI:-}" ]; then args+=(-e "CYCLONEDDS_URI=$CYCLONEDDS_URI"); fi

if [ "${DETACH:-0}" = "1" ]; then args+=(-d); elif [ -t 0 ]; then args+=(-it); fi
if [ "$cmd" = "shell" ]; then args+=(-it); fi

# shellcheck disable=SC2086
exec $DOCKER "${args[@]}" ${EXTRA_DOCKER_ARGS:-} "$HEAD_IMAGE" "$@"
