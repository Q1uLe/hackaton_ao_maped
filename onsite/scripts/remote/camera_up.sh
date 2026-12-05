#!/usr/bin/env bash
# Runs ON a body Nano (copied and started by scripts/run_camera.sh through the head Jetson).
#   camera_up.sh up   <camera_name> <image> <domain> <head_robot_ip> <device_node> [extra launch args...]
#   camera_up.sh down | logs | status
# The image (onsite/docker/camera, owner: camera package) takes its configuration from environment
# variables: CAMERA_NAME, DEVICE_NODE, DDS_PEERS, EXTRA_LAUNCH_ARGS, ROS_DOMAIN_ID (see its README).
# Its entrypoint sources ROS and finds the 192.168.123.x interface itself.
set -euo pipefail
action="${1:-status}"; shift || true
NAME=side_camera

DOCKER=docker
docker info >/dev/null 2>&1 || DOCKER="sudo docker"

case "$action" in
    down)   $DOCKER rm -f "$NAME" && echo "removed $NAME"; exit 0;;
    logs)   exec $DOCKER logs -f --tail 100 "$NAME";;
    status) $DOCKER ps -a --filter "name=$NAME" --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}'; hostname; date -u; exit 0;;
    up) ;;
    *) echo "unknown action $action" >&2; exit 2;;
esac

camera="$1"; image="$2"; domain="$3"; head_ip="$4"; device="$5"; shift 5
extra="$*"

$DOCKER rm -f "$NAME" >/dev/null 2>&1 || true
$DOCKER run -d --name "$NAME" --restart unless-stopped \
    --network host --ipc host --privileged -v /dev:/dev \
    -e "CAMERA_NAME=$camera" -e "DEVICE_NODE=$device" -e "ROS_DOMAIN_ID=$domain" \
    -e "DDS_PEERS=$head_ip" -e "EXTRA_LAUNCH_ARGS=$extra" \
    "$image"
echo "started $NAME: $camera, /dev/video$device, domain $domain, DDS peer $head_ip"
sleep 3
$DOCKER ps --filter "name=$NAME" --format '{{.Names}}  {{.Status}}'
$DOCKER logs --tail 15 "$NAME" 2>&1 | sed 's/^/  /'
