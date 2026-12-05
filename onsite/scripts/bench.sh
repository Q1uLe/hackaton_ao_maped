#!/usr/bin/env bash
# Passive bench recording and offline inspection.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

usage() {
    echo 'Usage: bash scripts/bench.sh record BAG_NAME [SECONDS] | report BAG_NAME [REQUIRED_TOPIC]'
}

mode=${1:---help}
case "$mode" in
    -h|--help) usage; exit 0 ;;
    record|report) [[ $# == 2 || $# == 3 ]] || { usage >&2; exit 2; } ;;
    *) usage >&2; exit 2 ;;
esac
bag=$2
[[ "$bag" =~ ^[[:alnum:]][[:alnum:]_.-]*$ ]] || die "invalid bag name: $bag"
case "$mode" in
    record)
        require_domain
        seconds=${3:-30}
        [[ "$seconds" =~ ^[1-9][0-9]{0,2}$ ]] && (( seconds <= 300 )) || die "duration must be 1–300 seconds"
        mkdir -p "$GO1_HOST_DATA_DIR/bags"
        [[ ! -e "$GO1_HOST_DATA_DIR/bags/$bag" ]] || die "bag already exists: $bag"
        network=host
        value=$seconds
        ;;
    report)
        [[ -s "$GO1_HOST_DATA_DIR/bags/$bag/metadata.yaml" ]] || die "bag metadata is missing: $bag"
        network=none
        value=${3:-}
        ;;
esac

DOCKER=$(docker_cmd)
mount_dir=$(cd "$GO1_HOST_DATA_DIR/bags" && pwd)
args=(run --rm -i --pull=never --init --network "$network" --cap-drop ALL
      --user "$(id -u):$(id -g)" -e HOME=/tmp -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-}"
      -e "GO1_ROBOT_IFACE=${GO1_ROBOT_IFACE:-}" -e "GO1_TEAM_IFACE=${GO1_TEAM_IFACE:-}"
      -e "GO1_BODY_NANO_1=$GO1_BODY_NANO_1" -e "GO1_BODY_NANO_2=$GO1_BODY_NANO_2"
      -e "GO1_OPERATOR_IP=${GO1_OPERATOR_IP:-}"
      -v "$mount_dir:/bags$(if [[ "$mode" == report ]]; then printf ':ro'; fi)"
      -v "$SCRIPTS_DIR/remote/bench_inner.sh:/bench_inner.sh:ro"
      -v "$ONSITE_DIR/ros2_ws/src/go1_bringup/config/bag_qos.yaml:/bag_qos.yaml:ro"
      --entrypoint bash "$HEAD_IMAGE" /bench_inner.sh "$mode" "/bags/$bag" "$value")
# docker_cmd returns either "docker" or "sudo docker".
# shellcheck disable=SC2086
exec $DOCKER "${args[@]}"
