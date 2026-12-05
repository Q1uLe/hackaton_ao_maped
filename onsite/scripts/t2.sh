#!/usr/bin/env bash
# Task 2 entry points for the on-site event.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

usage() {
    cat <<'HELP'
Usage:
  bash scripts/t2.sh scored MAP.yaml ROUTE.yaml BAG_NAME [--enable-motion]
  bash scripts/t2.sh record BAG_NAME

Map and route are filenames under GO1_HOST_DATA_DIR/maps and /routes.
The scored mode starts a single recorder. Motion is disabled by default.
The record mode only records topics from already running ROS nodes.
HELP
}

valid_name() {
    [[ "$1" =~ ^[[:alnum:]][[:alnum:]_.-]*$ ]]
}

check_bag_name() {
    valid_name "$1" || die "invalid bag name: $1"
    [[ ! -e "$GO1_HOST_DATA_DIR/bags/$1" ]] || die "bag already exists: $1"
}

case "${1:---help}" in
    scored)
        [[ $# == 4 || ( $# == 5 && "$5" == --enable-motion ) ]] || { usage >&2; exit 2; }
        map=$2 route=$3 bag=$4
        valid_name "$map" && [[ "$map" == *.yaml ]] || die "expected a map YAML filename"
        valid_name "$route" && [[ "$route" == *.yaml ]] || die "expected a route YAML filename"
        [[ -s "$GO1_HOST_DATA_DIR/maps/$map" ]] || die "map missing or empty: $GO1_HOST_DATA_DIR/maps/$map"
        [[ -s "$GO1_HOST_DATA_DIR/routes/$route" ]] || die "route missing or empty: $GO1_HOST_DATA_DIR/routes/$route"
        check_bag_name "$bag"
        motion=false
        if [[ $# == 5 ]]; then motion=true; fi
        exec bash "$SCRIPTS_DIR/run_head.sh" task2 "map:=/data/maps/$map" "route:=/data/routes/$route" \
            "bag_name:=$bag" "enable_motion:=$motion"
        ;;
    record)
        [[ $# == 2 ]] || { usage >&2; exit 2; }
        check_bag_name "$2"
        exec env CONTAINER_NAME="${CONTAINER_NAME:-go1-t2-record}" \
            bash "$SCRIPTS_DIR/run_head.sh" bag "bag_name:=$2"
        ;;
    -h|--help)
        usage
        ;;
    *)
        usage >&2
        exit 2
        ;;
esac
