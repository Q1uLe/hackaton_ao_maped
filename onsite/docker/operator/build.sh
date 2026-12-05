#!/usr/bin/env bash
# Build the operator image on the operator laptop (x86_64). Context = onsite/.
#   docker/operator/build.sh                 # -> go1-operator:latest
#   TAG=go1-operator:v2 docker/operator/build.sh
#   BASE_IMAGE=... UBUNTU_MIRROR=http://archive.ubuntu.com/ubuntu/ docker/operator/build.sh
# Needs ~100 MB free on the Docker disk (the base go1-participant:t5-live-costmap-footprint must be present).
# Save/load instead of building:  docker save go1-operator:latest | gzip > go1-operator.tar.gz ; docker load -i ...
set -euo pipefail
[ "$(hostname)" = mypc ] && [ "${FORCE:-0}" != 1 ] && { echo "Not on the operator laptop (system disk too small): use lite mode, see README" >&2; exit 1; }
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ONSITE="$(cd "$HERE/../.." && pwd)"
TAG="${TAG:-go1-operator:latest}"
BASE_IMAGE="${BASE_IMAGE:-go1-participant:t5-live-costmap-footprint}"
UBUNTU_MIRROR="${UBUNTU_MIRROR:-http://mirror.yandex.ru/ubuntu/}"
docker image inspect "$BASE_IMAGE" >/dev/null 2>&1 || { echo "base image $BASE_IMAGE not found" >&2; exit 1; }
echo "free on / before: $(df -h --output=avail / | tail -1)"
DOCKER_BUILDKIT=1 docker build -f "$HERE/Dockerfile" -t "$TAG" \
    --build-arg BASE_IMAGE="$BASE_IMAGE" --build-arg UBUNTU_MIRROR="$UBUNTU_MIRROR" "$ONSITE"
docker run --rm --network none --entrypoint /opt/go1/entrypoint.sh "$TAG" \
    bash -c 'ros2 pkg prefix rviz2 nav2_rviz_plugins compressed_image_transport go1_nav >/dev/null && echo "image OK: $(ros2 pkg prefix go1_nav)"'
echo "free on / after: $(df -h --output=avail / | tail -1)"
docker image ls "$TAG"
