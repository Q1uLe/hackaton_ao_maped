#!/usr/bin/env bash
# Build the head image NATIVELY on an arm64 machine (the head Jetson Nano, or any arm64 host).
# There is no arm64 emulation on the dev laptop, so this script refuses to run on x86_64 unless FORCE=1.
#
#   docker/head/build.sh                       # tag go1-head:<IMAGE_TAG> and <registry>/<project>/go1-head:<IMAGE_TAG>
#   BASE_IMAGE=registry.lab.home.arpa/base_images/ros2-base-humble-arm64:v1.0.1 docker/head/build.sh   # local mirror
#   BUILD_LIBREALSENSE=0 docker/head/build.sh   # skip the 30-60 min librealsense RSUSB build (first usable image sooner)
#   PUSH=1 docker/head/build.sh                # push to the registry afterwards
#   EXTRA="--build-arg LRS_JOBS=1" docker/head/build.sh
#
# On a 4 GB Nano add swap first (see onsite/README.md): librealsense and the lidar driver compile in the build.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ONSITE="$(cd "$HERE/../.." && pwd)"
# shellcheck disable=SC1091
source "$ONSITE/config/robot.env"

if [ "$(uname -m)" != "aarch64" ] && [ "${FORCE:-0}" != "1" ]; then
    echo "This is an arm64 image and this machine is $(uname -m). Build on the Jetson (or set FORCE=1 for a test build)." >&2
    exit 1
fi

GIT_SHA="$(git -C "$ONSITE" rev-parse --short HEAD 2>/dev/null || echo unknown)"
LOCAL_TAG="go1-head:${IMAGE_TAG}"

echo "context : $ONSITE"
echo "base    : $BASE_IMAGE"
echo "tags    : $LOCAL_TAG  $HEAD_IMAGE"
echo "git sha : $GIT_SHA"

# BuildKit is needed for docker/head/Dockerfile.dockerignore (a per-Dockerfile ignore file) and works in
# Docker 20.10 on JetPack 4.6 without the buildx plugin.
# SECCOMP_UNCONFINED=1: legacy builder + `--security-opt seccomp=unconfined` for old Docker versions whose
# default seccomp profile breaks Ubuntu 22.04 userland (apt/gpg "Operation not permitted"). The legacy builder
# only knows onsite/.dockerignore, so the ignore file is copied there for the duration of the build.
BUILDKIT=1; SECOPT=()
if [ "${SECCOMP_UNCONFINED:-0}" = "1" ]; then
    BUILDKIT=0; SECOPT=(--security-opt seccomp=unconfined)
    if [ ! -e "$ONSITE/.dockerignore" ]; then
        cp "$HERE/Dockerfile.dockerignore" "$ONSITE/.dockerignore"
        trap 'rm -f "$ONSITE/.dockerignore"' EXIT
    fi
fi
# shellcheck disable=SC2086
DOCKER_BUILDKIT=$BUILDKIT docker build \
    ${SECOPT[@]+"${SECOPT[@]}"} \
    -f "$HERE/Dockerfile" \
    --build-arg "BASE_IMAGE=$BASE_IMAGE" \
    --build-arg "GIT_SHA=$GIT_SHA" \
    --build-arg "BUILD_LIBREALSENSE=${BUILD_LIBREALSENSE:-1}" \
    ${EXTRA:-} \
    -t "$LOCAL_TAG" -t "$HEAD_IMAGE" \
    "$ONSITE"

if [ "${PUSH:-0}" = "1" ]; then
    docker push "$HEAD_IMAGE"
    echo "pushed $HEAD_IMAGE"
fi
echo "done: $LOCAL_TAG"
