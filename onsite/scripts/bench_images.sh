#!/usr/bin/env bash
# Transfer the two on-site images as one checksummed archive.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

[[ $# == 2 ]] || die "usage: bash scripts/bench_images.sh save|load FLASH_DIRECTORY"
cd "$2"
DOCKER=$(docker_cmd)
archive=go1-bench-images.tar.gz
case "$1" in
    save)
        [[ ! -e "$archive" && ! -e "$archive.sha256" && ! -e "$archive.partial" ]] ||
            die "archive already exists; choose an empty directory on the USB drive"
        $DOCKER image inspect "$HEAD_IMAGE" "$CAMERA_IMAGE" --format '{{.Os}}/{{.Architecture}} {{json .RepoTags}}'
        architectures=$($DOCKER image inspect "$HEAD_IMAGE" "$CAMERA_IMAGE" --format '{{.Os}}/{{.Architecture}}')
        [[ "$architectures" == $'linux/arm64\nlinux/arm64' ]] || die "both images must be linux/arm64"
        $DOCKER save "$HEAD_IMAGE" "$CAMERA_IMAGE" | gzip -1 > "$archive.partial"
        mv "$archive.partial" "$archive"
        sha256sum "$archive" > "$archive.sha256"
        ;;
    load)
        sha256sum --check "$archive.sha256"
        $DOCKER load -i "$archive"
        ;;
    *) die "expected save or load" ;;
esac
