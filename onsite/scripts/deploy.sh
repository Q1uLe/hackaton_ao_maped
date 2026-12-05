#!/usr/bin/env bash
# Image delivery helpers. Three ways to get an image onto a Jetson, in order of preference:
#   1. registry   : build somewhere (best: on the target), push, pull on the target
#   2. build on device : docker/head/build.sh on the head Jetson itself (native arm64, slow but simple)
#   3. save | ssh | load : when the registry is unreachable or needs an insecure-registry setting you cannot make
#
#   scripts/deploy.sh login                          docker login to $REGISTRY (asks for the password)
#   scripts/deploy.sh build-head                     build the head image here (arm64 only)
#   scripts/deploy.sh push <image>                   docker push
#   scripts/deploy.sh pull <image> [ssh-target]      pull here, or on the target ("local" = this machine)
#   scripts/deploy.sh ship <image> <ssh-target> [jump]   docker save | gzip | ssh | docker load
#   scripts/deploy.sh ship-head                      ship $HEAD_IMAGE to $HEAD_SSH
#   scripts/deploy.sh ship-camera [left|right|both]  ship $CAMERA_IMAGE to the body Nano(s) through $HEAD_SSH
#   scripts/deploy.sh list                           images on this machine
#
# Nothing here stores passwords. For the body Nanos (user unitree) ssh asks for the password, or use keys.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

usage() { sed -n '2,17p' "${BASH_SOURCE[0]}"; exit 1; }
cmd="${1:-}"; shift || true

ship() {  # ship <image> <target> [jump]
    local image="$1" target="$2" jump="${3:-}"
    local ssh_args=(-o ConnectTimeout=10)
    [ -n "$jump" ] && ssh_args+=(-J "$jump")
    local docker; docker="$(docker_cmd)"
    info "shipping $image -> $target ${jump:+(via $jump)}"
    $docker image inspect "$image" >/dev/null 2>&1 || die "image $image is not present locally"
    # remote docker may need sudo: try plain docker first
    $docker save "$image" | gzip -1 | ssh "${ssh_args[@]}" "$target" \
        'gunzip | (docker load 2>/dev/null || sudo docker load)'
}

case "$cmd" in
    login)      d="$(docker_cmd)"; exec $d login "$REGISTRY";;
    build-head) exec "$ONSITE_DIR/docker/head/build.sh";;
    push)       [ $# -ge 1 ] || usage; d="$(docker_cmd)"; exec $d push "$1";;
    pull)
        [ $# -ge 1 ] || usage
        image="$1"; target="${2:-local}"
        if [ "$target" = "local" ]; then d="$(docker_cmd)"; exec $d pull "$image"; fi
        exec ssh -o ConnectTimeout=10 "$target" "docker pull '$image' || sudo docker pull '$image'";;
    ship)       [ $# -ge 2 ] || usage; ship "$1" "$2" "${3:-}";;
    ship-head)  ship "$HEAD_IMAGE" "$HEAD_SSH" "";;
    ship-camera)
        side="${1:-both}"
        for s in left right; do
            [ "$side" = both ] || [ "$side" = "$s" ] || continue
            nano="$CAMERA_LEFT_NANO"; [ "$s" = right ] && nano="$CAMERA_RIGHT_NANO"
            ship "$CAMERA_IMAGE" "$BODY_USER@$nano" "$HEAD_SSH"
        done;;
    list)       d="$(docker_cmd)"; exec $d images --format 'table {{.Repository}}\t{{.Tag}}\t{{.ID}}\t{{.Size}}';;
    *)          usage;;
esac
