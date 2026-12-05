# Shared helpers for onsite/scripts/operator.sh and operator_rehearsal.sh (source it).
# Two ways to get RViz2 into a container on the operator laptop:
#   image : go1-operator:latest built by docker/operator/build.sh (rviz2 + our packages baked in)
#   lite  : no build at all. Base go1-participant:t5-live-costmap-footprint (has rviz_common, default plugins,
#           nav2_rviz_plugins) + an overlay dir with the rviz2 and compressed_image_transport .debs extracted
#           (docker/operator/make_overlay.sh) + our packages built at container start into tmpfs (~1 min).
OP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ONSITE_DIR="$(cd "$OP_DIR/../.." && pwd)"
REPO_DIR="$(cd "$ONSITE_DIR/.." && pwd)"
OPERATOR_IMAGE="${OPERATOR_IMAGE:-go1-operator:latest}"
OPERATOR_BASE="${OPERATOR_BASE:-go1-participant:t5-live-costmap-footprint}"
OPERATOR_DATA="${OPERATOR_DATA:-/srv/samvel-work/runs/operator}"     # maps, routes, results, overlay
OPERATOR_OVERLAY="${OPERATOR_OVERLAY:-$OPERATOR_DATA/overlay/opt/ros/humble}"
OPERATOR_CPUS="${OPERATOR_CPUS:-2}"
OPERATOR_MEM="${OPERATOR_MEM:-3g}"
OPERATOR_PREFIX="${OPERATOR_PREFIX:-onsite-operator}"

die()  { echo "ERROR: $*" >&2; exit 1; }
info() { echo "[operator] $*"; }

docker_ok() { docker info >/dev/null 2>&1 || die "cannot talk to Docker (user not in the 'docker' group? try sudo)"; }

# Fills IMG_ARGS (image + mounts + env) for the chosen mode. MODE=image|lite|auto (default auto).
select_image() {
    local mode="${OPERATOR_MODE:-auto}"
    IMG_ARGS=(-v "$OP_DIR/entrypoint.sh:/opt/go1/entrypoint_live.sh:ro")
    if [ "$mode" = "image" ] || { [ "$mode" = "auto" ] && docker image inspect "$OPERATOR_IMAGE" >/dev/null 2>&1; }; then
        docker image inspect "$OPERATOR_IMAGE" >/dev/null 2>&1 || die "image $OPERATOR_IMAGE not found (docker/operator/build.sh)"
        info "mode image: $OPERATOR_IMAGE"
        IMG_ARGS+=(--entrypoint bash)
        [ "${GO1_BUILD_WS:-0}" = "1" ] && IMG_ARGS+=(-e GO1_BUILD_WS=1 -v "$REPO_DIR:/repo:ro")
        IMG="$OPERATOR_IMAGE"
    else
        docker image inspect "$OPERATOR_BASE" >/dev/null 2>&1 || die "neither $OPERATOR_IMAGE nor $OPERATOR_BASE is present"
        [ -x "$OPERATOR_OVERLAY/lib/rviz2/rviz2" ] || [ -f "$OPERATOR_OVERLAY/lib/rviz2/rviz2" ] \
            || die "lite mode needs the rviz2 overlay in $OPERATOR_OVERLAY (run docker/operator/make_overlay.sh)"
        info "mode lite: $OPERATOR_BASE + overlay $OPERATOR_OVERLAY + workspace built from $REPO_DIR"
        IMG_ARGS+=(--entrypoint bash -v "$OPERATOR_OVERLAY:/opt/go1_overlay:ro" -e GO1_OVERLAY=/opt/go1_overlay
                   -e GO1_BUILD_WS=1 -v "$REPO_DIR:/repo:ro")
        IMG="$OPERATOR_BASE"
    fi
    # Common: run as root inside (reads the repo/data mounts whatever their owner is), no privileges,
    # scratch in RAM, no docker log files on the (nearly full) system disk.
    IMG_ARGS+=(--pull never -u 0 --tmpfs /tmp:exec,size=1g -e HOME=/tmp/home -e ROS_LOG_DIR=/tmp/roslog
               -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e QT_X11_NO_MITSHM=1 --log-driver none
               --cpus "$OPERATOR_CPUS" --memory "$OPERATOR_MEM")
}

# Fills X_ARGS for the desktop display; dies with a clear message if there is none.
x11_args() {
    [ -n "${DISPLAY:-}" ] || die "DISPLAY is not set. Run this in a terminal INSIDE the desktop session of the laptop
       (not over plain ssh). Check: echo \$DISPLAY  (usually :0 or :1)."
    local n="${DISPLAY#*:}"; n="${n%%.*}"
    [ -S "/tmp/.X11-unix/X$n" ] || die "no X socket /tmp/.X11-unix/X$n for DISPLAY=$DISPLAY (remote DISPLAY over ssh -X is not supported)"
    X_ARGS=(-e DISPLAY=":$n" -v /tmp/.X11-unix:/tmp/.X11-unix)
    local xa="${XAUTHORITY:-$HOME/.Xauthority}"
    if [ -r "$xa" ]; then
        X_ARGS+=(-v "$xa:/tmp/host.xauth:ro" -e HOST_XAUTH=/tmp/host.xauth)
    else
        info "no readable Xauthority ($xa): if RViz2 says 'could not connect to display', run in the desktop terminal:"
        info "    xhost +si:localuser:root"
    fi
}

