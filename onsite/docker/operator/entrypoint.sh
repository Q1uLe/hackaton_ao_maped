#!/bin/bash
# Operator container entrypoint (baked image, or "lite" mode: base image + this file mounted).
#   GO1_OVERLAY=<dir>   extra ROS prefix (rviz2 + compressed_image_transport extracted from .deb), lite mode
#   GO1_BUILD_WS=1      build our packages from /repo/onsite/ros2_ws/src into /tmp/ws (tmpfs) and use them
#   GO1_WS=<install>    workspace to source otherwise (default: baked /opt/go1_ws/install)
#   HOST_XAUTH=<file>   host Xauthority (mounted read-only) -> hostname-independent cookie in $HOME
set -e
export HOME="${HOME:-/tmp/home}"; mkdir -p "$HOME"
source /opt/ros/humble/setup.bash
if [ -n "${GO1_OVERLAY:-}" ] && [ -d "$GO1_OVERLAY" ]; then
    export AMENT_PREFIX_PATH="$GO1_OVERLAY:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$GO1_OVERLAY/lib:$LD_LIBRARY_PATH"
fi
if [ "${GO1_BUILD_WS:-0}" = "1" ]; then
    PKGS="${GO1_PKGS:-go1_nav go1_highlevel go1_mission go1_aruco go1_bringup go1_fake_sim}"
    echo "[operator] building $PKGS from /repo into /tmp/ws ..."
    ( cd /tmp && colcon build --base-paths /repo/onsite/ros2_ws/src --build-base /tmp/ws/build \
        --install-base /tmp/ws/install --packages-select $PKGS --event-handlers console_direct- \
        > /tmp/ws_build.log 2>&1 ) || { tail -30 /tmp/ws_build.log; echo "[operator] BUILD FAILED" >&2; exit 1; }
    GO1_WS=/tmp/ws/install
fi
WS="${GO1_WS:-/opt/go1_ws/install}"
[ -f "$WS/setup.bash" ] && source "$WS/setup.bash"
if [ -n "${HOST_XAUTH:-}" ] && [ -r "$HOST_XAUTH" ] && [ -n "${DISPLAY:-}" ]; then
    export XAUTHORITY="$HOME/.Xauthority"; touch "$XAUTHORITY"
    # "ffff" = FamilyWild: the cookie is valid whatever the container hostname is.
    xauth -f "$HOST_XAUTH" nlist "$DISPLAY" 2>/dev/null | sed -e 's/^..../ffff/' \
        | xauth -f "$XAUTHORITY" nmerge - 2>/dev/null || true
fi
exec "$@"
