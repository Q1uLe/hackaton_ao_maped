#!/bin/bash
# Entrypoint of the go1-side-camera image. Everything is configured by environment variables:
#   CAMERA_NAME      camera_left | camera_right            (default camera_left)
#   DEVICE_NODE      /dev/video<N> of this camera           (default 0; find it with `probe`)
#   CONFIG_FILE      optional SDK yaml                      (default empty)
#   EYE              left | right | stereo                   (default left)
#   SOURCE           sdk | test_pattern                     (default sdk)
#   PUBLISH_RATE JPEG_QUALITY SCALE ROTATE FLIP USE_RECTIFIED FRAME_WIDTH FRAME_HEIGHT FPS
#   STAMP_SOURCE SWAP_EYES PUBLISH_CAMERA_INFO TEST_MARKER_ID  -> same-named launch arguments
#   EXTRA_LAUNCH_ARGS  raw extra "name:=value" launch arguments
#   ROS_DOMAIN_ID    given by the organizers (REQUIRED, a warning is printed if unset)
#   RMW_IMPLEMENTATION (default rmw_cyclonedds_cpp)
#   DDS_INTERFACE    network interface name or IP for CycloneDDS; empty = auto-detect the
#                    address inside ROBOT_SUBNET_PREFIX (default 192.168.123.)
#   DDS_PEERS        optional comma separated unicast peers (if multicast discovery is blocked)
#   CYCLONEDDS_URI   if set, used as is (no config generated)
#   SIDE_CAMERA_INSTALL  install space of the package (default /opt/side_camera_ws/install)
# Commands:  (none)|launch  start the driver;   probe [args]  probe_camera;   check [args]  check_stream.py;
#            anything else is executed as is (e.g. `bash`).
set -e

# ---- ROS 2 environment (Ubuntu 18.04 source build in the base image, or a binary install) ----
set +u
if [ -z "${ROS_DISTRO}" ]; then ROS_DISTRO=$(ls /opt/ros | head -n1); fi
if [ -f "/opt/ros/${ROS_DISTRO}/install/setup.bash" ]; then
  source "/opt/ros/${ROS_DISTRO}/install/setup.bash"
else
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi
if [ -f /opt/cyclonedds_ws/install/setup.bash ]; then source /opt/cyclonedds_ws/install/setup.bash; fi
SIDE_CAMERA_INSTALL=${SIDE_CAMERA_INSTALL:-/opt/side_camera_ws/install}
if [ -f "${SIDE_CAMERA_INSTALL}/setup.bash" ]; then
  source "${SIDE_CAMERA_INSTALL}/setup.bash"
else
  echo "[entrypoint] WARNING: ${SIDE_CAMERA_INSTALL}/setup.bash not found: package go1_side_camera is not built" >&2
fi
set -u

export RCUTILS_COLORIZED_OUTPUT=0
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
if [ -z "${ROS_DOMAIN_ID:-}" ]; then
  echo "[entrypoint] WARNING: ROS_DOMAIN_ID is not set (defaults to 0). Use the value given by the organizers." >&2
fi

# ---- CycloneDDS: bind to the robot network interface ----
if [ -z "${CYCLONEDDS_URI:-}" ] && [ "${RMW_IMPLEMENTATION}" = "rmw_cyclonedds_cpp" ]; then
  PREFIX=${ROBOT_SUBNET_PREFIX:-192.168.123.}
  IFACE=${DDS_INTERFACE:-}
  if [ -z "$IFACE" ]; then
    IFACE=$(ip -4 -o addr show 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | grep "^${PREFIX}" | head -n1 || true)
  fi
  XML=/tmp/cyclonedds_side_camera.xml
  {
    echo '<CycloneDDS xmlns="https://cdds.io/config"><Domain id="any">'
    if [ -n "$IFACE" ]; then
      if echo "$IFACE" | grep -Eq '^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$'; then
        echo "<General><Interfaces><NetworkInterface address=\"$IFACE\"/></Interfaces></General>"
      else
        echo "<General><Interfaces><NetworkInterface name=\"$IFACE\"/></Interfaces></General>"
      fi
    fi
    if [ -n "${DDS_PEERS:-}" ]; then
      echo "<Discovery><ParticipantIndex>auto</ParticipantIndex><Peers>"
      for p in $(echo "$DDS_PEERS" | tr ',' ' '); do echo "<Peer address=\"$p\"/>"; done
      echo "</Peers></Discovery>"
    fi
    echo '</Domain></CycloneDDS>'
  } > "$XML"
  export CYCLONEDDS_URI=file://$XML
  echo "[entrypoint] DDS interface: ${IFACE:-<none found in ${PREFIX}*, CycloneDDS default>}  domain: ${ROS_DOMAIN_ID:-0}" >&2
fi

CMD=${1:-launch}
case "$CMD" in
  launch)
    [ $# -gt 0 ] && shift
    ARGS=("camera_name:=${CAMERA_NAME:-camera_left}" "device_node:=${DEVICE_NODE:-0}")
    add() { # add <launch_arg> <ENV_NAME>
      local v="${!2:-}"
      if [ -n "$v" ]; then ARGS+=("$1:=$v"); fi
    }
    add config_file CONFIG_FILE;       add eye EYE;                 add source SOURCE
    add publish_rate PUBLISH_RATE;     add jpeg_quality JPEG_QUALITY; add scale SCALE
    add rotate ROTATE;                 add flip FLIP;               add use_rectified USE_RECTIFIED
    add frame_width FRAME_WIDTH;       add frame_height FRAME_HEIGHT; add fps FPS
    add stamp_source STAMP_SOURCE;     add swap_eyes SWAP_EYES
    add publish_camera_info PUBLISH_CAMERA_INFO; add test_marker_id TEST_MARKER_ID
    # shellcheck disable=SC2086
    exec ros2 launch go1_side_camera side_camera.launch.py "${ARGS[@]}" ${EXTRA_LAUNCH_ARGS:-} "$@"
    ;;
  probe)
    shift
    exec "$(ros2 pkg prefix go1_side_camera)/lib/go1_side_camera/probe_camera" "$@"
    ;;
  check)
    shift
    exec "$(ros2 pkg prefix go1_side_camera)/lib/go1_side_camera/check_stream.py" "$@"
    ;;
  *)
    exec "$@"
    ;;
esac
