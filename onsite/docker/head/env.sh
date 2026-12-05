# Shell environment of the head image. Sourced by entrypoint.sh and by /etc/bash.bashrc
# (so `docker exec -it <container> bash` gets the same environment). No `set -e` here.

# ROS 2 + overlays (drivers built from source, then our workspace)
if [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi
if [ -f /opt/go1/ws_drivers/install/setup.bash ]; then source /opt/go1/ws_drivers/install/setup.bash; fi
if [ -f /opt/go1/ws/install/setup.bash ]; then source /opt/go1/ws/install/setup.bash; fi
# Optional development overlay (built inside the container into the data directory)
if [ -n "${GO1_OVERLAY:-}" ] && [ -f "${GO1_OVERLAY}/install/setup.bash" ]; then source "${GO1_OVERLAY}/install/setup.bash"; fi

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export RCUTILS_COLORIZED_OUTPUT=1
export GO1_DATA_DIR="${GO1_DATA_DIR:-/data}"

# Network interfaces for CycloneDDS: robot LAN (192.168.123.x) and team VLAN (10.10.N.x).
# Set GO1_ROBOT_IFACE / GO1_TEAM_IFACE yourself to override the detection.
_go1_iface_with_prefix() {  # prefix -> interface name or empty
    ip -o -4 addr show 2>/dev/null | awk -v p="$1" '{split($4, a, "/"); if (index(a[1], p) == 1) {print $2; exit}}'
}
if [ -z "${GO1_ROBOT_IFACE:-}" ]; then GO1_ROBOT_IFACE="$(_go1_iface_with_prefix 192.168.123.)"; fi
if [ -z "${GO1_TEAM_IFACE:-}" ]; then GO1_TEAM_IFACE="$(_go1_iface_with_prefix 10.10.)"; fi
export GO1_ROBOT_IFACE GO1_TEAM_IFACE
unset -f _go1_iface_with_prefix

if [ -z "${CYCLONEDDS_URI:-}" ]; then
    export CYCLONEDDS_URI="file:///opt/go1/config/cyclonedds.xml"
fi
