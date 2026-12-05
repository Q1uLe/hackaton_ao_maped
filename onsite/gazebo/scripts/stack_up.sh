#!/bin/bash
# Start our stack container on the REMOTE host and build the on-site packages + go1_gazebo_bridge.
#   bash onsite/gazebo/scripts/stack_up.sh
# Host network + host IPC + the simulator's loopback-only CycloneDDS config (domain 170), no --privileged.
set -euo pipefail
NAME=${STACK_NAME:-onsite-gazebo}
DOMAIN=${DOMAIN:-170}
IMG=${STACK_IMAGE:-go1-participant:t5-live-costmap-footprint}
SRV=/srv/samvel-work
mkdir -p "$SRV/runs/gazebo"
if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  docker rm -f "$NAME" >/dev/null 2>&1 || true
  docker run -d --name "$NAME" --pull never --cpus "${STACK_CPUS:-3}" --memory 4g \
    --network host --ipc host --user 1001:1001 \
    -e HOME=/tmp/home -e USER=dev -e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -e CYCLONEDDS_URI=file:///repo/onsite/gazebo/config/cyclonedds_local.xml -e ROS_LOCALHOST_ONLY=0 \
    -e ROS_LOG_DIR=/tmp/ros_logs -e PYTHONUNBUFFERED=1 \
    -v "$SRV/hackaton_ao_maped:/repo" -v "$SRV/runs/gazebo:/runs" \
    --tmpfs /tmp:size=1500m,mode=1777,exec \
    --entrypoint sleep "$IMG" infinity >/dev/null
  echo "started $NAME"
fi
docker exec "$NAME" bash -lc 'mkdir -p /tmp/home && source /opt/ros/humble/setup.bash && \
  colcon --log-base /tmp/ws/log build --base-paths /repo/onsite/ros2_ws/src /repo/onsite/gazebo --build-base /tmp/ws/build \
    --install-base /tmp/ws/install \
    --packages-select go1_nav go1_aruco go1_mission go1_bringup go1_gazebo_bridge 2>&1 | tail -4'
