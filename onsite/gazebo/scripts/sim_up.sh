#!/bin/bash
# Start the organizers' Gazebo "Course" (width 1.0) headless, lockstep, on the REMOTE host.
#
#   CAMS=none|side|front|all  bash onsite/gazebo/scripts/sim_up.sh
#     none  : lidar + IMU only (mapping, smoke test)          -> cheapest
#     side  : + /camera_left, /camera_right (RGB only, CAM_W x CAM_H @ CAM_RATE, default 320x276 @ 5 Hz)
#     front : + front RGB-D /camera (640x480 @ 15 Hz)
#     all   : side + front (3 cameras; chin/rearDown/face are always off, see sim_overrides/)
#
# Same container settings as run_local.py (host network, host IPC, loopback-only CycloneDDS,
# GO1_DDS_LOCAL=1, lockstep), but with our name/domain, a CPU cap, logs in tmpfs (the system disk is
# almost full) and two URDF overrides (lidar -> /scan_raw in frame `laser`, fewer cameras).
set -euo pipefail
CAMS=${CAMS:-side}
DOMAIN=${DOMAIN:-170}
NAME=${SIM_NAME:-onsite-gazebo-sim}
CPUS=${SIM_CPUS:-4}
GZ_PORT=${GZ_PORT:-11370}
CAM_W=${CAM_W:-320}; CAM_H=${CAM_H:-276}; CAM_RATE=${CAM_RATE:-5}
START_X=${START_X:-0.0}; START_Y=${START_Y:-0.0}; START_YAW=${START_YAW:-0.0}
IMG=${SIM_IMAGE:-registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0}
REPO=${REPO:-/srv/samvel-work/hackaton_ao_maped}
HERE=$REPO/onsite/gazebo
DESC=/home/ros/go1_ws/install/go1_description/share/go1_description/urdf

case "$CAMS" in
  none)  C=false; R=false ;;
  side)  C=true;  R=false ;;
  front) C=false; R=true ;;
  all)   C=true;  R=true ;;
  *) echo "CAMS must be none|side|front|all" >&2; exit 2 ;;
esac

free_kb=$(df --output=avail -k / | tail -1)
if [ "$free_kb" -lt 1000000 ]; then echo "system disk: only ${free_kb} KB free, refusing to start" >&2; exit 3; fi
if docker ps -a --format '{{.Names}}' | grep -qx "$NAME"; then echo "$NAME already exists (run sim_down.sh)" >&2; exit 4; fi

# ~/work is NTFS (files 0700, uid 1001): the container user ros (uid 1000) cannot read bind mounts
# from there, so the few small config files are staged world-readable in /tmp on the host.
STAGE=/tmp/onsite-gazebo-sim-files
mkdir -p "$STAGE"
cp "$HERE/config/cyclonedds_local.xml" "$HERE/sim_overrides/go1.urdf.xacro" "$HERE/sim_overrides/hokuyo.xacro" "$STAGE/"
# obstacle layout of the central room (WORLD_LAYOUT=training|scored_g|scored_h, see make_world.py);
# a copy goes to the runs dir for the referee (gt_monitor) in the stack container.
WORLD_LAYOUT=${WORLD_LAYOUT:-training}
python3 "$HERE/scripts/make_world.py" "$WORLD_LAYOUT" "$STAGE/course_w10.world"
mkdir -p /srv/samvel-work/runs/gazebo/worlds
cp "$STAGE/course_w10.world" /srv/samvel-work/runs/gazebo/worlds/current.world
chmod 755 "$STAGE"; chmod 644 "$STAGE"/*

docker run -d --name "$NAME" --pull never --cpus "$CPUS" --memory 6g \
  --network host --ipc host --shm-size 2g \
  -e HOST_UID=1000 -e HOST_GID=1000 -e DISPLAY= -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID="$DOMAIN" -e GO1_DDS_LOCAL=1 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_LOCALHOST_ONLY=0 \
  -e CYCLONEDDS_URI=file:///home/ros/ros2_custom_config_setup/cyclonedds_local.xml \
  -e GO1_GAZEBO_LOCKSTEP=true -e GAZEBO_MASTER_URI="http://127.0.0.1:${GZ_PORT}" \
  -v "$STAGE/cyclonedds_local.xml:/home/ros/ros2_custom_config_setup/cyclonedds_local.xml:ro" \
  -v "$STAGE/go1.urdf.xacro:$DESC/go1.urdf.xacro:ro" \
  -v "$STAGE/hokuyo.xacro:$DESC/sensors/hokuyo.xacro:ro" \
  -v "$STAGE/course_w10.world:/home/ros/go1_ws/install/go1_simulation/share/go1_simulation/worlds/course_w10.world:ro" \
  --tmpfs /tmp:size=512m,mode=1777 \
  --tmpfs /home/ros/.ros:size=256m,mode=1777 \
  --tmpfs /home/ros/.gazebo:size=256m,mode=1777 \
  -w /home/ros/go1_ws "$IMG" \
  ros2 launch go1_simulation scenario.launch.py scenario:=course width:=1.0 gui:=false \
    cameras:=$C rgbd_camera:=$R auto_goal:=false lockstep:=true \
    cam_width:=$CAM_W cam_height:=$CAM_H cam_rate:=$CAM_RATE \
    start_x:=$START_X start_y:=$START_Y start_yaw:=$START_YAW >/dev/null

echo "started $NAME (CAMS=$CAMS layout=$WORLD_LAYOUT domain=$DOMAIN cpus=$CPUS); waiting for 'ГОТОВ К ДВИЖЕНИЮ'..."
for i in $(seq 1 ${READY_TIMEOUT:-240}); do
  if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then echo "simulator exited:" >&2; docker logs --tail 60 "$NAME" >&2; exit 5; fi
  if docker logs --tail 200 "$NAME" 2>&1 | grep -q 'ГОТОВ К ДВИЖЕНИЮ:'; then echo "READY after ${i}s"; exit 0; fi
  sleep 1
done
echo "readiness timeout; last log lines:" >&2; docker logs --tail 40 "$NAME" >&2; exit 6
