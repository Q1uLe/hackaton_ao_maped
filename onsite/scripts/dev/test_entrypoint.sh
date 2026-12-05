#!/usr/bin/env bash
# Offline test of docker/head/{env,entrypoint,check}.sh in a ROS 2 container: paths are rewritten from
# /opt/go1 to a temp dir, `ip` is stubbed. Run test_bringup_stubs.sh first (it builds /tmp/ws_bringup).
#   docker exec onsite-platform bash -lc "/repo/onsite/scripts/dev/test_entrypoint.sh"
set -u
T=/tmp/go1t; rm -rf $T; mkdir -p $T/bin $T/config $T/data
for f in env.sh entrypoint.sh check.sh; do
  sed -e "s#/opt/go1/ws/install#/tmp/ws_bringup/install#g" -e "s#/opt/go1/ws_drivers/install#/nonexistent#g" \
      -e "s#/opt/go1#$T#g" /repo/onsite/docker/head/$f > $T/$f; chmod +x $T/$f
done
cp /repo/onsite/config/cyclonedds*.xml $T/config/
cat > $T/bin/ip <<'IP'
#!/bin/sh
cat <<EOF
1: lo    inet 127.0.0.1/8 scope host lo
2: eth0    inet 192.168.123.13/24 brd 192.168.123.255 scope global eth0
3: wlan0    inet 10.10.4.200/24 brd 10.10.4.255 scope global wlan0
4: l4tbr0    inet 192.168.55.1/24 brd 192.168.55.255 scope global l4tbr0
EOF
IP
chmod +x $T/bin/ip
export PATH=$T/bin:$PATH GO1_DATA_DIR=$T/data
unset ROS_DOMAIN_ID CYCLONEDDS_URI GO1_ROBOT_IFACE GO1_TEAM_IFACE
echo "--- 1. iface detection + banner (shell mode, bash -c exit)"
printf 'echo IFACES robot=$GO1_ROBOT_IFACE team=$GO1_TEAM_IFACE URI=$CYCLONEDDS_URI\nexit\n' | ROS_DOMAIN_ID=5 $T/entrypoint.sh shell 2>&1 | grep -E "go1\]|IFACES"
echo "--- 2. launch mode without ROS_DOMAIN_ID must refuse"
$T/entrypoint.sh sensors; echo "exit=$?"
echo "--- 3. launch mode with domain (tf only, 4 s)"
ROS_DOMAIN_ID=5 timeout 4 $T/entrypoint.sh sensors enable_lidar:=false enable_realsense:=false 2>&1 | grep -E "\[go1\]|static_tf_laser|ERROR" | head -5
echo "--- 4. command passthrough"
ROS_DOMAIN_ID=5 $T/entrypoint.sh echo passthrough-ok
echo "--- 5. data dirs"; ls $T/data
echo "--- 6. check.sh (expected FAILs: SDK, missing packages)"
ROS_DOMAIN_ID=5 $T/entrypoint.sh check 2>&1 | head -50
