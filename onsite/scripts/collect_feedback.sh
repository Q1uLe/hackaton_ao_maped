#!/usr/bin/env bash
# One command that gathers everything needed to tune the solution remotely into ONE archive:
#   host facts, docker state, network, devices, time, ROS graph (nodes, topics with types, rates and stamp ages,
#   first message of every topic, parameters of our nodes), driver logs and, optionally, a short rosbag.
# READ-ONLY: it only subscribes and reads. It never publishes, never calls a service, never sends motion commands.
#
#   scripts/collect_feedback.sh [--bag [SECONDS]] [--seconds N] [--note "free text"] [--upload]
#     --bag [S]    also record S seconds (default 60) of the contract topics (go1_bringup/config/bag_topics.yaml,
#                  three compressed camera streams included) into the archive; needs the topics to be running
#     --seconds N  how long the ROS probe listens (default 8)
#     --note TEXT  what you were doing / what looked wrong (goes into the archive)
#     --upload     also PUT the archive to Nextcloud (NEXTCLOUD_USER+NEXTCLOUD_PASS or NEXTCLOUD_SHARE_TOKEN, see upload_bag.sh)
#
# Works on the host of the head Jetson (finds the running container go1-head from the full image or go1-quick from
# scripts/quick.sh) and inside such a container. Start the driver/runtime first to see them in the ROS part;
# without a running container only the host part is collected.
# Environment: CONTAINER (force the container name), GO1_HOST_DATA_DIR (default ~/go1_data; the archive goes to
# <data>/feedback/), ROS_DOMAIN_ID (taken from the container if not set).
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

BAG_SEC=0; PROBE_SEC=8; NOTE=""; UPLOAD=0
while [ $# -gt 0 ]; do
    case "$1" in
        --bag) BAG_SEC=60; if [[ "${2:-}" =~ ^[0-9]+$ ]]; then BAG_SEC="$2"; shift; fi;;
        --seconds) PROBE_SEC="${2:?}"; shift;;
        --note) NOTE="${2:-}"; shift;;
        --upload) UPLOAD=1;;
        -h|--help) sed -n '2,19p' "${BASH_SOURCE[0]}"; exit 0;;
        *) die "unknown option $1 (see --help)";;
    esac
    shift
done

TS="$(date -u +%Y%m%d_%H%M%S)"
HOSTN="$(hostname 2>/dev/null || echo robot)"
INSIDE=0; [ -f /.dockerenv ] && INSIDE=1

# Where files go. On the host: <data>/feedback/<ts> (the container sees it as /data/feedback/<ts>).
if [ "$INSIDE" = 1 ]; then BASE="${GO1_DATA_DIR:-/data}/feedback"; CBASE="$BASE"
else BASE="$GO1_HOST_DATA_DIR/feedback"; CBASE="/data/feedback"; fi
OUT="$BASE/$TS"; COUT="$CBASE/$TS"
mkdir -p "$OUT"/host "$OUT"/ros "$OUT"/tools || die "cannot create $OUT"
cp "$SCRIPTS_DIR/remote/ros_probe.py" "$OUT/tools/"
[ -n "$NOTE" ] && printf '%s\n' "$NOTE" > "$OUT/NOTE.txt"

DOCKER=""
if [ "$INSIDE" = 0 ]; then DOCKER="$(docker_cmd 2>/dev/null || true)"; fi
CONT="${CONTAINER:-}"
if [ -z "$CONT" ] && [ -n "$DOCKER" ]; then
    for c in go1-head go1-quick; do
        $DOCKER ps --format '{{.Names}}' 2>/dev/null | grep -qx "$c" && { CONT="$c"; break; }
    done
fi

# rosx '<shell command>' : run in the ROS environment (inside the container, or docker exec into it)
rosx() {
    local cmd="source /opt/go1/env.sh >/dev/null 2>&1 || source /opt/ros/humble/setup.bash >/dev/null 2>&1; $1"
    if [ "$INSIDE" = 1 ]; then bash -c "$cmd"
    elif [ -n "$CONT" ]; then $DOCKER exec -i "$CONT" bash -c "$cmd"
    else echo "(no running container: ROS part skipped)"; return 1; fi
}
sec() { echo; echo "## $*"; }

info "collecting into $OUT (container: ${CONT:-none}, running inside a container: $INSIDE)"

# ---------------- host ----------------
{
  sec date; date -u; date
  sec uname; uname -a; cat /etc/nv_tegra_release 2>/dev/null; cat /etc/os-release 2>/dev/null | head -3
  sec uptime-load; uptime
  sec memory; free -m
  sec disk; df -h 2>/dev/null | grep -v -E "tmpfs|overlay|loop" ; [ -d "$GO1_HOST_DATA_DIR" ] && du -sh "$GO1_HOST_DATA_DIR"/* 2>/dev/null
  sec cpu-top; top -bn1 2>/dev/null | head -20
  sec cpu-freq-temp; cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq 2>/dev/null | tr '\n' ' '; echo
  for z in /sys/class/thermal/thermal_zone*; do [ -r "$z/temp" ] && echo "$(cat "$z/type" 2>/dev/null) $(cat "$z/temp")"; done 2>/dev/null
  sec swap; swapon --show 2>/dev/null
} > "$OUT/host/system.txt" 2>&1

{
  sec addresses; ip -br -4 addr; ip -br link
  sec routes; ip route
  sec route-to-robot; for ip in 192.168.123.10 192.168.123.161 192.168.123.14 192.168.123.15; do ip route get $ip 2>&1 | head -1; done
  sec ping; for ip in 192.168.123.10 192.168.123.161 192.168.123.14 192.168.123.15 "$NTP_SERVER"; do
      if ping -c1 -W1 "$ip" >/dev/null 2>&1; then echo "$ip reachable"; else echo "$ip NO reply"; fi; done
  sec udp-listeners; (ss -lunp 2>/dev/null || netstat -lunp 2>/dev/null) | head -40
  sec dns; for h in registry.lab.home.arpa cloud.lab.home.arpa ntp.lab.home.arpa; do getent hosts $h || echo "$h unresolved"; done
  sec rmem; sysctl net.core.rmem_max net.ipv4.ipfrag_time net.ipv4.ipfrag_high_thresh 2>&1
} > "$OUT/host/network.txt" 2>&1

{
  sec lsusb; lsusb 2>&1
  sec serial; ls -l /dev/ttyUSB* /dev/ttyACM* 2>&1
  sec video; ls -l /dev/video* 2>&1
  sec usb-autosuspend; cat /sys/module/usbcore/parameters/autosuspend 2>&1
} > "$OUT/host/devices.txt" 2>&1

{
  sec chrony; chronyc tracking 2>&1 | head -12; chronyc sources -n 2>&1 | head -8
  sec timedatectl; timedatectl 2>&1 | head -8
} > "$OUT/host/time.txt" 2>&1

if [ -n "$DOCKER" ]; then
  {
    sec version; $DOCKER version --format 'client {{.Client.Version}} server {{.Server.Version}}' 2>&1
    sec images; $DOCKER images --format 'table {{.Repository}}\t{{.Tag}}\t{{.ID}}\t{{.CreatedSince}}\t{{.Size}}'
    sec containers; $DOCKER ps -a --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}'
    sec info; $DOCKER info 2>/dev/null | grep -E "Runtimes|Default Runtime|Storage Driver|Docker Root Dir|Security Options|Cgroup|Kernel|Memory" 
    sec image-labels; for i in $($DOCKER images -q --filter "reference=*go1*" 2>/dev/null | sort -u); do
        $DOCKER inspect "$i" --format '{{index .RepoTags 0}} revision={{index .Config.Labels "org.opencontainers.image.revision"}}' 2>/dev/null; done
  } > "$OUT/host/docker.txt" 2>&1
  for c in go1-head go1-quick $CONT; do
      $DOCKER ps -a --format '{{.Names}}' | grep -qx "$c" && $DOCKER logs --tail 400 "$c" > "$OUT/host/log_$c.txt" 2>&1
  done
fi

env | grep -E '^(ROS_|RMW_|GO1_|CYCLONEDDS_|HEAD_|REGISTRY|BASE_IMAGE|IMAGE_TAG|CAMERA_)' | sort > "$OUT/host/env.txt" 2>&1
cp "$ONSITE_DIR/config/robot.env" "$ONSITE_DIR/ros2_ws/src/go1_bringup/config/extrinsics.yaml" "$OUT/host/" 2>/dev/null
( cd "$ONSITE_DIR" && git rev-parse HEAD 2>/dev/null; git status --short 2>/dev/null | head -20 ) > "$OUT/host/repo.txt" 2>&1
( cd "$ONSITE_DIR" && find ros2_ws/src gait/config config -type f \( -name '*.yaml' -o -name '*.json' -o -name '*.xml' \) -exec sha256sum {} + 2>/dev/null | sort -k2 ) > "$OUT/host/config_hashes.txt"

# ---------------- ROS ----------------
if [ -n "$CONT" ] || [ "$INSIDE" = 1 ]; then
    info "ROS probe ($PROBE_SEC s, subscriptions only)"
    rosx "env | grep -E '^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|CYCLONEDDS_URI|GO1_)' ; python3 $COUT/tools/ros_probe.py --out $COUT/ros --seconds $PROBE_SEC" \
        > "$OUT/ros/probe_stdout.txt" 2>&1
    rosx "ros2 node list" > "$OUT/ros/node_list.txt" 2>&1
    rosx "ros2 topic list -t" > "$OUT/ros/topic_list_t.txt" 2>&1
    # parameters of our nodes (read-only gets)
    for n in $(grep -E "go1_highlevel_driver|cmd_vel_gate|scan_filter|mission_manager|aruco_detector|gait_bridge|ldlidar|/camera$|side_camera|slam_toolbox|amcl" "$OUT/ros/node_list.txt" 2>/dev/null | head -12); do
        rosx "timeout 15 ros2 param dump $n" > "$OUT/ros/params_$(echo "$n" | tr '/' '_').yaml" 2>&1
    done
    # status messages of the drivers (latest one, plain text)
    for t in /highlevel/status /gait_bridge/state /mission/state; do
        rosx "timeout 6 ros2 topic echo --once --full-length --qos-reliability best_effort $t" > "$OUT/ros/echo_$(echo "$t" | tr '/' '_').txt" 2>&1 || true
    done
else
    echo "no running container (go1-head / go1-quick): start the driver or runtime first for the ROS part" > "$OUT/ros/SKIPPED.txt"
    info "WARNING: no running container, ROS part skipped"
fi

# ---------------- optional bag ----------------
if [ "$BAG_SEC" -gt 0 ] && { [ -n "$CONT" ] || [ "$INSIDE" = 1 ]; }; then
    TOPICS="$(sed -n '/^required:/,$p' "$ONSITE_DIR/ros2_ws/src/go1_bringup/config/bag_topics.yaml" | grep -E '^\s+- /' | sed 's/^\s*- //' | tr '\n' ' ')"
    cp "$ONSITE_DIR/ros2_ws/src/go1_bringup/config/bag_qos.yaml" "$OUT/tools/" 2>/dev/null
    info "recording $BAG_SEC s of the contract topics into the archive"
    rosx "timeout -s INT $BAG_SEC ros2 bag record -o $COUT/bag --max-cache-size 104857600 --qos-profile-overrides-path $COUT/tools/bag_qos.yaml $TOPICS" \
        > "$OUT/ros/bag_record.txt" 2>&1
    rosx "ros2 bag info $COUT/bag" > "$OUT/ros/bag_info.txt" 2>&1
fi

# ---------------- archive ----------------
ARCH="$BASE/feedback_${HOSTN}_${TS}.tar.gz"
tar -C "$BASE" -czf "$ARCH" "$TS" && rm -rf "$OUT"
echo
info "archive: $ARCH ($(du -h "$ARCH" | cut -f1))"
echo "  Send it back: scp it to the operator laptop, e.g.  scp $ARCH <laptop>:  (or --upload to Nextcloud)."

if [ "$UPLOAD" = 1 ]; then
    URL="${NEXTCLOUD_URL:-https://cloud.lab.home.arpa}"; DIR="${NEXTCLOUD_DIR:-go1-maped}/feedback"
    opts=(--fail --show-error --silent); [ "${NEXTCLOUD_INSECURE:-0}" = 1 ] && opts+=(--insecure)
    if [ -n "${NEXTCLOUD_SHARE_TOKEN:-}" ]; then
        curl "${opts[@]}" -u "${NEXTCLOUD_SHARE_TOKEN}:" -H "X-Requested-With: XMLHttpRequest" -T "$ARCH" "$URL/public.php/webdav/$(basename "$ARCH")" && info "uploaded"
    else
        U="${NEXTCLOUD_USER:-}"; P="${NEXTCLOUD_PASS:-}"
        [ -n "$U" ] && [ -n "$P" ] || die "set NEXTCLOUD_USER and NEXTCLOUD_PASS (or NEXTCLOUD_SHARE_TOKEN)"
        curl "${opts[@]}" -u "$U:$P" -X MKCOL "$URL/remote.php/dav/files/$U/${NEXTCLOUD_DIR:-go1-maped}/" 2>/dev/null || true
        curl "${opts[@]}" -u "$U:$P" -X MKCOL "$URL/remote.php/dav/files/$U/$DIR/" 2>/dev/null || true
        curl "${opts[@]}" -u "$U:$P" -T "$ARCH" "$URL/remote.php/dav/files/$U/$DIR/$(basename "$ARCH")" && info "uploaded to $DIR"
    fi
fi
