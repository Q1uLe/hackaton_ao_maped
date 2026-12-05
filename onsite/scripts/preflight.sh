#!/usr/bin/env bash
# Checks of the head Jetson HOST before the first run. Read-only; prints what to fix.
#   scripts/preflight.sh
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"
ok()   { printf '  [ OK ] %s\n' "$*"; }
warn() { printf '  [WARN] %s\n' "$*"; }
bad()  { printf '  [FAIL] %s\n' "$*"; }

echo "== host"
echo "  $(uname -srm)"; [ -f /etc/nv_tegra_release ] && echo "  $(head -1 /etc/nv_tegra_release)"
free -m | awk '/Mem:|Swap:/ {printf "  %s total %s MB, free %s MB\n", $1, $2, $4}'
swap_total="$(free -m | awk '/Swap:/ {print $2}')"
[ "${swap_total:-0}" -ge 2000 ] && ok "swap >= 2 GB" || warn "swap < 2 GB: image builds on a 4 GB Nano may die (sudo fallocate -l 4G /swapfile; chmod 600; mkswap; swapon)"
df -h / "$GO1_HOST_DATA_DIR" 2>/dev/null | awk 'NR>1 {printf "  disk %s free %s (%s)\n", $6, $4, $5}' | sort -u
echo "== docker"
if d="$(docker_cmd 2>/dev/null)"; then ok "docker works ($d): $($d version --format '{{.Server.Version}}' 2>/dev/null)"
    $d images --format '  image {{.Repository}}:{{.Tag}} {{.Size}}' | grep -E "go1|base_images" || warn "no go1/base images yet"
    $d info 2>/dev/null | grep -qi "Runtimes:.*nvidia" && ok "nvidia runtime registered (not needed by the head image)" || true
else bad "docker is not usable by this user"; fi
echo "== network"
ip -br -4 addr | sed 's/^/  /'
ip -o -4 addr | grep -q "192.168.123\." && ok "robot LAN address present" || bad "no 192.168.123.x address"
ip -o -4 addr | grep -q " 10\.10\." && ok "team VLAN address present" || warn "no 10.10.x.x address (VLAN)"
for ip in 192.168.123.10 192.168.123.161 "$GO1_BODY_NANO_1" "$GO1_BODY_NANO_2"; do
    ping -c1 -W1 "$ip" >/dev/null 2>&1 && ok "ping $ip" || warn "no reply from $ip"
done
for h in registry.lab.home.arpa cloud.lab.home.arpa ntp.lab.home.arpa; do
    getent hosts "$h" >/dev/null 2>&1 && ok "DNS $h -> $(getent hosts "$h" | awk '{print $1}')" || warn "cannot resolve $h"
done
ping -c1 -W1 "$NTP_SERVER" >/dev/null 2>&1 && ok "ping NTP $NTP_SERVER" || warn "no ping reply from NTP $NTP_SERVER (ICMP may be blocked)"
echo "== kernel buffers for video over DDS"
rmax="$(sysctl -n net.core.rmem_max 2>/dev/null || echo 0)"
[ "$rmax" -ge 10485760 ] && ok "net.core.rmem_max=$rmax" || warn "net.core.rmem_max=$rmax (< 10 MB). With sudo: sysctl -w net.core.rmem_max=2147483647 net.ipv4.ipfrag_time=3 net.ipv4.ipfrag_high_thresh=134217728; without sudo leave SocketReceiveBufferSize commented in cyclonedds.xml"
echo "== devices"
ls /dev/ttyUSB* >/dev/null 2>&1 && ok "serial: $(ls /dev/ttyUSB* | tr '\n' ' ')" || warn "no /dev/ttyUSB* (lidar adapter?)"
if command -v lsusb >/dev/null; then lsusb | grep -i "8086:" | sed 's/^/  /' | grep . && ok "Intel USB device (RealSense)" || warn "no Intel (8086:*) USB device"; fi
autosuspend="$(cat /sys/module/usbcore/parameters/autosuspend 2>/dev/null || echo ?)"
echo "  usbcore.autosuspend=$autosuspend (RealSense prefers -1; set in extlinux.conf APPEND ... usbcore.autosuspend=-1, needs reboot and root)"
echo "== time"
date -u '+  UTC %F %T'; command -v chronyc >/dev/null && chronyc tracking 2>/dev/null | grep -E "Leap|System time" | sed 's/^/  /' || echo "  (no host chrony: use scripts/time_sync.sh)"
