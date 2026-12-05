#!/usr/bin/env bash
# Run on the BODY NANO HOST (not in a container): shows what holds the camera devices and
# optionally stops the stock Unitree processes. Usage: free_camera.sh [--kill]
echo "== /dev/video* holders"
ls /dev/video* 2>/dev/null || echo "no /dev/video*"
(command -v fuser >/dev/null && sudo fuser -v /dev/video* 2>&1) || true
(command -v lsof >/dev/null && sudo lsof /dev/video* 2>/dev/null) || true
echo "== stock processes known to use the cameras (from organizers' / community notes; verify on the robot)"
PAT='point_cloud_node|mqttControlNode|live_human_pose|rosnode|imageai|ipcamera|unitree_camera|UnitreeCamera'
ps aux | grep -E "$PAT" | grep -v grep
echo "== autostart scripts"
ls -la ~/Unitree/autostart 2>/dev/null || echo "~/Unitree/autostart not found (look: find / -maxdepth 4 -name autostart 2>/dev/null)"
if [ "${1:-}" = "--kill" ]; then
  echo "== stopping (SIGTERM, then SIGKILL after 3 s)"
  pkill -TERM -f "$PAT" || true
  sleep 3
  pkill -KILL -f "$PAT" 2>/dev/null || true
  ps aux | grep -E "$PAT" | grep -v grep || echo "all gone"
else
  echo "Add --kill to stop them (they come back after a reboot unless the autostart entries are disabled)."
fi
