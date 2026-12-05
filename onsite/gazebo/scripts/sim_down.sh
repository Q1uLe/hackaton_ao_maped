#!/bin/bash
# Stop the simulator (and optionally the stack container) started by onsite/gazebo scripts.
#   bash onsite/gazebo/scripts/sim_down.sh          # simulator only
#   ALL=1 bash onsite/gazebo/scripts/sim_down.sh    # simulator + stack container
NAME=${SIM_NAME:-onsite-gazebo-sim}
STACK=${STACK_NAME:-onsite-gazebo}
if docker ps -a --format '{{.Names}}' | grep -qx "$NAME"; then
  docker stop --time 10 "$NAME" >/dev/null 2>&1 || true
  docker rm -f "$NAME" >/dev/null 2>&1 || true
  echo "stopped $NAME"
fi
if [ "${ALL:-0}" = 1 ] && docker ps -a --format '{{.Names}}' | grep -qx "$STACK"; then
  docker rm -f "$STACK" >/dev/null && echo "removed $STACK"
fi
df -h / | tail -1
