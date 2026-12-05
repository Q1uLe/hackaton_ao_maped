#!/usr/bin/env bash
# Host-side chain (run with nohup on the remote laptop, NOT in a container):
# waits for the training container to exit, stops the selection loop in the dev container,
# then runs finalize.sh in a fresh detached 3-CPU container named onsite-train.
#   nohup bash ~/work/hackaton_ao_maped/onsite/gait_training/post_train_host.sh > ~/work/runs/gait_training/post_train.log 2>&1 &
set -u
RUNS=/srv/samvel-work/runs/gait_training
while [ "$(docker inspect -f '{{.State.Running}}' onsite-train 2>/dev/null)" = "true" ]; do sleep 60; done
echo "$(date -u) training container stopped: $(docker inspect -f '{{.State.ExitCode}}' onsite-train 2>/dev/null)"
docker logs onsite-train > "$RUNS/train_v1.container.log" 2>&1 || true
docker rm onsite-train || true
docker exec onsite-train-dev pkill -f select_checkpoints.py || true
docker run -d --name onsite-train --cpus 3 --memory 4g --user 1001:1001 -e HOME=/tmp/home \
  -v /srv/samvel-work/hackaton_ao_maped:/repo -v "$RUNS":/runs -w /repo/onsite/gait_training \
  --entrypoint bash go1-participant:t5-live-costmap-footprint \
  -c "mkdir -p /tmp/home && bash finalize.sh /runs/train_v2 3 2 > /runs/finalize.log 2>&1"
echo "$(date -u) finalize started"
while [ "$(docker inspect -f '{{.State.Running}}' onsite-train 2>/dev/null)" = "true" ]; do sleep 60; done
echo "$(date -u) finalize exit code: $(docker inspect -f '{{.State.ExitCode}}' onsite-train 2>/dev/null)"
docker rm onsite-train || true
