#!/usr/bin/env bash
set -eo pipefail
source /opt/go1/env.sh

mode=$1
bag=$2
value=$3
if [[ "$mode" == record ]]; then
    # The recorder only subscribes, including to command topics if another node publishes them.
    status=0
    timeout --signal=INT --kill-after=20s "${value}s" ros2 bag record -s sqlite3 -o "$bag" \
        --qos-profile-overrides-path /bag_qos.yaml \
        /odom /odom_driver /imu/data /joint_states /tf /tf_static /scan /scan_raw \
        /cmd_vel /highlevel/status /gait_bridge/state || status=$?
    [[ "$status" == 0 || "$status" == 124 ]] || exit "$status"
fi

ros2 bag info "$bag"
if [[ "$mode" == record ]]; then value=''; fi
python3 - "$bag/metadata.yaml" "$value" <<'PY'
import sys
import yaml

with open(sys.argv[1], encoding="utf-8") as metadata:
    info = yaml.safe_load(metadata)["rosbag2_bagfile_information"]
counts = {topic["topic_metadata"]["name"]: topic["message_count"]
          for topic in info["topics_with_message_count"]}
sensors = ("/odom", "/odom_driver", "/imu/data", "/joint_states", "/scan", "/scan_raw")
for name in sensors:
    print(f"{name}: {counts.get(name, 0)} messages")
expected = sys.argv[2]
if expected and not counts.get(expected):
    sys.exit(f"FAIL: no messages on {expected}")
if not expected and not any(counts.get(name) for name in sensors):
    sys.exit("FAIL: no odometry or sensor data recorded")
PY
