"""Record the rosbag required by the spec (section 6).

  ros2 launch go1_bringup bag.launch.py bag_name:=scored_1

Topics: config/bag_topics.yaml (+ bag_extra_topics). Topics that do not exist yet are picked
up when they appear. This is the only recorder: go1_nav/record.launch.py just includes this file. Stop with Ctrl+C: launch forwards SIGINT and waits for the bag to close.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo, OpaqueFunction

from go1_bringup.launch_utils import BAG_ARGS, declare_args, default_bag_name, get_arg, load_bag_topics


def bag_actions(context):
    required, optional = load_bag_topics()
    extra = [t.strip() for t in get_arg(context, 'bag_extra_topics').split(',') if t.strip()]
    topics = list(dict.fromkeys(required + optional + extra))
    name = get_arg(context, 'bag_name') or default_bag_name()
    bag_dir = get_arg(context, 'bag_dir')
    os.makedirs(bag_dir, exist_ok=True)
    out = os.path.join(bag_dir, name)
    if os.path.exists(out):
        raise RuntimeError(f'bag "{out}" already exists; choose another bag_name')
    qos = os.path.join(get_package_share_directory('go1_bringup'), 'config', 'bag_qos.yaml')
    cmd = ['ros2', 'bag', 'record', '-o', out, '-s', get_arg(context, 'bag_storage'),
           '--max-cache-size', '104857600', '--qos-profile-overrides-path', qos] + topics
    return [
        LogInfo(msg=f'[go1_bringup] recording {len(topics)} topics into {out}'),
        ExecuteProcess(cmd=cmd, output='screen', sigterm_timeout='30', sigkill_timeout='45'),
    ]


def generate_launch_description():
    return LaunchDescription(declare_args(BAG_ARGS) + [OpaqueFunction(function=bag_actions)])
