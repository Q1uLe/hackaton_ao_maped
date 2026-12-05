"""Sensors + motion driver of the selected mode.

  ros2 launch go1_bringup robot.launch.py mode:=stock enable_motion:=false
  ros2 launch go1_bringup robot.launch.py mode:=rl

stock : go1_highlevel/highlevel.launch.py  (HighCmd -> 192.168.123.161:8082, Legged_sport gait)
rl    : go1_gait_bridge/gait.launch.py     (own RL gait -> Go1Client.send_safe -> 192.168.123.10:8007)

The two modes are mutually exclusive and never started together. Every part has an
enable_* argument. enable_motion defaults to false: nothing moves until it is set to true.

odometry:=lidar (go1_nav lidar_odom owns /odom and TF odom->base_link): the stock driver is
started with publish_tf:=false and a copy of its params with odom_topic /odom_driver (kept
for comparison in the bag). The RL gait bridge publishes no odometry at all.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from go1_bringup.launch_utils import (ROBOT_ARGS, SENSOR_ARGS, USE_SIM_TIME, declare_args, get_arg,
                                      guarded_include, passthrough)

DRIVER_NODE = 'go1_highlevel_driver'


def _odometry(context):
    value = get_arg(context, 'odometry').strip().lower()
    if value not in ('driver', 'lidar'):
        raise RuntimeError(f'odometry must be "driver" or "lidar", got "{value}"')
    return value


def _driver_params_without_odom(odom_topic='/odom_driver'):
    """Copy of go1_highlevel/config/highlevel.yaml with the odometry moved away from /odom."""
    src = os.path.join(get_package_share_directory('go1_highlevel'), 'config', 'highlevel.yaml')
    with open(src) as handle:
        data = yaml.safe_load(handle)
    params = data[DRIVER_NODE]['ros__parameters']
    params['odom_topic'] = odom_topic
    params['publish_tf'] = False
    fd, path = tempfile.mkstemp(prefix='highlevel_lidar_odom_', suffix='.yaml')
    with os.fdopen(fd, 'w') as handle:
        yaml.safe_dump(data, handle)
    return path


def _mode_is(expected):
    def check(get):
        mode = get('mode').strip().lower()
        if mode not in ('stock', 'rl'):
            raise RuntimeError(f'mode must be "stock" or "rl", got "{mode}"')
        return mode == expected
    return check


def _stock_driver(context):
    driver_args = {
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'enable_motion': LaunchConfiguration('enable_motion'),
    }
    actions = []
    if _odometry(context) == 'lidar' and _mode_is('stock')(lambda n: get_arg(context, n)) \
            and get_arg(context, 'enable_driver').strip().lower() in ('1', 'true', 'yes', 'on'):
        driver_args['publish_tf'] = 'false'
        driver_args['params_file'] = _driver_params_without_odom()
        actions.append(LogInfo(msg='[go1_bringup] odometry:=lidar: stock driver TF off, '
                                   'its odometry on /odom_driver'))
    actions.append(guarded_include('driver stock', 'go1_highlevel', 'highlevel.launch.py',
                                   driver_args, 'enable_driver', when=_mode_is('stock')))
    return actions


def _rl_note(context):
    if _mode_is('rl')(lambda n: get_arg(context, n)) and _odometry(context) == 'driver':
        return [LogInfo(msg='[go1_bringup] mode:=rl publishes no /odom and no TF odom->base_link; '
                            'for navigation use odometry:=lidar')]
    return []


def generate_launch_description():
    driver_args = {
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'enable_motion': LaunchConfiguration('enable_motion'),
    }
    return LaunchDescription(
        declare_args(USE_SIM_TIME, ROBOT_ARGS, SENSOR_ARGS) + [
            guarded_include('sensors', 'go1_bringup', 'sensors.launch.py',
                            passthrough(USE_SIM_TIME, SENSOR_ARGS), 'enable_sensors'),
            OpaqueFunction(function=_stock_driver),
            guarded_include('driver rl', 'go1_gait_bridge', 'gait.launch.py',
                            driver_args, 'enable_driver', when=_mode_is('rl')),
            OpaqueFunction(function=_rl_note),
        ])
