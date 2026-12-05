"""Sensors + motion driver of the selected mode.

  ros2 launch go1_bringup robot.launch.py mode:=stock enable_motion:=false
  ros2 launch go1_bringup robot.launch.py mode:=rl

stock : go1_highlevel/highlevel.launch.py  (HighCmd -> 192.168.123.161:8082, Legged_sport gait)
rl    : go1_gait_bridge/gait.launch.py     (own RL gait -> Go1Client.send_safe -> 192.168.123.10:8007)

The two modes are mutually exclusive and never started together. Every part has an
enable_* argument. enable_motion defaults to false: nothing moves until it is set to true.
"""
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration

from go1_bringup.launch_utils import (ROBOT_ARGS, SENSOR_ARGS, USE_SIM_TIME, declare_args, guarded_include,
                                      passthrough)


def _mode_is(expected):
    def check(get):
        mode = get('mode').strip().lower()
        if mode not in ('stock', 'rl'):
            raise RuntimeError(f'mode must be "stock" or "rl", got "{mode}"')
        return mode == expected
    return check


def generate_launch_description():
    driver_args = {
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'enable_motion': LaunchConfiguration('enable_motion'),
    }
    return LaunchDescription(
        declare_args(USE_SIM_TIME, ROBOT_ARGS, SENSOR_ARGS) + [
            guarded_include('sensors', 'go1_bringup', 'sensors.launch.py',
                            passthrough(USE_SIM_TIME, SENSOR_ARGS), 'enable_sensors'),
            guarded_include('driver stock', 'go1_highlevel', 'highlevel.launch.py',
                            driver_args, 'enable_driver', when=_mode_is('stock')),
            guarded_include('driver rl', 'go1_gait_bridge', 'gait.launch.py',
                            driver_args, 'enable_driver', when=_mode_is('rl')),
        ])
