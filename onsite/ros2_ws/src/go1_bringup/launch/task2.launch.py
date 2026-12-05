"""Task 2 (autonomous navigation), scored run. Alias of navigation.launch.py with the same arguments.

  ros2 launch go1_bringup task2.launch.py map:=<yaml> route:=<yaml> bag_name:=scored_1 enable_motion:=true
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from go1_bringup.launch_utils import (BAG_ARGS, NAV_ARGS, ROBOT_ARGS, SENSOR_ARGS, USE_SIM_TIME, WRAPPER_ARGS,
                                      declare_args, package_launch_file, passthrough)


def generate_launch_description():
    groups = (USE_SIM_TIME, WRAPPER_ARGS, ROBOT_ARGS, SENSOR_ARGS, NAV_ARGS, BAG_ARGS)
    return LaunchDescription(
        declare_args(*groups) + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(package_launch_file('go1_bringup', 'navigation.launch.py')),
                launch_arguments=list(passthrough(*groups).items())),
        ])
