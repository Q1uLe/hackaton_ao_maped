"""Record the scored attempt: thin wrapper around go1_bringup/bag.launch.py (one recorder,
one topic list: go1_bringup/config/bag_topics.yaml).

  ros2 launch go1_nav record.launch.py dir:=/data/bags prefix:=attempt1
Kept for the old argument names; on the robot go1_bringup navigation.launch.py already
records (enable_bag:=true), so do not start both.
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(context):
    prefix = LaunchConfiguration('prefix').perform(context)
    path = os.path.join(get_package_share_directory('go1_bringup'), 'launch', 'bag.launch.py')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=[
        ('bag_dir', LaunchConfiguration('dir')),
        ('bag_name', f'{prefix}_{time.strftime("%Y%m%d_%H%M%S")}'),
        ('bag_extra_topics', LaunchConfiguration('extra_topics')),
    ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dir', default_value='/data/bags'),
        DeclareLaunchArgument('prefix', default_value='go1_run'),
        DeclareLaunchArgument('extra_topics', default_value='',
                              description='comma separated extra topics'),
        OpaqueFunction(function=_include),
    ])
