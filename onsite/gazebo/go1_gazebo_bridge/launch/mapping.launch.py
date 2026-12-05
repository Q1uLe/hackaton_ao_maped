"""Mapping run in Gazebo: adapters + go1_nav mapping.launch.py (scan_filter + slam_toolbox).
The scripted operator (scripted_driver) and the map saving are started by scripts/mapping_run.sh.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav = get_package_share_directory('go1_nav')
    me = get_package_share_directory('go1_gazebo_bridge')
    return LaunchDescription([
        DeclareLaunchArgument('odom_source', default_value='lidar'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(me, 'launch', 'adapters.launch.py')),
                                 launch_arguments={'odom_source': LaunchConfiguration('odom_source'),
                                                   'cameras': 'false'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'mapping.launch.py')),
                                 launch_arguments={'use_sim_time': 'true'}.items()),
    ])
