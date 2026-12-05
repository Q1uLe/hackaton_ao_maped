"""Operator laptop: RViz2 with the go1 view + mission state text marker.

  ros2 launch go1_nav rviz.launch.py
Needs on the laptop: rviz2, nav2_rviz_plugins (AMCL particles), compressed_image_transport
(camera streams), and the same ROS_DOMAIN_ID / RMW as the robot.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('go1_nav')
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(share, 'rviz', 'go1.rviz')),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', LaunchConfiguration('rviz_config')], parameters=[sim]),
        Node(package='go1_nav', executable='state_marker', name='mission_state_marker',
             output='screen', parameters=[sim]),
    ])
