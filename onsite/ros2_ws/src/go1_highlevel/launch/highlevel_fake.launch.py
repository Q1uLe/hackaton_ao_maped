"""Driver + fake robot on localhost (local tests, no real robot)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('go1_highlevel')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_motion', default_value='true'),
        DeclareLaunchArgument('fake_port', default_value='18082'),
        Node(package='go1_highlevel', executable='fake_legged_sport', output='screen',
             arguments=['--port', LaunchConfiguration('fake_port'), '--bind', '127.0.0.1']),
        Node(package='go1_highlevel', executable='go1_highlevel_driver',
             name='go1_highlevel_driver', output='screen',
             parameters=[os.path.join(share, 'config', 'highlevel.yaml'), {
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                 'enable_motion': ParameterValue(LaunchConfiguration('enable_motion'), value_type=bool),
                 'robot_ip': '127.0.0.1',
                 'robot_port': ParameterValue(LaunchConfiguration('fake_port'), value_type=int),
                 'local_ip': '127.0.0.1',
                 'local_port': 18090,
                 'start_stand_duration': 1.0,
             }]),
    ])
