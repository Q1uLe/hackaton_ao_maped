import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory('go1_aruco'), 'config', 'aruco.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_cfg),
        DeclareLaunchArgument('results_dir', default_value='/tmp/go1_results'),
        DeclareLaunchArgument('dictionary', default_value='DICT_4X4_50'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='go1_aruco', executable='aruco_detector', name='aruco_detector',
             output='screen',
             parameters=[LaunchConfiguration('config'),
                         {'results_dir': LaunchConfiguration('results_dir'),
                          'dictionary': LaunchConfiguration('dictionary'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
