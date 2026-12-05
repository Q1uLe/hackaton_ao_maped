from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('route', default_value='',
                              description='route YAML; empty = go straight to the goal'),
        DeclareLaunchArgument('results_dir', default_value='/tmp/go1_results'),
        DeclareLaunchArgument('rearm_after_done', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='go1_mission', executable='mission_manager', name='mission_manager',
             output='screen',
             parameters=[{'route': LaunchConfiguration('route'),
                          'results_dir': LaunchConfiguration('results_dir'),
                          'rearm_after_done': LaunchConfiguration('rearm_after_done'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
