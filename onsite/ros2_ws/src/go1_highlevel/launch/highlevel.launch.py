import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('go1_highlevel')
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'highlevel.yaml')),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('odom_source', default_value='position'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('robot_ip', default_value='192.168.123.161'),
        DeclareLaunchArgument('robot_port', default_value='8082'),
        DeclareLaunchArgument('local_ip', default_value=''),
    ]
    node = Node(
        package='go1_highlevel', executable='go1_highlevel_driver', name='go1_highlevel_driver',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'enable_motion': ParameterValue(LaunchConfiguration('enable_motion'), value_type=bool),
                'odom_source': ParameterValue(LaunchConfiguration('odom_source'), value_type=str),
                'publish_tf': ParameterValue(LaunchConfiguration('publish_tf'), value_type=bool),
                'robot_ip': ParameterValue(LaunchConfiguration('robot_ip'), value_type=str),
                'robot_port': ParameterValue(LaunchConfiguration('robot_port'), value_type=int),
                'local_ip': ParameterValue(LaunchConfiguration('local_ip'), value_type=str),
            },
        ],
    )
    return LaunchDescription(args + [node])
