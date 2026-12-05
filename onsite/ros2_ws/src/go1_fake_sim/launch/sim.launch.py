"""Start the 2D fake simulator: ros2 launch go1_fake_sim sim.launch.py world:=... layout:=..."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('go1_fake_sim')
    arg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'course.yaml')),
        DeclareLaunchArgument('layout', default_value='training',
                              description='training | scored_a | scored_b | scored_c | random | none'),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0'),
        DeclareLaunchArgument('drift', default_value='false',
                              description='enable legged-odometry drift and noise'),
        DeclareLaunchArgument('yaw_bias', default_value='0.004', description='rad/s when drift'),
        DeclareLaunchArgument('min_linear_speed', default_value='0.10'),
        DeclareLaunchArgument('min_angular_speed', default_value='0.15'),
        DeclareLaunchArgument('start_x', default_value='9999.0',
                              description='9999 = use the start pose of the world file'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
    ]

    def drift(on, off):
        from launch.substitutions import PythonExpression
        return PythonExpression([f"{on!r} if '", arg('drift'), f"' == 'true' else {off!r}"])

    from launch.substitutions import PythonExpression
    params = {
        'world': arg('world'),
        'layout': arg('layout'),
        'seed': ParameterValue(arg('seed'), value_type=int),
        'real_time_factor': ParameterValue(arg('real_time_factor'), value_type=float),
        'min_linear_speed': ParameterValue(arg('min_linear_speed'), value_type=float),
        'min_angular_speed': ParameterValue(arg('min_angular_speed'), value_type=float),
        'start_x': ParameterValue(arg('start_x'), value_type=float),
        'start_y': ParameterValue(arg('start_y'), value_type=float),
        'start_yaw': ParameterValue(arg('start_yaw'), value_type=float),
        'odom_scale': ParameterValue(drift('[1.04, 0.92, 1.03]', '[1.0, 1.0, 1.0]'), value_type=None),
        'odom_yaw_bias': ParameterValue(PythonExpression(
            ['float("', arg('yaw_bias'), '") if "', arg('drift'), '" == "true" else 0.0']),
            value_type=float),
        'odom_lin_noise': ParameterValue(drift('0.02', '0.0'), value_type=float),
        'odom_yaw_noise': ParameterValue(drift('0.02', '0.0'), value_type=float),
    }
    return LaunchDescription(args + [
        Node(package='go1_fake_sim', executable='fake_sim', name='fake_sim',
             parameters=[params], output='screen'),
    ])
