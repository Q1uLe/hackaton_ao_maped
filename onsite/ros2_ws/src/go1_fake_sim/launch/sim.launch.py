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
        DeclareLaunchArgument('hard', default_value='false',
                              description='harsher gait/sensors (Gazebo-like): 0.2 s command latency, '
                                          'slower response, body sway +-3 deg / 1.5 cm at 1.8 Hz, '
                                          'scan noise 3 cm + 5 % dropout, more odometry noise'),
        DeclareLaunchArgument('odom_tf', default_value='true',
                              description='publish odom->base_link from the legged odometry '
                                          '(false when go1_nav odometry:=lidar)'),
        DeclareLaunchArgument('odom_topic', default_value='odom',
                              description='topic of the legged odometry (odom_driver with lidar odometry)'),
    ]

    def drift(on, off):
        from launch.substitutions import PythonExpression
        return PythonExpression([f"{on!r} if '", arg('drift'), f"' == 'true' else {off!r}"])

    def hard(on, off):
        return PythonExpression([f"{on!r} if '", arg('hard'), f"' == 'true' else {off!r}"])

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
        'publish_odom_tf': ParameterValue(arg('odom_tf'), value_type=bool),
        'cmd_delay': ParameterValue(hard('0.2', '0.0'), value_type=float),
        'gait_time_constant': ParameterValue(hard('0.45', '0.25'), value_type=float),
        'max_linear_accel': ParameterValue(hard('0.5', '0.8'), value_type=float),
        'sway_yaw': ParameterValue(hard('0.05', '0.0'), value_type=float),
        'sway_lateral': ParameterValue(hard('0.015', '0.0'), value_type=float),
        'range_noise': ParameterValue(hard('0.03', '0.01'), value_type=float),
        'dropout': ParameterValue(hard('0.05', '0.01'), value_type=float),
        'odom_topic': arg('odom_topic'),
        'odom_scale': ParameterValue(drift('[1.04, 0.92, 1.03]', '[1.0, 1.0, 1.0]'), value_type=None),
        'odom_yaw_bias': ParameterValue(PythonExpression(
            ['float("', arg('yaw_bias'), '") if "', arg('drift'), '" == "true" else 0.0']),
            value_type=float),
        'odom_lin_noise': ParameterValue(PythonExpression(
            ["(0.05 if '", arg('hard'), "' == 'true' else 0.02) if '", arg('drift'),
             "' == 'true' else 0.0"]), value_type=float),
        'odom_yaw_noise': ParameterValue(PythonExpression(
            ["(0.04 if '", arg('hard'), "' == 'true' else 0.02) if '", arg('drift'),
             "' == 'true' else 0.0"]), value_type=float),
    }
    return LaunchDescription(args + [
        Node(package='go1_fake_sim', executable='fake_sim', name='fake_sim',
             parameters=[params], output='screen'),
    ])
