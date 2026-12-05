"""Mapping during training: scan_filter + slam_toolbox (online async). No drivers.

  ros2 launch go1_nav mapping.launch.py
  ... drive the robot through the whole course (teleop -> /cmd_vel) ...
  ros2 run go1_nav save_map --ros-args -p dir:=/data/maps -p name:=course

odometry:=lidar starts go1_nav lidar_odom (TF odom->base_link from /scan + IMU yaw) for SLAM;
the robot driver must then not publish that TF (go1_bringup odometry:=lidar handles it).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('go1_nav')
    arg = LaunchConfiguration
    sim = {'use_sim_time': ParameterValue(arg('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('slam_params',
                              default_value=os.path.join(share, 'config', 'slam.yaml')),
        DeclareLaunchArgument('scan_filter_params',
                              default_value=os.path.join(share, 'config', 'scan_filter.yaml')),
        Node(package='go1_nav', executable='scan_filter', name='scan_filter', output='screen',
             parameters=[arg('scan_filter_params'), sim]),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', parameters=[arg('slam_params'), sim]),
        DeclareLaunchArgument('odometry', default_value='driver', description='driver | lidar'),
        DeclareLaunchArgument('lidar_odom_params',
                              default_value=os.path.join(share, 'config', 'lidar_odom.yaml')),
        Node(package='go1_nav', executable='lidar_odom', name='lidar_odom', output='screen',
             parameters=[arg('lidar_odom_params'), sim],
             condition=LaunchConfigurationEquals('odometry', 'lidar')),
    ])
