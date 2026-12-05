"""Gazebo -> on-site contract adapters (test bench only).

  ros2 launch go1_gazebo_bridge adapters.launch.py odom_source:=lidar cameras:=true

* static TF base_link -> trunk (identity; the simulator's body frame is trunk)
* sim_odometry: /odom + TF odom -> base_link (team lidar+IMU odometry, or ground truth)
* image_compressor: /camera/image_raw/compressed -> /camera/color/image_raw/compressed (front camera
  rename, rate limited). The side cameras need nothing: the simulator already publishes JPEG on
  /camera_left/image_raw/compressed and /camera_right/image_raw/compressed (contract topics).
The lidar needs no relay: the simulator URDF override (onsite/gazebo/sim_overrides) publishes
/scan_raw in frame `laser` (child of trunk) directly. /imu/data comes from the simulator.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    arg = LaunchConfiguration
    sim = {'use_sim_time': ParameterValue(arg('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('odom_source', default_value='lidar', description='lidar | ground_truth'),
        DeclareLaunchArgument('cameras', default_value='true', description='start the JPEG republisher'),
        DeclareLaunchArgument('camera_rate', default_value='5.0', description='max JPEG rate per stream, Hz (sim time)'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='base_link_to_trunk',
             arguments=['--frame-id', 'base_link', '--child-frame-id', 'trunk'], parameters=[sim]),
        Node(package='go1_gazebo_bridge', executable='sim_odometry', name='sim_odometry', output='screen',
             parameters=[sim, {'source': arg('odom_source')}]),
        Node(package='go1_gazebo_bridge', executable='image_compressor', name='image_compressor', output='screen',
             parameters=[sim, {'max_rate_hz': ParameterValue(arg('camera_rate'), value_type=float)}],
             condition=IfCondition(arg('cameras'))),
    ])
