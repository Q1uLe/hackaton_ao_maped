"""Localization on a saved map + Nav2 (no drivers, no RViz).

  ros2 launch go1_nav navigation.launch.py map:=/data/maps/course_clean.yaml \
      initial_x:=0.0 initial_y:=0.0 initial_yaw:=0.0

Nodes: scan_filter (/scan_raw -> /scan), map_server, amcl, planner, controller,
behaviors (spin/backup/wait), bt_navigator, waypoint_follower, cmd_vel_gate
(/cmd_vel_nav -> /cmd_vel, enforces the minimal walking speed), lifecycle managers.
bt_navigator listens to /goal_pose_nav2 (NOT /goal_pose: that one belongs to go1_mission).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    share = get_package_share_directory('go1_nav')
    arg = LaunchConfiguration
    use_sim_time = arg('use_sim_time')
    args = [
        DeclareLaunchArgument('map', description='map yaml (cleaned map recommended)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'nav2.yaml')),
        DeclareLaunchArgument('scan_filter_params',
                              default_value=os.path.join(share, 'config', 'scan_filter.yaml')),
        DeclareLaunchArgument('bt_xml', default_value=os.path.join(
            share, 'config', 'bt', 'navigate_to_pose.xml')),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
    ]
    params = RewrittenYaml(
        source_file=arg('params_file'),
        param_rewrites={
            'use_sim_time': use_sim_time,
            'yaml_filename': arg('map'),
            'default_nav_to_pose_bt_xml': arg('bt_xml'),
            'x': arg('initial_x'),
            'y': arg('initial_y'),
            'yaw': arg('initial_yaw'),
        },
        convert_types=True)
    sim = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}
    ros_args = ['--ros-args', '--log-level', arg('log_level')]
    nav_cmd = [('cmd_vel', 'cmd_vel_nav')]
    localization = ['map_server', 'amcl']
    navigation = ['controller_server', 'planner_server', 'behavior_server',
                  'bt_navigator', 'waypoint_follower']

    def node(pkg, exe, name, remap=(), extra=()):
        return Node(package=pkg, executable=exe, name=name, output='screen',
                    parameters=[params, *extra], remappings=list(remap), arguments=ros_args)

    return LaunchDescription(args + [
        Node(package='go1_nav', executable='scan_filter', name='scan_filter', output='screen',
             parameters=[arg('scan_filter_params'), sim], arguments=ros_args),
        node('go1_nav', 'cmd_vel_gate', 'cmd_vel_gate'),
        node('nav2_map_server', 'map_server', 'map_server'),
        node('nav2_amcl', 'amcl', 'amcl'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[sim, {'autostart': ParameterValue(arg('autostart'), value_type=bool),
                               'node_names': localization, 'bond_timeout': 10.0}]),
        node('nav2_controller', 'controller_server', 'controller_server', nav_cmd),
        node('nav2_planner', 'planner_server', 'planner_server'),
        node('nav2_behaviors', 'behavior_server', 'behavior_server', nav_cmd),
        node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator',
             [('goal_pose', 'goal_pose_nav2')]),
        node('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[sim, {'autostart': ParameterValue(arg('autostart'), value_type=bool),
                               'node_names': navigation, 'bond_timeout': 10.0}]),
    ])
