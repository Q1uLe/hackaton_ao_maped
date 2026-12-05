"""Smoke test: adapters + go1_nav mapping (scan_filter + slam_toolbox) + Nav2 navigation servers on the
map that SLAM builds on the fly (no map_server / AMCL). Goals: /navigate_to_pose (gt_monitor mode:=nav2).

  ros2 launch go1_gazebo_bridge smoke.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    nav = get_package_share_directory('go1_nav')
    me = get_package_share_directory('go1_gazebo_bridge')
    arg = LaunchConfiguration
    params = RewrittenYaml(source_file=arg('params_file'), convert_types=True, param_rewrites={
        'use_sim_time': 'true',
        'default_nav_to_pose_bt_xml': os.path.join(nav, 'config', 'bt', 'navigate_to_pose.xml')})
    nav_cmd = [('cmd_vel', 'cmd_vel_nav')]
    names = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']

    def node(pkg, exe, name, remap=()):
        return Node(package=pkg, executable=exe, name=name, output='screen', parameters=[params],
                    remappings=list(remap))

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(nav, 'config', 'nav2.yaml')),
        DeclareLaunchArgument('odom_source', default_value='lidar'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(me, 'launch', 'adapters.launch.py')),
                                 launch_arguments={'odom_source': arg('odom_source'), 'cameras': 'false'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'mapping.launch.py')),
                                 launch_arguments={'use_sim_time': 'true'}.items()),
        node('go1_nav', 'cmd_vel_gate', 'cmd_vel_gate'),
        node('nav2_controller', 'controller_server', 'controller_server', nav_cmd),
        node('nav2_planner', 'planner_server', 'planner_server'),
        node('nav2_behaviors', 'behavior_server', 'behavior_server', nav_cmd),
        node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', [('goal_pose', 'goal_pose_nav2')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': names,
                                           'bond_timeout': 20.0}]),
    ])
