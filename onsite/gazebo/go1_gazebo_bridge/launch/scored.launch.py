"""Scored-run rehearsal in Gazebo: adapters + the REAL scored-run entry point
go1_bringup/navigation.launch.py with enable_robot:=false (go1_nav localization + Nav2, go1_aruco,
go1_mission, bag), use_sim_time:=true. The operator goal is sent by gt_monitor (scripts/scored_run.sh).

nav_params:=<yaml> (A/B tests of Nav2 parameters): go1_bringup cannot pass a params file, so then the
same four parts are included directly (go1_nav navigation.launch.py params_file:=..., go1_aruco,
go1_mission, go1_bringup bag.launch.py).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(pkg, name, args):
    path = os.path.join(get_package_share_directory(pkg), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def _stack(context):
    arg = LaunchConfiguration
    get = lambda n: arg(n).perform(context)  # noqa: E731
    names = ['map', 'route', 'results_dir', 'bag_dir', 'bag_name', 'enable_bag', 'enable_aruco', 'enable_mission',
             'initial_x', 'initial_y', 'initial_yaw']
    if not get('nav_params'):
        return [_include('go1_bringup', 'navigation.launch.py',
                         dict({n: arg(n) for n in names}, use_sim_time='true', enable_robot='false'))]
    sim = {'use_sim_time': 'true'}
    actions = [_include('go1_nav', 'navigation.launch.py',
                        dict(sim, map=arg('map'), params_file=arg('nav_params'), initial_x=arg('initial_x'),
                             initial_y=arg('initial_y'), initial_yaw=arg('initial_yaw')))]
    if get('enable_aruco') == 'true':
        actions.append(_include('go1_aruco', 'aruco.launch.py', dict(sim, results_dir=arg('results_dir'))))
    if get('enable_mission') == 'true':
        actions.append(_include('go1_mission', 'mission.launch.py',
                                dict(sim, results_dir=arg('results_dir'), route=arg('route'))))
    if get('enable_bag') == 'true':
        actions.append(_include('go1_bringup', 'bag.launch.py', {'bag_dir': arg('bag_dir'), 'bag_name': arg('bag_name')}))
    return actions


def generate_launch_description():
    me = get_package_share_directory('go1_gazebo_bridge')
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('map'), DeclareLaunchArgument('route', default_value=''),
        DeclareLaunchArgument('results_dir', default_value='/runs/results'),
        DeclareLaunchArgument('bag_dir', default_value='/runs/bags'),
        DeclareLaunchArgument('bag_name', default_value=''),
        DeclareLaunchArgument('enable_bag', default_value='true'),
        DeclareLaunchArgument('enable_aruco', default_value='true'),
        DeclareLaunchArgument('enable_mission', default_value='true'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0'),
        DeclareLaunchArgument('odom_source', default_value='lidar'),
        DeclareLaunchArgument('cameras', default_value='true'),
        DeclareLaunchArgument('nav_params', default_value='', description='Nav2 params yaml; empty = go1_bringup'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(me, 'launch', 'adapters.launch.py')),
                                 launch_arguments={'odom_source': arg('odom_source'),
                                                   'cameras': arg('cameras')}.items()),
        OpaqueFunction(function=_stack),
    ])
