"""Autonomous run (Task 2): robot + Nav2/AMCL + ArUco + mission + bag.

  ros2 launch go1_bringup navigation.launch.py map:=/data/maps/poligon.yaml \
      route:=/data/routes/route.yaml bag_name:=scored_1 enable_motion:=true

Operator laptop: RViz2, initial pose (if needed) and ONE goal on /goal_pose. go1_mission receives
the goal and calls Nav2 (bt_navigator does not listen to /goal_pose, see ARCHITECTURE.md section 5).
Defaults: everything on except motion (enable_motion:=false until you say otherwise).
"""
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration

from go1_bringup.launch_utils import (BAG_ARGS, NAV_ARGS, ROBOT_ARGS, SENSOR_ARGS, USE_SIM_TIME, WRAPPER_ARGS,
                                      declare_args, guarded_include, passthrough)


def generate_launch_description():
    sim = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    results = {'results_dir': LaunchConfiguration('results_dir')}
    return LaunchDescription(
        declare_args(USE_SIM_TIME, WRAPPER_ARGS, ROBOT_ARGS, SENSOR_ARGS, NAV_ARGS, BAG_ARGS) + [
            guarded_include('robot', 'go1_bringup', 'robot.launch.py',
                            passthrough(USE_SIM_TIME, ROBOT_ARGS, SENSOR_ARGS), 'enable_robot'),
            guarded_include('go1_nav navigation', 'go1_nav', 'navigation.launch.py',
                            {**sim, 'map': LaunchConfiguration('map'),
                             'initial_x': LaunchConfiguration('initial_x'),
                             'initial_y': LaunchConfiguration('initial_y'),
                             'initial_yaw': LaunchConfiguration('initial_yaw'),
                             'odometry': LaunchConfiguration('odometry'),
                             'controller': LaunchConfiguration('controller'),
                             'params_file': LaunchConfiguration('nav_params'),
                             'depth_obstacles': LaunchConfiguration('depth_obstacles')}, 'enable_nav'),
            guarded_include('go1_aruco', 'go1_aruco', 'aruco.launch.py', {**sim, **results}, 'enable_aruco'),
            guarded_include('go1_mission', 'go1_mission', 'mission.launch.py',
                            {**sim, **results, 'route': LaunchConfiguration('route')}, 'enable_mission'),
            guarded_include('bag', 'go1_bringup', 'bag.launch.py', passthrough(BAG_ARGS), 'enable_bag'),
        ])
