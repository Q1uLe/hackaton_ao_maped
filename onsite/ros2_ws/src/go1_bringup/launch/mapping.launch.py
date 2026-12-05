"""Mapping run (training): robot + slam_toolbox, drive by hand through /cmd_vel.

  ros2 launch go1_bringup mapping.launch.py enable_motion:=true
  # drive:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  # save :  ros2 run go1_nav save_map --ros-args -p dir:=/data/maps -p name:=<name>
  #        (pgm+yaml + slam_toolbox pose graph); then clean: ros2 run go1_nav clean_map ...

Mode defaults to stock (the RL gait is not needed for mapping). go1_nav starts the scan filter
and slam_toolbox only (no drivers). ArUco and the bag are optional here (off by default).
"""
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration

from go1_bringup.launch_utils import (BAG_ARGS, NAV_ARGS, ROBOT_ARGS, SENSOR_ARGS, USE_SIM_TIME, WRAPPER_ARGS,
                                      declare_args, guarded_include, passthrough, with_defaults)

OFF = {'enable_bag': 'false', 'enable_aruco': 'false', 'enable_mission': 'false'}


def generate_launch_description():
    nav_args = with_defaults(NAV_ARGS, OFF)
    bag_args = with_defaults(BAG_ARGS, OFF)
    sim = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription(
        declare_args(USE_SIM_TIME, WRAPPER_ARGS, ROBOT_ARGS, SENSOR_ARGS, nav_args, bag_args) + [
            guarded_include('robot', 'go1_bringup', 'robot.launch.py',
                            passthrough(USE_SIM_TIME, ROBOT_ARGS, SENSOR_ARGS), 'enable_robot'),
            guarded_include('go1_nav mapping', 'go1_nav', 'mapping.launch.py',
                            {**sim, 'odometry': LaunchConfiguration('odometry')}, 'enable_nav'),
            guarded_include('go1_aruco', 'go1_aruco', 'aruco.launch.py',
                            {**sim, 'results_dir': LaunchConfiguration('results_dir')}, 'enable_aruco'),
            guarded_include('bag', 'go1_bringup', 'bag.launch.py', passthrough(BAG_ARGS), 'enable_bag'),
        ])
