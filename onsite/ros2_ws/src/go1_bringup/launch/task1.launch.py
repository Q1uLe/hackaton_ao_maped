"""Task 1 (gait): own RL gait, velocity commands by hand through /cmd_vel.

  ros2 launch go1_bringup task1.launch.py enable_motion:=true
  # then, from another terminal in the same container:
  #   ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"

The stock Unitree gait is forbidden in Task 1, so mode is fixed to "rl". Lidar and cameras are not
needed for the corridor/turn/arc scenario and are off by default; the bag is off by default.
Switch them on with enable_sensors:=true / enable_bag:=true if you want logs for the judges.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from go1_bringup.launch_utils import (BAG_ARGS, ROBOT_ARGS, SENSOR_ARGS, USE_SIM_TIME, declare_args,
                                      guarded_include, package_launch_file, passthrough, with_defaults)


def generate_launch_description():
    robot_args = [a for a in with_defaults(ROBOT_ARGS, {'enable_sensors': 'false'}) if a[0] != 'mode']
    bag_args = with_defaults(BAG_ARGS, {'enable_bag': 'false', 'bag_name': ''})
    robot_launch_args = {
        **passthrough(USE_SIM_TIME, robot_args, SENSOR_ARGS),
        'mode': 'rl',  # fixed: the stock gait must not be used in Task 1
    }
    return LaunchDescription(
        declare_args(USE_SIM_TIME, robot_args, SENSOR_ARGS, bag_args) + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(package_launch_file('go1_bringup', 'robot.launch.py')),
                launch_arguments=list(robot_launch_args.items())),
            guarded_include('bag', 'go1_bringup', 'bag.launch.py', passthrough(BAG_ARGS), 'enable_bag'),
        ])
