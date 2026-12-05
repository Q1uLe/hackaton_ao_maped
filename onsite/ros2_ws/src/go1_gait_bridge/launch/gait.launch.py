"""RL gait (go1_gait.run, no ROS inside) + ROS 2 bridge.

ros2 launch go1_gait_bridge gait.launch.py [enable_motion:=true] [config:=<json>]
    [gait_dir:=<path to onsite/gait>] [start_runtime:=true] [use_sim_time:=false]
    [runtime_port:=9870] [runtime_args:="--kp 20 --kd 0.5"]
"""

import os
import shlex

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def runtime_process(context):
    if LaunchConfiguration("start_runtime").perform(context).lower() != "true":
        return []
    gait_dir = LaunchConfiguration("gait_dir").perform(context)
    config = LaunchConfiguration("config").perform(context) or os.path.join(gait_dir, "config", "robot.json")
    cmd = ["python3", "-m", "go1_gait.run", "--config", config,
           "--set", f"io.command_bind=[\"127.0.0.1\", {LaunchConfiguration('runtime_port').perform(context)}]"]
    if LaunchConfiguration("enable_motion").perform(context).lower() == "true":
        cmd.append("--enable-motion")
    cmd += shlex.split(LaunchConfiguration("runtime_args").perform(context))
    return [ExecuteProcess(cmd=cmd, cwd=gait_dir, name="go1_gait_runtime", output="screen",
                           sigterm_timeout="3", additional_env={"OPENBLAS_NUM_THREADS": "1"})]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gait_dir", default_value=os.environ.get("GO1_GAIT_DIR", "/repo/onsite/gait"),
                              description="directory that contains the go1_gait package"),
        DeclareLaunchArgument("config", default_value="", description="runtime JSON (default <gait_dir>/config/robot.json)"),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        DeclareLaunchArgument("start_runtime", default_value="true"),
        DeclareLaunchArgument("runtime_port", default_value="9870"),
        DeclareLaunchArgument("runtime_args", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=runtime_process),
        Node(package="go1_gait_bridge", executable="gait_bridge", name="gait_bridge", output="screen",
             parameters=[{"runtime_port": ParameterValue(LaunchConfiguration("runtime_port"), value_type=int),
                          "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}]),
    ])
