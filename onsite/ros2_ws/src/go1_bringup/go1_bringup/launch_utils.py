"""Helpers shared by the go1_bringup launch files.

Kept in a Python package (not in launch/) because launch files cannot import
each other. Nothing here talks to hardware.
"""
import math
import os
from datetime import datetime

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Everything the host mounts lives under one data directory (see scripts/run_head.sh).
DATA_DIR = os.environ.get('GO1_DATA_DIR', '/data')

TRUE_VALUES = ('1', 'true', 'yes', 'on')

# (name, default, description) for sensors.launch.py. robot.launch.py and the
# wrappers re-declare the same list so that `--show-args` works everywhere.
SENSOR_ARGS = [
    ('enable_lidar', 'true', 'start the LDROBOT lidar driver'),
    ('lidar_model', 'LD19', 'LD06 | LD19 | STL27L (only the product name and baud rate differ)'),
    ('lidar_port', '/dev/ttyUSB0', 'serial port of the lidar (USB-UART adapter)'),
    ('lidar_baud', '', 'serial baud rate; empty = model default (230400 for LD06/LD19, 921600 for STL27L)'),
    ('lidar_frame', 'laser', 'frame_id of the scan'),
    ('lidar_topic', 'scan_raw', 'topic of the raw scan (contract: /scan_raw)'),
    ('lidar_scan_dir', 'true', 'true = counter-clockwise (ROS convention); flip if the map is mirrored'),
    ('lidar_crop_enable', 'false', 'mask rays inside [lidar_crop_min, lidar_crop_max] degrees (done by go1_nav/scan_filter too)'),
    ('lidar_crop_min', '135.0', 'angle crop start, degrees'),
    ('lidar_crop_max', '225.0', 'angle crop end, degrees'),
    ('enable_realsense', 'true', 'start the RealSense D435 driver'),
    ('rs_name', 'camera', 'camera_name of realsense2_camera; keep "camera" (topics /camera/..., frame camera_link)'),
    ('rs_serial', '', 'D435 serial number; empty = first device'),
    ('rs_color_profile', '640x480x15', 'colour stream WxHxFPS'),
    ('rs_enable_depth', 'false', 'also publish the depth stream (costs CPU and USB bandwidth)'),
    ('rs_depth_profile', '640x480x15', 'depth stream WxHxFPS (used only with rs_enable_depth:=true)'),
    ('depth_obstacles', 'false', 'obstacles below the lidar from RealSense depth: turns the depth stream on at '
     'rs_depth_small_profile (unless rs_enable_depth:=true) and the depth_layer in go1_nav costmaps'),
    ('rs_depth_small_profile', '424x240x6', 'depth WxHxFPS used by depth_obstacles:=true (cheap on the Jetson Nano)'),
    ('rs_republish', 'false', 'start image_transport republish raw->compressed (only if the driver itself does not publish /compressed)'),
    ('enable_static_tf', 'true', 'publish static TF base_link->laser/camera_link/camera_left/camera_right'),
    ('extrinsics_file', '', 'YAML with sensor offsets; empty = go1_bringup/config/extrinsics.yaml'),
]

ROBOT_ARGS = [
    ('mode', 'stock', 'stock = go1_highlevel (Legged_sport), rl = go1_gait_bridge (own RL gait)'),
    ('enable_sensors', 'true', 'include sensors.launch.py'),
    ('enable_driver', 'true', 'start the motion driver of the selected mode'),
    ('enable_motion', 'false', 'SAFETY: the driver sends motion commands only when true'),
    ('odometry', 'driver', 'driver = /odom + TF odom->base_link from the stock driver (HighState); '
     'lidar = go1_nav lidar_odom (scan matching + IMU yaw), the driver TF is off and its odometry '
     'goes to /odom_driver. mode:=rl has no driver odometry: use lidar'),
]

BAG_ARGS = [
    ('enable_bag', 'true', 'record a rosbag (spec section 6)'),
    ('bag_dir', os.path.join(DATA_DIR, 'bags'), 'directory for bags'),
    ('bag_name', '', 'bag name; empty = run_YYYYmmdd_HHMMSS'),
    ('bag_storage', 'sqlite3', 'sqlite3 | mcap (mcap needs ros-humble-rosbag2-storage-mcap on the reader side too)'),
    ('bag_extra_topics', '', 'extra topics, comma separated'),
]

NAV_ARGS = [
    ('map', os.path.join(DATA_DIR, 'maps', 'latest.yaml'), 'map yaml for AMCL (navigation)'),
    ('route', os.path.join(DATA_DIR, 'routes', 'route.yaml'), 'route yaml for go1_mission'),
    ('results_dir', os.path.join(DATA_DIR, 'results'), 'where aruco/mission write result files'),
    ('initial_x', '0.0', 'initial AMCL pose x in the map frame (go1_nav navigation)'),
    ('initial_y', '0.0', 'initial AMCL pose y'),
    ('initial_yaw', '0.0', 'initial AMCL pose yaw, rad'),
    ('controller', 'dwb', 'Nav2 controller profile: dwb = go1_nav/config/nav2_dwb.yaml, '
     'rpp = go1_nav/config/nav2.yaml (Regulated Pure Pursuit)'),
    ('nav_params', '', 'full path of a Nav2 parameter file; overrides controller (A/B tests)'),
    ('enable_nav', 'true', 'include go1_nav (SLAM or Nav2)'),
    ('enable_aruco', 'true', 'include go1_aruco'),
    ('enable_mission', 'true', 'include go1_mission'),
]

WRAPPER_ARGS = [
    ('enable_robot', 'true', 'include robot.launch.py (sensors + motion driver)'),
]

USE_SIM_TIME = [('use_sim_time', 'false', 'use /clock (local tests only; real robot = false)')]


def with_defaults(group, overrides):
    """Copy of an argument group with some defaults replaced."""
    return [(n, overrides.get(n, d), t) for n, d, t in group]


def declare_args(*groups):
    """DeclareLaunchArgument for every (name, default, description) in the groups."""
    seen = set()
    actions = []
    for group in groups:
        for name, default, description in group:
            if name in seen:
                continue
            seen.add(name)
            actions.append(DeclareLaunchArgument(name, default_value=default, description=description))
    return actions


def passthrough(*groups):
    """{name: LaunchConfiguration(name)} for launch_arguments of an include."""
    return {name: LaunchConfiguration(name) for group in groups for name, _, _ in group}


def is_true(value):
    return str(value).strip().lower() in TRUE_VALUES


def get_arg(context, name):
    return LaunchConfiguration(name).perform(context)


def package_launch_file(package, launch_file):
    """Absolute path of <package>/share/<package>/launch/<launch_file> or a clear error."""
    try:
        share = get_package_share_directory(package)
    except PackageNotFoundError as exc:
        raise RuntimeError(
            f'[go1_bringup] package "{package}" is not installed in this image/workspace. '
            f'Build it, or switch this part off with its enable_* launch argument.') from exc
    path = os.path.join(share, 'launch', launch_file)
    if not os.path.isfile(path):
        raise RuntimeError(f'[go1_bringup] {path} does not exist (package "{package}" has no {launch_file}). '
                           f'Fix the name or switch this part off with its enable_* launch argument.')
    return path


def guarded_include(label, package, launch_file, arguments, enable_arg, when=None):
    """Include <package>/launch/<launch_file> if `enable_arg` is true.

    `when(get)` is an optional extra condition; `get(name)` returns a launch argument as str.
    A missing package or file raises at launch time when the part is enabled (a robot must
    never silently start without a driver); a disabled part is only logged.
    """
    def _setup(context):
        def get(name):
            return get_arg(context, name)

        if not is_true(get(enable_arg)) or (when is not None and not when(get)):
            return [LogInfo(msg=f'[go1_bringup] {label}: skipped')]
        path = package_launch_file(package, launch_file)
        return [
            LogInfo(msg=f'[go1_bringup] {label}: {package}/{launch_file}'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path),
                launch_arguments=list(arguments.items())),
        ]

    return OpaqueFunction(function=_setup)


def load_extrinsics(path):
    """Read extrinsics.yaml -> {child_frame: {'parent', 'xyz', 'rpy'(rad)}}. Validates shapes."""
    with open(path, 'r') as handle:
        data = yaml.safe_load(handle) or {}
    result = {}
    for child, spec in (data.get('transforms') or {}).items():
        xyz = [float(v) for v in spec['xyz']]
        rpy_deg = [float(v) for v in spec.get('rpy_deg', [0.0, 0.0, 0.0])]
        if len(xyz) != 3 or len(rpy_deg) != 3:
            raise ValueError(f'{path}: transform "{child}" needs xyz[3] and rpy_deg[3]')
        result[child] = {
            'parent': str(spec.get('parent', 'base_link')),
            'xyz': xyz,
            'rpy': [math.radians(v) for v in rpy_deg],
        }
    return result


def static_tf_node(child, spec):
    x, y, z = spec['xyz']
    roll, pitch, yaw = spec['rpy']
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f'static_tf_{child}',
        arguments=['--x', f'{x}', '--y', f'{y}', '--z', f'{z}',
                   '--roll', f'{roll}', '--pitch', f'{pitch}', '--yaw', f'{yaw}',
                   '--frame-id', spec['parent'], '--child-frame-id', child],
        output='log')


def default_extrinsics_path():
    return os.path.join(get_package_share_directory('go1_bringup'), 'config', 'extrinsics.yaml')


def load_bag_topics():
    path = os.path.join(get_package_share_directory('go1_bringup'), 'config', 'bag_topics.yaml')
    with open(path, 'r') as handle:
        data = yaml.safe_load(handle)
    return list(data.get('required', [])), list(data.get('optional', []))


def default_bag_name():
    return datetime.now().strftime('run_%Y%m%d_%H%M%S')
