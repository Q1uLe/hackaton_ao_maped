"""Sensors of the head Jetson: LDROBOT lidar, RealSense D435, static TF.

  ros2 launch go1_bringup sensors.launch.py lidar_model:=LD19 lidar_port:=/dev/ttyUSB0

Publishes /scan_raw (frame laser), /camera/color/image_raw[/compressed] (frame camera_*),
and static TF from config/extrinsics.yaml. With depth_obstacles:=true (or rs_enable_depth:=true)
also /camera/depth/image_rect_raw + /camera/depth/camera_info (frame camera_depth_optical_frame).
The side cameras run on other computers.
"""
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node

from go1_bringup.launch_utils import (SENSOR_ARGS, USE_SIM_TIME, declare_args, default_extrinsics_path,
                                      get_arg, is_true, load_extrinsics, static_tf_node)

LIDAR_PRODUCTS = {'LD06': 'LDLiDAR_LD06', 'LD19': 'LDLiDAR_LD19', 'STL27L': 'LDLiDAR_STL27L'}
LIDAR_DEFAULT_BAUD = {'LD06': 230400, 'LD19': 230400, 'STL27L': 921600}


def lidar_nodes(context):
    model = get_arg(context, 'lidar_model').strip().upper()
    if model not in LIDAR_PRODUCTS:
        raise RuntimeError(f'lidar_model must be one of {sorted(LIDAR_PRODUCTS)}, got "{model}"')
    baud_text = get_arg(context, 'lidar_baud').strip()
    baud = int(baud_text) if baud_text else LIDAR_DEFAULT_BAUD[model]
    return [Node(
        package='ldlidar_stl_ros2',
        executable='ldlidar_stl_ros2_node',
        name='ldlidar',
        output='screen',
        # The driver exits when the serial port is missing or silent; retry instead of dying.
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            'product_name': LIDAR_PRODUCTS[model],
            'topic_name': get_arg(context, 'lidar_topic'),
            'frame_id': get_arg(context, 'lidar_frame'),
            'port_name': get_arg(context, 'lidar_port'),
            'port_baudrate': baud,
            'laser_scan_dir': is_true(get_arg(context, 'lidar_scan_dir')),
            'enable_angle_crop_func': is_true(get_arg(context, 'lidar_crop_enable')),
            'angle_crop_min': float(get_arg(context, 'lidar_crop_min')),
            'angle_crop_max': float(get_arg(context, 'lidar_crop_max')),
        }])]


def realsense_nodes(context):
    name = get_arg(context, 'rs_name')
    # depth_obstacles:=true needs the depth stream; a small profile keeps USB and CPU load low
    full_depth = is_true(get_arg(context, 'rs_enable_depth'))
    enable_depth = full_depth or is_true(get_arg(context, 'depth_obstacles'))
    depth_profile = get_arg(context, 'rs_depth_profile' if full_depth else 'rs_depth_small_profile')
    parameters = {
        'camera_name': name,
        'serial_no': get_arg(context, 'rs_serial'),
        'initial_reset': False,
        'enable_color': True,
        'rgb_camera.color_profile': get_arg(context, 'rs_color_profile'),
        'rgb_camera.color_format': 'RGB8',
        'enable_depth': enable_depth,
        'depth_module.depth_profile': depth_profile,
        'enable_infra': False,
        'enable_infra1': False,
        'enable_infra2': False,
        'enable_gyro': False,
        'enable_accel': False,
        'pointcloud.enable': False,
        'align_depth.enable': False,
        # The driver publishes camera_link -> camera_*_optical_frame; base_link -> camera_link comes
        # from extrinsics.yaml.
        'publish_tf': True,
        'wait_for_device_timeout': 30.0,
        'reconnect_timeout': 6.0,
    }
    # Empty namespace + name "camera" give /camera/color/image_raw (+ /compressed from image_transport),
    # as in the contract. The default launch file of realsense2_camera uses namespace "camera" as well,
    # which would give /camera/camera/...; that is why this node is started directly.
    nodes = [Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        namespace='',
        name=name,
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        emulate_tty=True,
        parameters=[parameters])]
    if is_true(get_arg(context, 'rs_republish')):
        nodes.append(Node(
            package='image_transport',
            executable='republish',
            name='rs_republish',
            output='log',
            arguments=['raw', 'compressed'],
            remappings=[('in', f'/{name}/color/image_raw'), ('out', f'/{name}/color/image_raw')]))
    return nodes


def tf_nodes(context):
    path = get_arg(context, 'extrinsics_file') or default_extrinsics_path()
    return [static_tf_node(child, spec) for child, spec in load_extrinsics(path).items()]


def _when(arg, builder):
    def _setup(context):
        return builder(context) if is_true(get_arg(context, arg)) else []
    return OpaqueFunction(function=_setup)


def generate_launch_description():
    return LaunchDescription(
        declare_args(USE_SIM_TIME, SENSOR_ARGS) + [
            _when('enable_lidar', lidar_nodes),
            _when('enable_realsense', realsense_nodes),
            _when('enable_static_tf', tf_nodes),
        ])
