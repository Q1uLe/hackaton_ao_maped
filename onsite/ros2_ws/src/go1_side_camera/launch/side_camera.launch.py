from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # (name, default, description, python type)
    args = [
        ('camera_name', 'camera_left', 'camera_left | camera_right: topic /<name>/image_raw/compressed and frame_id', str),
        ('source', 'sdk', 'sdk | test_pattern (synthetic frames with an ArUco marker, no SDK)', str),
        ('device_node', '0', '/dev/video<N> of this camera on this Nano (find with probe_camera)', int),
        ('config_file', '', 'optional UnitreeCameraSDK yaml (overrides frame size/rate)', str),
        ('eye', 'left', 'left | right | stereo: which eye of the stereo pair to publish', str),
        ('swap_eyes', 'false', 'swap the meaning of left/right if the eyes turn out mirrored', bool),
        ('use_rectified', 'false', 'use SDK rectified frames instead of raw', bool),
        ('frame_width', '1856', 'raw side-by-side frame width (both eyes)', int),
        ('frame_height', '800', 'raw frame height', int),
        ('fps', '30', 'camera capture rate', int),
        ('publish_rate', '15.0', 'published frames per second (0 = every frame)', float),
        ('jpeg_quality', '80', 'JPEG quality 1..100', int),
        ('scale', '1.0', 'downscale factor (0,1]', float),
        ('rotate', '0', 'rotate clockwise 0|90|180|270', int),
        ('flip', 'none', 'none|horizontal|vertical|both', str),
        ('stamp_source', 'auto', 'auto | sdk | ros', str),
        ('publish_camera_info', 'false', 'publish an approximate /<name>/camera_info', bool),
        ('test_marker_id', '7', 'ArUco id rendered in test_pattern mode', int),
        ('use_sim_time', 'false', 'use simulated time (local tests only)', bool),
    ]
    decl = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h, _ in args]
    params = {n: ParameterValue(LaunchConfiguration(n), value_type=t) for n, _, _, t in args}
    node = Node(
        package='go1_side_camera',
        executable='side_camera_node',
        name=[LaunchConfiguration('camera_name'), '_driver'],
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[params],
    )
    return LaunchDescription(decl + [node])
