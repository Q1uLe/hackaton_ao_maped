import math
import os

import pytest

from go1_bringup.launch_utils import is_true, load_extrinsics

EXTRINSICS = os.path.join(os.path.dirname(__file__), '..', 'config', 'extrinsics.yaml')


def test_extrinsics_has_contract_frames():
    tf = load_extrinsics(EXTRINSICS)
    assert set(tf) == {'laser', 'camera_link', 'camera_left', 'camera_right'}
    assert all(spec['parent'] == 'base_link' for spec in tf.values())


def test_extrinsics_degrees_to_radians():
    tf = load_extrinsics(EXTRINSICS)
    assert tf['camera_left']['rpy'][2] == pytest.approx(math.pi / 2)
    assert tf['camera_right']['rpy'][2] == pytest.approx(-math.pi / 2)


def test_bad_shape_rejected(tmp_path):
    bad = tmp_path / 'bad.yaml'
    bad.write_text('transforms:\n  laser: {xyz: [0, 0]}\n')
    with pytest.raises(ValueError):
        load_extrinsics(str(bad))


def test_is_true():
    assert is_true('True') and is_true(' 1 ') and not is_true('false') and not is_true('')


def test_new_switches_default_off():
    from go1_bringup.launch_utils import ROBOT_ARGS, SENSOR_ARGS
    sensors = {n: d for n, d, _ in SENSOR_ARGS}
    robot = {n: d for n, d, _ in ROBOT_ARGS}
    assert sensors['depth_obstacles'] == 'false'
    assert sensors['rs_depth_small_profile'] == '424x240x6'
    assert robot['odometry'] == 'driver'


def test_lidar_odometry_moves_driver_odom(tmp_path, monkeypatch):
    """odometry:=lidar: the stock driver gets publish_tf false and odom_topic /odom_driver."""
    import importlib.util
    import os

    import yaml
    here = os.path.dirname(__file__)
    spec = importlib.util.spec_from_file_location(
        'robot_launch', os.path.join(here, '..', 'launch', 'robot.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    share = tmp_path / 'go1_highlevel'
    (share / 'config').mkdir(parents=True)
    src = os.path.join(here, '..', '..', 'go1_highlevel', 'config', 'highlevel.yaml')
    (share / 'config' / 'highlevel.yaml').write_text(open(src).read())
    monkeypatch.setattr(mod, 'get_package_share_directory', lambda pkg: str(share))
    path = mod._driver_params_without_odom()
    params = yaml.safe_load(open(path))['go1_highlevel_driver']['ros__parameters']
    os.remove(path)
    assert params['odom_topic'] == '/odom_driver' and params['publish_tf'] is False
    assert params['enable_motion'] is False            # everything else unchanged
