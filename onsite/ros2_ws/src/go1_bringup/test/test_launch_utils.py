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
