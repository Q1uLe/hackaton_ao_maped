"""aruco_replay on synthetic frames (folder) and on a small synthetic rosbag2."""
import json
import os

import cv2
import numpy as np
import pytest

from go1_aruco import replay
from go1_aruco.core import Undistorter, decode_gray
from go1_aruco.synth import render, render_fisheye


def make_frames(tmp_path, n=12):
    rng = np.random.default_rng(2)
    for cam, mid, size_px in (('camera_left', 4, 60), ('camera_right', 9, 12)):
        d = tmp_path / cam
        d.mkdir()
        for i in range(n):
            data, _, _ = render('DICT_4X4_50', mid, size_px, yaw_deg=10, noise_sigma=2, rng=rng)
            (d / ('%03d.jpg' % i)).write_bytes(data)
    return tmp_path


def test_folder_replay_confirms_and_reports_rejections(tmp_path, capsys):
    root = make_frames(tmp_path)
    out = tmp_path / 'ann'
    rc = replay.main(['--frames', str(root), '--annotate', str(out), '--json', str(tmp_path / 'r.json'),
                      '--set', 'min_side_px=25', '--sweep', 'min_side_px=8,25'])
    txt = capsys.readouterr().out
    assert rc == 0
    assert 'CONFIRMED id=4 by camera_left' in txt
    assert 'camera_right' in txt and "'size'" in txt      # small marker rejected by the size guard
    assert 'CONFIRMED IDS' in txt and '[4]' in txt
    assert 'min_side_px=8 -> confirmed [4, 9]' in txt or 'min_side_px=8 -> confirmed [4]' in txt
    assert any(f.endswith('.jpg') for f in os.listdir(out))
    rep = json.load(open(tmp_path / 'r.json'))
    assert rep['confirmed_ids'] == [4] and rep['cams']['camera_left']['frames'] > 0


def test_rate_limit_is_simulated(tmp_path, capsys):
    root = make_frames(tmp_path)
    replay.main(['--frames', str(root), '--fps', '20', '--set', 'max_rate_hz=5.0'])
    assert 'skipped by rate limit' in capsys.readouterr().out


def test_undistort_calibration_file_and_guess(tmp_path):
    K = np.array([[240.0, 0, 232.0], [0, 240.0, 200.0], [0, 0, 1]])
    D = np.array([0.12, -0.08, 0.03, -0.005])
    calib = tmp_path / 'cal.yaml'
    calib.write_text('model: fisheye\nimage_size: [464, 400]\nK: [240,0,232,0,240,200,0,0,1]\n'
                     'D: [0.12,-0.08,0.03,-0.005]\nbalance: 1.0\nout_scale: 1.5\n')
    rng = np.random.default_rng(4)
    data, _ = render_fisheye('DICT_4X4_50', 21, 40, (400, 330), K, D, rng=rng)
    from go1_aruco.core import build_detector, build_stream_processor
    for params in ({'camera.calibration': str(calib)}, {'camera.guess_fisheye_hfov_deg': 110.0}):
        get = lambda k, dv, p=params: p.get(k, dv)
        sp = build_stream_processor(get, 'camera', build_detector(get))
        gray, ok, _ = sp.process(data)
        assert [d.id for d in ok] == [21], params
        assert gray.shape == (600, 696)        # out_scale 1.5 (guess default) / calibrated 1.5


def test_undistorter_standard_model_and_camera_info_format():
    c = {'distortion_model': 'plumb_bob', 'image_width': 640, 'image_height': 480,
         'camera_matrix': {'data': [500, 0, 320, 0, 500, 240, 0, 0, 1]},
         'distortion_coefficients': {'data': [-0.2, 0.05, 0, 0, 0]}}
    u = Undistorter.from_dict(c)
    out = u(np.full((480, 640), 128, np.uint8))
    assert out.shape == (480, 640)
    out2 = u(np.full((240, 320), 128, np.uint8))         # other size: intrinsics are scaled
    assert out2.shape == (240, 320)


def test_bag_replay(tmp_path, capsys):
    rosbag2_py = pytest.importorskip('rosbag2_py')
    import rclpy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CompressedImage
    uri = str(tmp_path / 'bag')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=uri, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    w.create_topic(rosbag2_py.TopicMetadata(name='/camera_left/image_raw/compressed',
                                            type='sensor_msgs/msg/CompressedImage',
                                            serialization_format='cdr'))
    rng = np.random.default_rng(3)
    for i in range(10):
        data, _, _ = render('DICT_4X4_50', 6, 60, rng=rng)
        m = CompressedImage()
        m.format = 'jpeg'
        m.data = data
        w.write('/camera_left/image_raw/compressed', serialize_message(m), int(1e9 * i * 0.2))
    del w
    rc = replay.main(['--bag', uri])
    txt = capsys.readouterr().out
    assert rc == 0 and 'CONFIRMED id=6 by camera_left' in txt
