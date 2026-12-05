"""Node-level test: synthetic publisher on three streams -> unique list, debug topics, CPU."""
import json
import threading
import time

import numpy as np
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go1_aruco.aruco_detector import ArucoDetectorNode
from go1_aruco.synth import negative_image, render

TOPICS = {'camera_left': '/camera_left/image_raw/compressed',
          'camera_right': '/camera_right/image_raw/compressed',
          'camera': '/camera/color/image_raw/compressed'}


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_three_streams(ros, tmp_path):
    from rclpy.parameter import Parameter
    node = ArucoDetectorNode(parameter_overrides=[
        Parameter('results_dir', value=str(tmp_path)),
        Parameter('max_rate_hz', value=8.0),
        Parameter('debug_rate_hz', value=2.0),
        Parameter('min_side_px', value=25.0)])
    helper = rclpy.create_node('synthetic_cams')
    got = {'unique': None, 'det': [], 'debug': {}}
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    helper.create_subscription(String, '/aruco/unique_ids',
                               lambda m: got.__setitem__('unique', json.loads(m.data)['ids']), latched)
    helper.create_subscription(String, '/aruco/detections',
                               lambda m: got['det'].append(json.loads(m.data)), 10)
    for cam in TOPICS:
        helper.create_subscription(
            CompressedImage, '/aruco/debug/%s/compressed' % cam,
            lambda m, c=cam: got['debug'].__setitem__(c, len(m.data)), 1)
    pubs = {c: helper.create_publisher(CompressedImage, t, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)) for c, t in TOPICS.items()}
    reset = helper.create_client(Trigger, '/aruco_detector/reset')

    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    ex.add_node(helper)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    rng = np.random.default_rng(5)
    truth = {'camera_left': 3, 'camera_right': 7, 'camera': 12}
    size = {'camera_left': (464, 400), 'camera_right': (464, 400), 'camera': (640, 480)}
    frames = []
    for i in range(40):  # 4 s at 10 Hz per stream; marker jitters a bit; a decoy frame mixed in
        for cam, mid in truth.items():
            data, _, _ = render('DICT_4X4_50', mid, 70, size=size[cam], yaw_deg=20 + i % 5,
                                noise_sigma=2, rng=rng)
            frames.append((cam, data))
    neg, _ = negative_image('randbits', (464, 400), rng)
    cpu0, t0 = time.process_time(), time.time()
    for k in range(40):
        for cam in TOPICS:
            data = frames[k * 3 + list(TOPICS).index(cam)][1]
            m = CompressedImage()
            m.format = 'jpeg'
            m.data = neg if k % 7 == 3 else data
            pubs[cam].publish(m)
        time.sleep(0.1)
    time.sleep(0.5)
    wall = time.time() - t0
    cpu = time.process_time() - cpu0

    frames_done = sum(s.frames for s in node.streams.values())
    cpu_in_node = sum(s.cpu_s for s in node.streams.values())
    print('\nframes processed=%d  node CPU per frame=%.1f ms  (wall %.1fs, process cpu %.2fs)'
          % (frames_done, 1e3 * cpu_in_node / max(frames_done, 1), wall, cpu))
    for s in node.streams.values():
        print('  %-13s frames=%d rate_dropped=%d  %.1f ms/frame cpu'
              % (s.name, s.frames, s.rate_dropped, 1e3 * s.cpu_s / max(s.frames, 1)))
    assert got['unique'] == [3, 7, 12]
    assert set(got['debug']) == set(TOPICS)
    assert any(d['ids'] for d in got['det'])
    saved = json.load(open(str(tmp_path / 'aruco_unique_ids.json')))
    assert saved['ids'] == [3, 7, 12] and saved['details']['3']['camera'] == 'camera_left'

    # reset service clears the list
    assert reset.wait_for_service(2.0)
    fut = reset.call_async(Trigger.Request())
    t_end = time.time() + 3
    while not fut.done() and time.time() < t_end:
        time.sleep(0.05)
    assert fut.result().success
    time.sleep(0.3)
    assert got['unique'] == []
    ex.shutdown()
    node.destroy_node()
    helper.destroy_node()
