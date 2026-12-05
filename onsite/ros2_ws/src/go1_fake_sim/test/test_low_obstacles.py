"""Low obstacles: invisible to the simulated lidar, visible to fake_depth -> go1_nav depth_obstacles."""

import math
import os

import numpy as np
import pytest

from go1_fake_sim.world import World

WORLD = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'course.yaml')


def test_lidar_does_not_see_low_obstacles_but_collides():
    w = World.from_file(WORLD, 'low_a')
    # from (4.0, 0) looking +x: the low box at x = 4.95..5.45 is skipped by the lidar
    d = w.raycast(4.0, 0.0, np.array([0.0]), 12.0)[0]
    assert d > 6.0
    d_low, h = w.raycast_low(4.0, 0.0, np.array([0.0]))
    assert abs(d_low[0] - 0.95) < 1e-6 and abs(h[0] - 0.15) < 1e-9
    fp = (-0.33, 0.38, -0.17, 0.17)
    assert w.clearance(4.7, 0.0, 0.0, fp) < 0.0         # the body overlaps the low box


def test_fake_depth_low_box_detected_by_depth_obstacles():
    proj_mod = pytest.importorskip('go1_nav.depth_obstacles')
    from go1_fake_sim.fake_depth import DepthRenderer
    w = World.from_file(WORLD, 'low_a')
    for pitch in (0.0, 15.0):
        r = DepthRenderer(w, pitch_deg=pitch)
        img = r.render(3.8, 0.0, 0.0, np.random.default_rng(0))
        K = [[r.fx, 0, r.cx], [0, r.fy, r.cy], [0, 0, 1]]
        p = proj_mod.DepthProjector(K, r.w, r.h, r.R, r.cam, base_height=0.30)
        ranges, st = p.scan(p.sample(img))
        ahead = int(math.floor((0.0 - p.angle_min) / p.inc + 0.5))
        # box front face at x = 4.95: 1.15 m from base_link
        assert abs(ranges[ahead] - 1.15) < 0.08, (pitch, ranges[ahead], st)


def test_fake_depth_node_constructs():
    """The node itself starts (parameter declarations, timers, TF), not only the renderer."""
    rclpy = pytest.importorskip('rclpy')
    from go1_fake_sim.fake_depth import FakeDepth
    rclpy.init(args=['--ros-args', '-p', 'world:=' + os.path.abspath(WORLD), '-p', 'layout:=low_a'])
    try:
        node = FakeDepth()
        node.destroy_node()
    finally:
        rclpy.shutdown()
