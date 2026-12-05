"""Unit tests for the fake simulator geometry."""

import math
import os

import numpy as np

from go1_fake_sim.sim_node import stamp_of
from go1_fake_sim.world import World

WORLD = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'course.yaml')


def test_raycast_start_corridor():
    w = World.from_file(WORLD, 'training')
    r = w.raycast(0.0, 0.0, np.array([math.pi / 2, -math.pi / 2, math.pi]), 12.0)
    assert abs(r[0] - 0.5) < 1e-6 and abs(r[1] - 0.5) < 1e-6   # corridor walls at +-0.5
    assert abs(r[2] - 1.5) < 1e-6                                # end wall at x = -1.5


def test_raycast_cylinder():
    w = World.from_file(WORLD, 'training')
    r = w.raycast(6.1, -1.5, np.array([math.pi / 2]), 12.0)     # towards cylinder (6.1, 0)
    assert abs(r[0] - 1.3) < 1e-3


def test_clearance():
    w = World.from_file(WORLD, 'training')
    fp = (-0.33, 0.38, -0.17, 0.17)
    assert abs(w.clearance(0.0, 0.0, 0.0, fp) - 0.33) < 0.011
    assert w.clearance(0.0, 0.4, 0.0, fp) < 0.0                  # body through the wall


def test_layouts_differ_and_random_is_seeded():
    a = World.from_file(WORLD, 'training').movable
    b = World.from_file(WORLD, 'scored_b').movable
    assert a != b
    r1 = World.from_file(WORLD, 'random', 3).movable
    r2 = World.from_file(WORLD, 'random', 3).movable
    assert r1 == r2 and len(r1) > 0


def test_stamp_rounding():
    s = stamp_of(0.99999999999)
    assert s.sec == 1 and s.nanosec == 0
