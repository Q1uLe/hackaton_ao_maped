"""Unit tests for go1_nav pure functions (no ROS graph needed)."""

import math
import os
import sys

import numpy as np

from go1_nav.cmd_vel_gate import gate
from go1_nav.scan_filter import filter_ranges

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools'))
import clean_map  # noqa: E402


def test_gate_deadband_and_bump():
    assert gate(0.03, 0.0, 0.0, 0.12, 0.25, 0.35, 0.7) == (0.0, 0.0, 0.0)
    vx, vy, wz = gate(0.08, 0.0, 0.1, 0.12, 0.25, 0.35, 0.7)
    assert math.isclose(vx, 0.12) and vy == 0.0 and math.isclose(wz, 0.1)   # walking: wz passes
    vx, vy, _ = gate(0.0, -0.07, 0.0, 0.12, 0.25, 0.35, 0.7)
    assert vx == 0.0 and math.isclose(vy, -0.12)
    assert gate(0.0, 0.0, 0.1, 0.12, 0.25, 0.35, 0.7) == (0.0, 0.0, 0.0)
    assert gate(0.0, 0.0, -0.15, 0.12, 0.25, 0.35, 0.7)[2] == -0.25
    vx, vy, wz = gate(0.5, 0.5, 2.0, 0.12, 0.25, 0.35, 0.7)
    assert math.isclose(math.hypot(vx, vy), 0.35) and wz == 0.7
    # never a non-zero linear speed below the minimum
    for v in np.linspace(-0.4, 0.4, 81):
        vx, vy, _ = gate(v, 0.0, 0.0, 0.12, 0.25, 0.35, 0.7)
        assert vx == 0.0 or abs(vx) >= 0.12 - 1e-9


def test_scan_filter_ranges_sectors_box():
    n = 360
    inc = 2 * math.pi / n
    r = np.full(n, 2.0)
    r[0] = 0.05          # too close -> nan
    r[1] = 20.0          # too far -> inf
    r[2] = np.inf        # missing -> inf
    r[180] = 0.2         # behind the laser (angle 0): inside the body box
    out, counts = filter_ranges(r, -math.pi, inc, 0.1, 12.0,
                                sectors=[(math.radians(80), math.radians(100))],
                                box=(-0.33, 0.38, -0.17, 0.17), mount=(0.1, 0.0, 0.0))
    assert math.isnan(out[0]) and math.isinf(out[1]) and math.isinf(out[2])
    # index 180 is angle 0 (forward): 0.1 + 0.2 = 0.3 < 0.38 -> masked by the box
    assert math.isnan(out[180])
    sector_idx = [i for i in range(n) if 80 <= math.degrees(-math.pi + i * inc) % 360 <= 100]
    assert all(math.isnan(out[i]) for i in sector_idx)
    assert counts['sector'] == len(sector_idx)
    assert out[300] == np.float32(2.0)


def test_scan_filter_sector_wraps():
    n = 8
    out, _ = filter_ranges([1.0] * n, -math.pi, 2 * math.pi / n, 0.1, 12.0,
                           sectors=[(math.radians(170), math.radians(-170))])
    assert math.isnan(out[0]) and not math.isnan(out[4])


def test_clean_map_keeps_walls(tmp_path):
    h, w = 60, 100                          # 5 cm cells, origin (0, 0)
    img = np.full((h, w), 254, dtype=np.uint8)
    img[0, :] = img[-1, :] = 0              # walls (rows = y, row 0 = top)
    img[:, 0] = img[:, -1] = 0
    img[28:32, 48:52] = 0                   # movable obstacle in the middle
    img[1:6, 20] = 0                        # wall stub touching the top wall
    meta = {'resolution': 0.05, 'origin': [0.0, 0.0, 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.25, 'image': 'm.pgm'}
    region = [[(0.1, 0.1), (4.9, 0.1), (4.9, 2.9), (0.1, 2.9)]]
    out, stats = clean_map.clean(img, meta, region)
    assert (out[28:32, 48:52] == 254).all()     # obstacle removed
    assert (out[0, :] == 0).all()               # walls kept
    assert (out[1:6, 20] == 0).all()            # blob touching the wall is kept
    out2, _ = clean_map.clean(img, meta, region, force=True)
    assert (out2[2:6, 20] == 254).all()      # row 1 lies outside the region
    # PGM round trip
    clean_map.write_pgm(str(tmp_path / 'm.pgm'), out)
    assert (clean_map.read_pgm(str(tmp_path / 'm.pgm')) == out).all()
