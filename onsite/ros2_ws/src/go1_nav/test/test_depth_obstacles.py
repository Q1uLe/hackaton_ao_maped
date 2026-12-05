"""depth_obstacles core on synthetic depth images (no ROS): floor, low box, wall, invalid pixels."""

import math

import numpy as np

from go1_nav.depth_obstacles import DepthProjector, depth_image_to_m

W, H = 424, 240                      # D435 small depth profile (424x240)
FX = (W / 2) / math.tan(math.radians(87.0) / 2)
FY = (H / 2) / math.tan(math.radians(58.0) / 2)
K = [[FX, 0, W / 2], [0, FY, H / 2], [0, 0, 1]]
OPT_TO_BASE = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
CAM = np.array([0.28, 0.0, 0.05])     # extrinsics.yaml camera_link
BASE_H = 0.30                         # base_link above the floor


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def camera(pitch_deg=0.0):
    """R, t of the optical frame in base_link; positive pitch = looking down."""
    return rot_y(math.radians(pitch_deg)) @ OPT_TO_BASE, CAM


def render(R, t, boxes=(), wall_x=None, floor=True):
    """Exact depth image (m) of a scene in base_link: floor plane, axis-aligned boxes
    (x0, x1, y0, y1, height above floor) and an infinite wall at x = wall_x."""
    vv, uu = np.meshgrid(np.arange(H), np.arange(W), indexing='ij')
    rays = np.stack(((uu - K[0][2]) / FX, (vv - K[1][2]) / FY, np.ones_like(uu, float)), -1)
    rays = rays.reshape(-1, 3) @ R.T
    depth = np.full(len(rays), np.inf)
    fz = -BASE_H
    with np.errstate(divide='ignore', invalid='ignore'):
        if floor:
            s = (fz - t[2]) / rays[:, 2]
            depth = np.where((rays[:, 2] < 0) & (s > 0), np.minimum(depth, s), depth)
        if wall_x is not None:
            s = (wall_x - t[0]) / rays[:, 0]
            depth = np.where((rays[:, 0] > 0) & (s > 0), np.minimum(depth, s), depth)
        for x0, x1, y0, y1, h in boxes:
            lo = np.array([x0, y0, fz])
            hi = np.array([x1, y1, fz + h])
            t1 = (lo - t) / rays
            t2 = (hi - t) / rays
            tn = np.nanmax(np.minimum(t1, t2), axis=1)
            tf = np.nanmin(np.maximum(t1, t2), axis=1)
            ok = (tf >= tn) & (tf > 0)
            depth = np.where(ok, np.minimum(depth, np.maximum(tn, 0)), depth)
    depth[~np.isfinite(depth)] = 0.0          # no return
    return depth.reshape(H, W).astype(np.float32)


def project(R, t, **kw):
    return DepthProjector(K, W, H, R, t, base_height=BASE_H, **kw)


def bin_of(p, angle):
    return int(math.floor((angle - p.angle_min) / p.inc + 0.5))


def test_floor_only_marks_nothing_and_clears():
    R, t = camera(0.0)
    p = project(R, t)
    ranges, st = p.scan(p.sample(render(R, t)))
    assert st['bins_hit'] == 0
    assert np.isinf(ranges[bin_of(p, 0.0)])                 # straight ahead: seen, free
    assert st['bins_clear'] > 0.8 * p.nbins - 10           # most of the view is clear
    assert np.isnan(ranges[0]) or np.isinf(ranges[0])


def test_floor_only_pitched_camera():
    R, t = camera(20.0)                                     # head looking down 20 deg
    p = project(R, t)
    ranges, st = p.scan(p.sample(render(R, t)))
    assert st['bins_hit'] == 0
    assert p.near_floor_distance() < project(*camera(0.0)).near_floor_distance()


def test_low_box_is_marked_at_its_distance():
    R, t = camera(0.0)
    p = project(R, t)
    box = (1.20, 1.60, -0.25, 0.25, 0.15)                  # 15 cm high, 1.2 m ahead
    ranges, st = p.scan(p.sample(render(R, t, boxes=[box])))
    c = bin_of(p, 0.0)
    assert abs(ranges[c] - 1.20) < 0.06
    # angular extent: about +-atan(0.25 / 1.2) = +-11.8 deg
    hit = np.flatnonzero(np.isfinite(ranges))
    assert math.degrees(p.angle_min + hit.min() * p.inc) < -9
    assert math.degrees(p.angle_min + hit.max() * p.inc) > 9
    assert np.isinf(ranges[bin_of(p, math.radians(-30))])  # floor beside it stays clear


def test_low_box_seen_by_pitched_camera_too():
    R, t = camera(15.0)
    p = project(R, t)
    box = (0.90, 1.20, -0.2, 0.2, 0.10)
    ranges, _ = p.scan(p.sample(render(R, t, boxes=[box])))
    assert abs(ranges[bin_of(p, 0.0)] - 0.90) < 0.06


def test_box_beyond_max_range_is_not_marked():
    R, t = camera(0.0)
    p = project(R, t, max_range=1.8)
    ranges, st = p.scan(p.sample(render(R, t, boxes=[(2.5, 2.9, -0.3, 0.3, 0.2)])))
    assert st['bins_hit'] == 0


def test_wall_is_marked():
    R, t = camera(0.0)
    p = project(R, t)
    ranges, st = p.scan(p.sample(render(R, t, wall_x=1.5)))
    c = bin_of(p, 0.0)
    assert abs(ranges[c] - 1.5) < 0.05
    side = bin_of(p, math.radians(25))
    assert abs(ranges[side] - 1.5 / math.cos(math.radians(25))) < 0.08


def test_invalid_pixels_give_no_information():
    R, t = camera(0.0)
    p = project(R, t)
    img = render(R, t, boxes=[(1.2, 1.6, -0.25, 0.25, 0.15)])
    img[:, : W // 2] = 0.0                                  # left half of the image black
    img[0, 0] = np.nan
    ranges, st = p.scan(p.sample(img))
    left = bin_of(p, math.radians(30))                      # image left = base +y
    assert np.isnan(ranges[left])                           # not cleared, not marked
    right = bin_of(p, math.radians(-30))
    assert np.isinf(ranges[right])


def test_all_invalid_is_all_nan():
    R, t = camera(0.0)
    p = project(R, t)
    ranges, st = p.scan(p.sample(np.zeros((H, W), np.float32)))
    assert np.isnan(ranges).all() and st['valid'] == 0


def test_floor_noise_below_band_is_ignored():
    R, t = camera(0.0)
    p = project(R, t)
    rng = np.random.default_rng(0)
    img = render(R, t)
    img = img * (1 + rng.normal(0, 0.01, img.shape)).astype(np.float32)   # 1 % depth noise
    _, st = p.scan(p.sample(img))
    assert st['bins_hit'] == 0


def test_16uc1_and_32fc1_decoding():
    mm = np.array([[0, 1000], [1500, 65535]], dtype='<u2')
    m = depth_image_to_m('16UC1', mm.tobytes(), 2, 2, 4)
    assert np.allclose([m[0, 1], m[1, 0], m[0, 0]], [1.0, 1.5, 0.0])
    f = np.array([[np.nan, 2.0]], dtype='<f4')
    m = depth_image_to_m('32FC1', f.tobytes(), 2, 1, 8)
    assert m[0, 0] == 0 and m[0, 1] == 2.0
