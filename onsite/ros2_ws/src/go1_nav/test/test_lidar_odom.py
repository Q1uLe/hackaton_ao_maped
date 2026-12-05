"""lidar_odom core on synthetic scans (no ROS): room trajectory with/without IMU, corridor."""

import math

import numpy as np

from go1_nav.lidar_odom import LidarOdometry, compose, relative, wrap


def box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


ROOM = box(-1.0, -2.0, 7.0, 2.0) + box(2.0, 0.6, 2.6, 1.2) + box(4.0, -1.3, 4.4, -0.7) \
    + box(5.5, 0.9, 6.0, 1.4)
CORRIDOR = [(-5.0, -0.5, 40.0, -0.5), (-5.0, 0.5, 40.0, 0.5)]


def scan(segments, pose, beams=450, rng=None, noise=0.01, max_range=12.0):
    """Points (N, 2) in the robot frame where the rays hit the segments."""
    seg = np.array(segments, dtype=float)
    a = np.linspace(-math.pi, math.pi, beams, endpoint=False)
    ang = a + pose[2]
    d = np.column_stack((np.cos(ang), np.sin(ang)))
    p = seg[:, :2]
    e = seg[:, 2:] - p
    w = p - np.array(pose[:2])
    den = d[:, :1] * e[None, :, 1] - d[:, 1:] * e[None, :, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (w[None, :, 0] * e[None, :, 1] - w[None, :, 1] * e[None, :, 0]) / den
        u = (w[None, :, 0] * d[:, 1:] - w[None, :, 1] * d[:, :1]) / den
    t = np.where((np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1), t, np.inf).min(axis=1)
    if rng is not None:
        t = t + rng.normal(0, noise, len(t))
    ok = np.isfinite(t) & (t < max_range)
    return np.column_stack((t[ok] * np.cos(a[ok]), t[ok] * np.sin(a[ok])))


def trajectory(n=200, dt=0.1):
    """Drive forward 0.3 m/s, turn in place, drive on (like a course segment)."""
    poses, x, y, yaw = [], 0.0, 0.0, 0.0
    for k in range(n):
        if k < 80:
            v, w = 0.3, 0.0
        elif k < 110:
            v, w = 0.0, 0.55
        elif k < 160:
            v, w = 0.25, -0.1
        else:
            v, w = 0.0, 0.0                       # standing still: must not drift
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = wrap(yaw + w * dt)
        poses.append((x, y, yaw))
    return poses


def run(use_imu, imu_drift=0.0):
    rng = np.random.default_rng(1)
    odo = LidarOdometry()
    gt = trajectory()
    start = (0.5, 0.0, 0.0)                       # robot start inside the room
    errs = []
    for k, rel in enumerate(gt):
        world = compose(start, rel)
        imu = wrap(world[2] + 0.3 + imu_drift * k) if use_imu else None   # IMU has its own zero
        odo.update(k * 0.1, scan(ROOM, world, rng=rng), imu)
        est = odo.pose
        errs.append((math.hypot(est[0] - rel[0], est[1] - rel[1]), abs(wrap(est[2] - rel[2]))))
    return np.array(errs), odo


def test_room_without_imu():
    errs, odo = run(False)
    assert odo.stats['matched'] > 0.9 * odo.stats['scans']
    assert errs[:, 0].max() < 0.10, errs[:, 0].max()
    assert math.degrees(errs[:, 1].max()) < 3.0


def test_room_with_imu_yaw():
    errs, odo = run(True)
    assert errs[:, 0].max() < 0.10
    assert math.degrees(errs[:, 1].max()) < 1.0


def test_standing_still_does_not_drift():
    errs, _ = run(False)
    still = errs[160:, 0]
    assert still.max() - still.min() < 0.02


def test_featureless_corridor_falls_back_to_prediction():
    rng = np.random.default_rng(2)
    odo = LidarOdometry()
    statuses = []
    for k in range(40):
        pose = (0.03 * k, 0.0, 0.0)
        statuses.append(odo.update(k * 0.1, scan(CORRIDOR, pose, rng=rng, max_range=6.0), 0.0))
    assert 'predict' in statuses                   # along-corridor motion is unobservable
    assert abs(odo.pose[1]) < 0.05 and abs(odo.pose[2]) < 0.01   # lateral + yaw still held


def test_compose_relative_roundtrip():
    a, b = (1.0, 2.0, 0.7), (-0.3, 0.4, -1.2)
    r = relative(a, compose(a, b))
    assert np.allclose(r, b)
