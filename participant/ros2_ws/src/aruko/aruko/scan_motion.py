"""Reject scan matches outside the motion range used for Course."""

import math

from odometry_block.lidar_odometry import estimate_delta


def course_delta(previous, current, dt):
    """Estimate motion between consecutive, sufficiently close lidar scans."""
    if not 0.0 < dt <= 0.25:
        return None
    delta = estimate_delta(previous, current)
    if delta is None or not all(math.isfinite(value) for value in delta):
        return None
    dx, dy, dyaw = delta
    if math.hypot(dx, dy) > 0.025 + 0.8 * dt or abs(dyaw) > 0.04 + 1.6 * dt:
        return None
    return delta


def imu_course_delta(previous, current, dt, dyaw):
    """Fit translation after fixing scan rotation from the measured IMU yaw."""
    import numpy as np
    from scipy.spatial import cKDTree
    from odometry_block.lidar_odometry import _local_surfaces

    if not 0.0 < dt <= 0.25 or abs(dyaw) > 0.04 + 1.6 * dt:
        return None
    tree = cKDTree(previous)
    usable, normals = _local_surfaces(previous, tree)
    c, s = math.cos(dyaw), math.sin(dyaw)
    rotated = current @ np.array([[c, s], [-s, c]])
    translation = np.zeros(2)
    for _ in range(20):
        moved = rotated + translation
        distance, index = tree.query(moved)
        matched = (distance < 0.3) & usable[index]
        if matched.sum() < 12:
            return None
        normal = normals[index[matched]]
        residual = np.sum(normal * (moved[matched] - previous[index[matched]]), axis=1)
        weight = np.sqrt(0.03 / np.maximum(0.03, np.abs(residual)))
        step, _, _, singular = np.linalg.lstsq(
            normal * weight[:, None], -residual * weight, rcond=None)
        if singular[-1] < 0.1 * singular[0]:
            return None
        translation += step
        if np.linalg.norm(step) < 2e-4:
            break
    distance, index = tree.query(rotated + translation)
    if np.mean(distance < 0.15) < 0.5:
        return None
    if np.linalg.norm(translation) > 0.025 + 0.8 * dt:
        return None
    return float(translation[0]), float(translation[1]), dyaw
