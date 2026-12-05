"""Planar scan matching (point-to-line ICP) for the lidar odometry fallback.

Copied from the team's participant code and kept close to it:
  participant/ros2_ws/src/odometry_block/odometry_block/lidar_odometry.py
      convert_ranges_to_coords, _local_surfaces, _linearized_fit, estimate_delta
  participant/ros2_ws/src/aruko/aruko/scan_motion.py (imu_course_delta)
      -> fit_translation (yaw fixed by the IMU, translation only)
Changes: the reference surfaces (KD-tree + normals) can be built once per keyframe
(Reference) instead of on every call, and the dt/speed gates of imu_course_delta moved
to the caller (lidar_odom.LidarOdometry), which matches against keyframes, not the
previous scan.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

_MIN_POINTS = 12
_MIN_NORMAL_NEIGHBORS = 7
_MAX_NORMAL_NEIGHBORS = 17
_NORMAL_RADIUS = 0.45  # m, limit the support of each local line
_SEARCH_RADIUS = 0.45  # m, initial distance between corresponding points
_INLIER_DISTANCE = 0.15  # m, final distance between corresponding points
_LINE_TOLERANCE = 0.06  # m, final distance perpendicular to the surface
_MIN_OVERLAP = 0.50
_MIN_SINGULAR_RATIO = 0.10


def convert_ranges_to_coords(ranges, angle_min, angle_max, angle_increment, *,
                             range_min=0.0, range_max=np.inf):
    """Return the finite, in-range LaserScan returns as an (N, 2) array (laser frame)."""
    distances = np.asarray(ranges, dtype=float)
    metadata = (angle_min, angle_max, angle_increment)
    if distances.ndim != 1 or not np.isfinite(metadata).all():
        return np.empty((0, 2))
    valid = (np.isfinite(distances) & (distances > 0.0)
             & (distances >= range_min) & (distances <= range_max))
    angles = angle_min + np.flatnonzero(valid) * angle_increment
    distances = distances[valid]
    direction = np.column_stack((np.cos(angles), np.sin(angles)))
    return distances[:, None] * direction


def _clean_points(points):
    """Remove invalid and duplicate rows, and sort the points."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2:
        return np.empty((0, 2))
    return np.unique(points[np.isfinite(points).all(axis=1)], axis=0)


def _local_surfaces(points, tree):
    """Fit a local line where nearby points agree on a direction."""
    count = min(_MAX_NORMAL_NEIGHBORS, len(points))
    distance, indices = tree.query(points, k=count)
    within_radius = distance <= _NORMAL_RADIUS
    support = within_radius.sum(axis=1)
    neighbors = points[indices]
    mask = within_radius[:, :, None]
    center = (neighbors * mask).sum(axis=1) / support[:, None]
    centered = (neighbors - center[:, None, :]) * mask
    values, axes = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
    usable = ((support >= _MIN_NORMAL_NEIGHBORS)
              & (values[:, 1] > 1e-8)
              & (values[:, 0] <= 0.08 * values[:, 1]))
    return usable, axes[:, :, 0]


def _rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def _linearized_fit(rotated, normal, residual):
    """Solve for a weighted translation and yaw update, if observable."""
    yaw_derivative = -normal[:, 0] * rotated[:, 1] + normal[:, 1] * rotated[:, 0]
    lever = max(0.1, np.sqrt(np.mean(np.sum(rotated ** 2, axis=1))))
    jacobian = np.column_stack((normal, yaw_derivative / lever))
    weight = np.sqrt(0.03 / np.maximum(0.03, np.abs(residual)))
    step, _, _, singular = np.linalg.lstsq(jacobian * weight[:, None], -residual * weight,
                                           rcond=None)
    if singular[-1] < _MIN_SINGULAR_RATIO * singular[0]:
        return None
    step[2] /= lever
    return step


class Reference:
    """Reference scan with its KD-tree and local line normals (built once per keyframe)."""

    def __init__(self, points):
        self.points = _clean_points(points)
        self.ok = len(self.points) >= _MIN_POINTS
        if self.ok:
            self.tree = cKDTree(self.points)
            self.usable, self.normals = _local_surfaces(self.points, self.tree)
            self.ok = np.count_nonzero(self.usable) >= _MIN_POINTS


def _overlap_ok(ref, moved, inliers, n_current):
    if np.count_nonzero(inliers) < max(_MIN_POINTS, _MIN_OVERLAP * n_current):
        return False
    reverse_distance, _ = cKDTree(moved).query(ref.points)
    return np.mean(reverse_distance <= _INLIER_DISTANCE) >= _MIN_OVERLAP


def estimate_delta(prev_points, curr_points):
    """Return (dx, dy, dyaw) mapping current points into the previous frame, or None."""
    ref = prev_points if isinstance(prev_points, Reference) else Reference(prev_points)
    current = _clean_points(curr_points)
    if not ref.ok or len(current) < _MIN_POINTS:
        return None
    previous, tree, usable, normals = ref.points, ref.tree, ref.usable, ref.normals
    translation = np.zeros(2)
    yaw = 0.0
    for _ in range(30):
        rotated = current @ _rotation(yaw).T
        moved = rotated + translation
        distance, index = tree.query(moved)
        matched = (distance <= _SEARCH_RADIUS) & usable[index]
        if np.count_nonzero(matched) < _MIN_POINTS:
            return None
        normal = normals[index[matched]]
        displacement = moved[matched] - previous[index[matched]]
        residual = np.sum(normal * displacement, axis=1)
        step = _linearized_fit(rotated[matched], normal, residual)
        if step is None:
            return None
        translation += step[:2]
        yaw += step[2]
        if np.linalg.norm(step) < 2e-4:
            break
    else:
        return None
    rotated = current @ _rotation(yaw).T
    moved = rotated + translation
    distance, index = tree.query(moved)
    residual = np.sum(normals[index] * (moved - previous[index]), axis=1)
    inliers = (distance <= _INLIER_DISTANCE) & usable[index] & (np.abs(residual) <= _LINE_TOLERANCE)
    if not _overlap_ok(ref, moved, inliers, len(current)):
        return None
    if _linearized_fit(rotated[inliers], normals[index[inliers]], residual[inliers]) is None:
        return None
    yaw = np.arctan2(np.sin(yaw), np.cos(yaw))
    return float(translation[0]), float(translation[1]), float(yaw)


def fit_translation(prev_points, curr_points):
    """Translation (dx, dy) mapping current points into the previous frame when the
    rotation is already known (current points pre-rotated with the IMU yaw), or None.
    From imu_course_delta (aruko/scan_motion.py) without its dt/speed gates."""
    ref = prev_points if isinstance(prev_points, Reference) else Reference(prev_points)
    current = _clean_points(curr_points)
    if not ref.ok or len(current) < _MIN_POINTS:
        return None
    previous, tree, usable, normals = ref.points, ref.tree, ref.usable, ref.normals
    translation = np.zeros(2)
    for _ in range(20):
        moved = current + translation
        distance, index = tree.query(moved)
        matched = (distance < 0.3) & usable[index]
        if matched.sum() < _MIN_POINTS:
            return None
        normal = normals[index[matched]]
        residual = np.sum(normal * (moved[matched] - previous[index[matched]]), axis=1)
        weight = np.sqrt(0.03 / np.maximum(0.03, np.abs(residual)))
        step, _, _, singular = np.linalg.lstsq(normal * weight[:, None], -residual * weight,
                                               rcond=None)
        if singular[-1] < 0.1 * singular[0]:
            return None
        translation += step
        if np.linalg.norm(step) < 2e-4:
            break
    moved = current + translation
    distance, index = tree.query(moved)
    if np.mean(distance < _INLIER_DISTANCE) < _MIN_OVERLAP:
        return None
    return float(translation[0]), float(translation[1])
