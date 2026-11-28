"""Prepare a gravity-aligned planar scan without creating free-space rays."""

import math

import numpy as np


def project_scan(ranges, angle_min, angle_increment, range_min, range_max,
                 mount_rotation, mount_translation, level_rotation, min_height):
    """Return a full-circle scan in axes parallel to the yaw-only trunk TF.

    Heights are measured relative to trunk, not relative to the laser.
    Missing, self, and floor returns remain NaN. Several input beams may
    project into one output bin; retain the nearest endpoint.
    """
    distances = np.asarray(ranges, dtype=float)
    if not math.isfinite(angle_increment) or angle_increment <= 0:
        raise ValueError('Scan angle increment must be positive and finite')
    count = max(1, int(math.ceil(2 * math.pi / angle_increment)))
    increment = 2 * math.pi / count
    output = np.full(count, np.nan)
    valid = np.isfinite(distances) & (distances >= range_min) & (distances <= range_max)
    angles = angle_min + np.flatnonzero(valid) * angle_increment
    laser = np.column_stack((distances[valid] * np.cos(angles),
                             distances[valid] * np.sin(angles),
                             np.zeros(valid.sum())))
    body = laser @ mount_rotation.T + mount_translation
    self_hits = (np.abs(body[:, 0]) <= .40) & (np.abs(body[:, 1]) <= .29)
    leveled = body @ level_rotation.T
    floor_hits = leveled[:, 2] < min_height
    # SLAM caches laser extrinsics, so the virtual scanner origin stays fixed.
    origin = np.array(mount_translation, dtype=float, copy=True)
    horizontal = leveled[:, :2] - origin[:2]
    lengths = np.linalg.norm(horizontal, axis=1)
    keep = (~self_hits & ~floor_hits
            & (lengths >= range_min) & (lengths <= range_max))
    bearings = np.arctan2(horizontal[keep, 1], horizontal[keep, 0])
    bins = np.floor((bearings + math.pi) / increment + .5).astype(int) % count
    nearest = np.full(count, np.inf)
    np.minimum.at(nearest, bins, lengths[keep])
    occupied = np.isfinite(nearest)
    output[occupied] = nearest[occupied]
    counts = dict(valid=int(valid.sum()), self=int(self_hits.sum()),
                  floor=int((floor_hits & ~self_hits).sum()),
                  output=int(occupied.sum()))
    return output, increment, origin, counts
