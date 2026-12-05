"""2D world geometry for the fake simulator: walls, obstacles, ray casting, clearance.

Pure numpy, no ROS, so it can be unit-tested and reused by the map comparison tool.
All obstacles are convex: boxes (cx, cy, sx, sy, yaw) or cylinders (x, y, r).
An obstacle with `height` below LOW_HEIGHT is "low": the simulated 2D lidar (its plane is
~0.42 m above the floor) does not see it, it still counts for collisions, and the synthetic
depth camera (fake_depth) sees it with its real height.
"""

import math

import numpy as np
import yaml

LOW_HEIGHT = 0.40      # m above the floor; lower obstacles are below the lidar plane


def box_corners(cx, cy, sx, sy, yaw=0.0):
    """Return the 4 corners (counter-clockwise) of a rotated box."""
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = sx / 2.0, sy / 2.0
    local = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]])
    rot = np.array([[c, -s], [s, c]])
    return local @ rot.T + np.array([cx, cy])


def _parse_box(item):
    if isinstance(item, (list, tuple)):
        cx, cy, sx, sy = item[:4]
        yaw = item[4] if len(item) > 4 else 0.0
        return dict(type='box', x=cx, y=cy, sx=sx, sy=sy, yaw=yaw)
    item = dict(item)
    item.setdefault('type', 'box')
    item.setdefault('yaw', 0.0)
    return item


def random_layout(spec, seed):
    """Place `count` obstacles uniformly inside `region` with minimum spacing.

    spec: {region: [xmin, ymin, xmax, ymax], count, min_gap, keepout: [[x, y, r], ...],
           radius: [rmin, rmax]}. Spacing is measured edge to edge, so with min_gap
    above the robot width the room stays passable (not guaranteed, but checked
    by the caller when it matters).
    """
    rng = np.random.default_rng(seed)
    xmin, ymin, xmax, ymax = spec['region']
    rmin, rmax = spec.get('radius', [0.15, 0.3])
    gap = spec.get('min_gap', 0.8)
    keepout = spec.get('keepout', [])
    placed = []
    for _ in range(2000):
        if len(placed) >= spec.get('count', 5):
            break
        r = float(rng.uniform(rmin, rmax))
        x = float(rng.uniform(xmin + r + gap, xmax - r - gap))
        y = float(rng.uniform(ymin + r + gap, ymax - r - gap))
        if any(math.hypot(x - k[0], y - k[1]) < k[2] + r for k in keepout):
            continue
        if any(math.hypot(x - o['x'], y - o['y']) < o['r'] + r + gap for o in placed):
            continue
        if rng.random() < 0.5:
            placed.append(dict(type='cylinder', x=x, y=y, r=r))
        else:
            # square box with the same circumradius budget
            side = r * 1.6
            placed.append(dict(type='box', x=x, y=y, sx=side, sy=side,
                               yaw=float(rng.uniform(0, math.pi)), r=r))
    return placed


class World:
    """Static walls + one obstacle layout, with ray casting and clearance queries."""

    def __init__(self, data, layout='training', seed=0):
        self.data = data
        self.walls = [_parse_box(w) for w in data.get('walls', [])]
        self.walls += [_parse_box(w) for w in data.get('fixed_obstacles', [])]
        layouts = data.get('layouts', {})
        if layout == 'random':
            self.movable = random_layout(data['random_layout'], seed)
        elif layout in ('none', ''):
            self.movable = []
        else:
            if layout not in layouts:
                raise ValueError(f'unknown layout {layout!r}, have {list(layouts)}')
            self.movable = [_parse_box(o) if o.get('type', 'box') == 'box' else dict(o)
                            for o in layouts[layout]]
        self.markers = data.get('markers', [])
        self._build()

    @classmethod
    def from_file(cls, path, layout='training', seed=0):
        with open(path) as f:
            return cls(yaml.safe_load(f), layout, seed)

    def obstacles(self, include_movable=True):
        items = list(self.walls)
        if include_movable:
            items += self.movable
        return items

    @staticmethod
    def is_low(ob):
        return float(ob.get('height', 10.0)) < LOW_HEIGHT

    def _build(self):
        tall = [ob for ob in self.obstacles() if not self.is_low(ob)]
        low = [ob for ob in self.obstacles() if self.is_low(ob)]
        self.segs, self.circles, b_tall, _ = self._geometry(tall)
        self.low_segs, self.low_circles, b_low, self.low_seg_h = self._geometry(low)
        self.low_circle_h = np.array([float(ob['height']) for ob in low
                                      if ob['type'] == 'cylinder'], dtype=float)
        self.boundary = np.vstack([b for b in (b_tall, b_low) if len(b)]) \
            if (len(b_tall) or len(b_low)) else np.zeros((0, 2))

    @staticmethod
    def _geometry(items):
        segs, circles, points, seg_h = [], [], [], []
        for ob in items:
            if ob['type'] == 'cylinder':
                circles.append((ob['x'], ob['y'], ob['r']))
                n = max(12, int(2 * math.pi * ob['r'] / 0.01))
                a = np.linspace(0, 2 * math.pi, n, endpoint=False)
                points.append(np.column_stack((ob['x'] + ob['r'] * np.cos(a),
                                               ob['y'] + ob['r'] * np.sin(a))))
            else:
                c = box_corners(ob['x'], ob['y'], ob['sx'], ob['sy'], ob.get('yaw', 0.0))
                for i in range(4):
                    p, q = c[i], c[(i + 1) % 4]
                    segs.append((p[0], p[1], q[0], q[1]))
                    seg_h.append(float(ob.get('height', 10.0)))
                    n = max(2, int(np.linalg.norm(q - p) / 0.01))
                    t = np.linspace(0, 1, n, endpoint=False)[:, None]
                    points.append(p + t * (q - p))
        return (np.array(segs, dtype=float).reshape(-1, 4),
                np.array(circles, dtype=float).reshape(-1, 3),
                np.vstack(points) if points else np.zeros((0, 2)),
                np.array(seg_h, dtype=float))

    # ------------------------------------------------------------------ queries
    def raycast(self, ox, oy, angles, max_range):
        """Distance along each world-frame ray angle to the nearest TALL obstacle (inf if none).

        Low obstacles are ignored (this is what the 2D lidar sees); see raycast_low()."""
        best, _ = self._cast(self.segs, self.circles, ox, oy, angles)
        best[best > max_range] = np.inf
        return best

    def raycast_low(self, ox, oy, angles):
        """(distance, height) of the nearest LOW obstacle along each ray (inf, 0 if none)."""
        best, which = self._cast(self.low_segs, self.low_circles, ox, oy, angles)
        heights = np.concatenate((self.low_seg_h, self.low_circle_h, [0.0]))
        return best, heights[which]

    @staticmethod
    def _cast(segs, circles, ox, oy, angles):
        """Nearest hit and the index of the hit primitive (segments first, then circles;
        len(segs) + len(circles) = no hit)."""
        angles = np.asarray(angles, dtype=float)
        d = np.column_stack((np.cos(angles), np.sin(angles)))  # N x 2
        best = np.full(len(angles), np.inf)
        which = np.full(len(angles), len(segs) + len(circles), dtype=int)
        if len(segs):
            p = segs[:, 0:2]
            e = segs[:, 2:4] - p                          # M x 2
            w = p - np.array([ox, oy])                    # M x 2
            denom = d[:, 0:1] * e[None, :, 1] - d[:, 1:2] * e[None, :, 0]  # N x M
            with np.errstate(divide='ignore', invalid='ignore'):
                t = (w[None, :, 0] * e[None, :, 1] - w[None, :, 1] * e[None, :, 0]) / denom
                u = (w[None, :, 0] * d[:, 1:2] - w[None, :, 1] * d[:, 0:1]) / denom
            ok = (np.abs(denom) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
            t = np.where(ok, t, np.inf)
            i = t.argmin(axis=1)
            tmin = t[np.arange(len(t)), i]
            better = tmin < best
            best = np.where(better, tmin, best)
            which = np.where(better, i, which)
        if len(circles):
            c = circles[:, 0:2] - np.array([ox, oy])       # M x 2
            r = circles[:, 2]
            b = d @ c.T                                    # N x M projection
            disc = b * b - (np.sum(c * c, axis=1) - r * r)[None, :]
            with np.errstate(invalid='ignore'):
                t = b - np.sqrt(disc)
            ok = (disc >= 0) & (t > 0)
            t = np.where(ok, t, np.inf)
            i = t.argmin(axis=1)
            tmin = t[np.arange(len(t)), i]
            better = tmin < best
            best = np.where(better, tmin, best)
            which = np.where(better, len(segs) + i, which)
        return best, which

    def clearance(self, x, y, yaw, footprint):
        """Signed distance from the footprint box to the nearest obstacle boundary.

        footprint = (xmin, xmax, ymin, ymax) in base_link. Negative means penetration.
        """
        if not len(self.boundary):
            return math.inf
        c, s = math.cos(yaw), math.sin(yaw)
        rel = self.boundary - np.array([x, y])
        # quick prefilter: only points within 1.5 m matter
        near = np.abs(rel).max(axis=1) < 1.5
        if not near.any():
            return 1.5
        rel = rel[near]
        lx = rel[:, 0] * c + rel[:, 1] * s
        ly = -rel[:, 0] * s + rel[:, 1] * c
        xmin, xmax, ymin, ymax = footprint
        cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2
        hx, hy = (xmax - xmin) / 2, (ymax - ymin) / 2
        dx = np.abs(lx - cx) - hx
        dy = np.abs(ly - cy) - hy
        outside = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0))
        inside = np.minimum(np.maximum(dx, dy), 0)
        return float(np.min(outside + inside))

    def rasterize(self, resolution, origin, width, height, include_movable=False):
        """Occupancy raster (bool, row 0 = lowest y) of obstacle boundaries + interiors."""
        grid = np.zeros((height, width), dtype=bool)
        xs = origin[0] + (np.arange(width) + 0.5) * resolution
        ys = origin[1] + (np.arange(height) + 0.5) * resolution
        gx, gy = np.meshgrid(xs, ys)
        for ob in self.obstacles(include_movable):
            if ob['type'] == 'cylinder':
                grid |= np.hypot(gx - ob['x'], gy - ob['y']) <= ob['r']
            else:
                c, s = math.cos(ob.get('yaw', 0.0)), math.sin(ob.get('yaw', 0.0))
                lx = (gx - ob['x']) * c + (gy - ob['y']) * s
                ly = -(gx - ob['x']) * s + (gy - ob['y']) * c
                grid |= (np.abs(lx) <= ob['sx'] / 2 + resolution / 2) & \
                        (np.abs(ly) <= ob['sy'] / 2 + resolution / 2)
        return grid
