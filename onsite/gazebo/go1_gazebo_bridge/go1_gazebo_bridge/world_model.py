"""Read obstacles and ArUco markers from a Gazebo .world file; geometric contact test (no ROS)."""

import math
import re
import xml.etree.ElementTree as ET


def load_world(path):
    """Return {'boxes': [(name, cx, cy, sx, sy, yaw)], 'cylinders': [(name, cx, cy, r)], 'markers': {id: (x, y)}}."""
    root = ET.parse(path).getroot()
    boxes, cylinders, markers = [], [], {}
    for model in root.iter('model'):
        name = model.get('name', '')
        pose = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        x, y, yaw = pose[0], pose[1], pose[5]
        m = re.fullmatch(r'aruco_(\d+)', name)
        if m:
            markers[int(m.group(1))] = (x, y)
            continue
        if name == 'ground_plane':
            continue
        geom = model.find('./link/collision/geometry')
        if geom is None:
            continue
        box = geom.find('box/size')
        cyl = geom.find('cylinder/radius')
        if box is not None:
            sx, sy, _ = (float(v) for v in box.text.split())
            boxes.append((name, x, y, sx, sy, yaw))
        elif cyl is not None:
            cylinders.append((name, x, y, float(cyl.text)))
    return {'boxes': boxes, 'cylinders': cylinders, 'markers': markers}


def _rect_corners(cx, cy, hx0, hx1, hy0, hy1, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in ((hx0, hy0), (hx1, hy0), (hx1, hy1), (hx0, hy1))]


def _sat_overlap(poly_a, poly_b):
    """Separating axis test for two convex polygons; True if they overlap."""
    for poly in (poly_a, poly_b):
        for i in range(len(poly)):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % len(poly)]
            nx, ny = y1 - y2, x2 - x1
            pa = [nx * x + ny * y for x, y in poly_a]
            pb = [nx * x + ny * y for x, y in poly_b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def _point_in_rect_dist(px, py, rect):
    """Distance from a point to a convex polygon (0 inside)."""
    inside = True
    best = float('inf')
    for i in range(len(rect)):
        x1, y1 = rect[i]
        x2, y2 = rect[(i + 1) % len(rect)]
        ex, ey = x2 - x1, y2 - y1
        t = max(0.0, min(1.0, ((px - x1) * ex + (py - y1) * ey) / (ex * ex + ey * ey)))
        best = min(best, math.hypot(px - x1 - t * ex, py - y1 - t * ey))
        if ex * (py - y1) - ey * (px - x1) < 0:
            inside = False
    return 0.0 if inside else best


def contacts(world, x, y, yaw, footprint):
    """Names of obstacles overlapping the robot rectangle footprint=(xmin, xmax, ymin, ymax) at pose x, y, yaw."""
    robot = _rect_corners(x, y, footprint[0], footprint[1], footprint[2], footprint[3], yaw)
    hits = []
    for name, cx, cy, sx, sy, oyaw in world['boxes']:
        if math.hypot(cx - x, cy - y) > 0.5 * math.hypot(sx, sy) + 1.0:
            continue
        if _sat_overlap(robot, _rect_corners(cx, cy, -sx / 2, sx / 2, -sy / 2, sy / 2, oyaw)):
            hits.append(name)
    for name, cx, cy, r in world['cylinders']:
        if _point_in_rect_dist(cx, cy, robot) < r:
            hits.append(name)
    return hits


def clearance(world, x, y, yaw, footprint, step=0.01, limit=0.3):
    """Smallest inflation (m) of the footprint that touches an obstacle, capped at `limit`."""
    d = 0.0
    while d < limit:
        fp = (footprint[0] - d, footprint[1] + d, footprint[2] - d, footprint[3] + d)
        if contacts(world, x, y, yaw, fp):
            return d
        d += step
    return limit
