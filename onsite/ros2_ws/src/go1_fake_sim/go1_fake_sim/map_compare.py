"""Ground-truth maps and SLAM map quality metrics for the fake simulator (tests only).

  map_compare --world course.yaml --export-gt /runs/maps/gt          # write gt.pgm/.yaml
  map_compare --world course.yaml --map course.yaml --png out.png --json out.json \
      [--layout training]   # movable obstacles counted as ground truth too

Metrics (map frame == world frame because mapping starts at the world start pose):
  precision: share of occupied map cells within `tol` of a ground-truth obstacle;
  recall:    share of visible ground-truth wall surface points (with known-free map
             cells next to them) that have an occupied map cell within `tol`;
  movable_residue: occupied cells inside movable regions (should be 0 after cleaning).
"""

import argparse
import json
import math
import os

import numpy as np
import yaml

from .world import World


def read_map(yaml_path):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
    with open(img_path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        s = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[s:pos])
    pos += 1
    w, h = int(tokens[1]), int(tokens[2])
    img = np.frombuffer(data[pos:pos + w * h], dtype=np.uint8).reshape(h, w)
    return meta, np.flipud(img)   # row 0 = min y


def write_gt(world, prefix, resolution=0.05, margin=1.0, include_movable=False):
    segs = world.segs
    xs = np.concatenate([segs[:, 0], segs[:, 2]])
    ys = np.concatenate([segs[:, 1], segs[:, 3]])
    ox, oy = xs.min() - margin, ys.min() - margin
    w = int(math.ceil((xs.max() + margin - ox) / resolution))
    h = int(math.ceil((ys.max() + margin - oy) / resolution))
    occ = world.rasterize(resolution, (ox, oy), w, h, include_movable)
    img = np.where(occ, 0, 254).astype(np.uint8)
    with open(prefix + '.pgm', 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(np.flipud(img).tobytes())
    with open(prefix + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(prefix)}.pgm\nmode: trinary\n'
                f'resolution: {resolution}\norigin: [{ox:.3f}, {oy:.3f}, 0.0]\n'
                f'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return prefix + '.yaml'


def compare(world, meta, img, tol=0.10, movable_regions=(), include_movable=False):
    from scipy.ndimage import distance_transform_edt
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    h, w = img.shape
    occ = img < 50
    free = img > 250
    gt = world.rasterize(res, (ox, oy), w, h, include_movable)
    # distance (m) of each cell to nearest GT obstacle / nearest map-occupied cell
    d_gt = distance_transform_edt(~gt) * res
    d_map = distance_transform_edt(~occ) * res
    precision = float((d_gt[occ] <= tol).mean()) if occ.any() else 0.0
    mean_err = float(d_gt[occ].mean()) if occ.any() else math.nan
    # GT wall surface points that the lidar could see: known free map cells next to them
    pts = World(world.data, 'none').boundary if not include_movable else world.boundary
    c = np.floor((pts[:, 0] - ox) / res).astype(int)
    r = np.floor((pts[:, 1] - oy) / res).astype(int)
    ok = (c >= 2) & (c < w - 2) & (r >= 2) & (r < h - 2)
    c, r = c[ok], r[ok]
    k = int(round(0.15 / res))
    near_free = np.zeros(len(c), dtype=bool)
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            rr = np.clip(r + dr, 0, h - 1)
            cc = np.clip(c + dc, 0, w - 1)
            near_free |= free[rr, cc]
    visible = near_free
    hit = d_map[r, c] <= tol
    recall = float(hit[visible].mean()) if visible.any() else 0.0
    residue = 0
    if movable_regions:
        xs = ox + (np.arange(w) + 0.5) * res
        ys = oy + (np.arange(h) + 0.5) * res
        gx, gy = np.meshgrid(xs, ys)
        for poly in movable_regions:
            (x0, y0), (x1, y1) = np.min(poly, axis=0), np.max(poly, axis=0)
            inside = (gx > x0 + 0.1) & (gx < x1 - 0.1) & (gy > y0 + 0.1) & (gy < y1 - 0.1)
            residue += int((occ & inside).sum())
    return dict(precision=round(precision, 4), recall=round(recall, 4),
                mean_occupied_error_m=round(mean_err, 4), tolerance_m=tol,
                occupied_cells=int(occ.sum()), free_cells=int(free.sum()),
                visible_wall_points=int(visible.sum()), missed_wall_points=int((~hit & visible).sum()),
                movable_residue_cells=residue), gt, occ, free


def overlay_png(path, gt, occ, free):
    import cv2
    h, w = gt.shape
    rgb = np.full((h, w, 3), 160, dtype=np.uint8)   # unknown
    rgb[free] = (255, 255, 255)
    rgb[gt] = (120, 120, 120)                        # GT only: gray
    rgb[occ & ~gt] = (0, 0, 255)                     # map only: red (BGR)
    rgb[occ & gt] = (0, 160, 0)                      # both: green
    img = np.flipud(rgb)
    img = cv2.resize(img, (w * 2, h * 2), interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(path, img)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', required=True)
    ap.add_argument('--layout', default='none')
    ap.add_argument('--export-gt')
    ap.add_argument('--with-movable', action='store_true')
    ap.add_argument('--map')
    ap.add_argument('--png')
    ap.add_argument('--json')
    ap.add_argument('--tol', type=float, default=0.10)
    a = ap.parse_args(argv)
    world = World.from_file(a.world, a.layout)
    if a.export_gt:
        print(write_gt(world, a.export_gt, include_movable=a.with_movable))
    if a.map:
        meta, img = read_map(a.map)
        m, gt, occ, free = compare(world, meta, img, a.tol,
                                   world.data.get('movable_regions', []), a.with_movable)
        m['map'] = a.map
        m['layout_as_truth'] = a.layout if a.with_movable else 'walls only'
        print(json.dumps(m, indent=1))
        if a.json:
            with open(a.json, 'w') as f:
                json.dump(m, f, indent=1)
        if a.png:
            overlay_png(a.png, gt, occ, free)


if __name__ == '__main__':
    main()
