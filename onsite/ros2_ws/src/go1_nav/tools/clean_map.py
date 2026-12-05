#!/usr/bin/env python3
"""Remove movable obstacles from a saved map (map_server PGM + YAML).

Only occupied cells inside the given regions are touched. By default an occupied blob
is erased only if it lies COMPLETELY inside a region, so walls that cross or touch the
region border are kept even if the rectangle was drawn a bit too large. Use --force to
erase everything occupied inside the regions.

Examples (coordinates in the map frame, metres; read them in RViz2 with "Publish Point"):
  clean_map.py /data/maps/course.yaml -o /data/maps/course_clean \
      --rect 3.35 -2.15 8.75 2.15
  clean_map.py course.yaml -o course_clean --poly "3.4,-2.1 8.7,-2.1 8.7,2.1 3.4,2.1"
  clean_map.py course.yaml -o course_clean --regions-yaml world.yaml   # key movable_regions

Cells of erased blobs become free (254) or, with --fill unknown, unknown (205).
Only numpy and PyYAML are needed (no ROS), so it also runs on the operator laptop.
"""

import argparse
import os
import sys
from collections import deque

import numpy as np
import yaml


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        start = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos])
    pos += 1
    if tokens[0] != b'P5':
        raise ValueError(f'{path}: only binary PGM (P5) is supported')
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise ValueError('16-bit PGM not supported')
    return np.frombuffer(data[pos:pos + w * h], dtype=np.uint8).reshape(h, w).copy()


def write_pgm(path, img):
    h, w = img.shape
    with open(path, 'wb') as f:
        f.write(f'P5\n# go1_nav clean_map\n{w} {h}\n255\n'.encode())
        f.write(img.astype(np.uint8).tobytes())


def load_map(yaml_path):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
    return meta, read_pgm(img_path)


def occupied_mask(img, meta):
    """Occupied cells per map_server rules (negate=0): p = (255 - v) / 255 > occ_thresh."""
    p = (255.0 - img.astype(float)) / 255.0
    if meta.get('negate', 0):
        p = img.astype(float) / 255.0
    return p > float(meta.get('occupied_thresh', 0.65))


def cell_centers(meta, shape):
    """World x, y of every pixel centre (row 0 = top = max y)."""
    h, w = shape
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    xs = ox + (np.arange(w) + 0.5) * res
    ys = oy + (h - 1 - np.arange(h) + 0.5) * res
    return np.meshgrid(xs, ys)


def polygon_mask(gx, gy, poly):
    """Even-odd point-in-polygon test, vectorised over the grid."""
    inside = np.zeros(gx.shape, dtype=bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cond = (y1 > gy) != (y2 > gy)
        with np.errstate(divide='ignore', invalid='ignore'):
            xint = (x2 - x1) * (gy - y1) / (y2 - y1) + x1
        inside ^= cond & (gx < xint)
    return inside


def components(mask):
    """8-connected components of a boolean mask -> label image (0 = background)."""
    labels = np.zeros(mask.shape, dtype=np.int32)
    h, w = mask.shape
    current = 0
    for r0, c0 in zip(*np.nonzero(mask)):
        if labels[r0, c0]:
            continue
        current += 1
        labels[r0, c0] = current
        queue = deque([(r0, c0)])
        while queue:
            r, c = queue.popleft()
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < h and 0 <= cc < w and mask[rr, cc] and not labels[rr, cc]:
                        labels[rr, cc] = current
                        queue.append((rr, cc))
    return labels


def clean(img, meta, polygons, force=False, fill='free'):
    """Return (cleaned image, stats)."""
    gx, gy = cell_centers(meta, img.shape)
    region = np.zeros(img.shape, dtype=bool)
    for poly in polygons:
        region |= polygon_mask(gx, gy, poly)
    occ = occupied_mask(img, meta)
    value = 254 if fill == 'free' else 205
    if force:
        erase = occ & region
    else:
        labels = components(occ)
        erase = np.zeros(img.shape, dtype=bool)
        inside_labels = np.unique(labels[occ & region])
        for lab in inside_labels:
            if lab == 0:
                continue
            blob = labels == lab
            if not (blob & ~region).any():
                erase |= blob
    out = img.copy()
    out[erase] = value
    # Unknown "cores" of removed obstacles (the lidar never sees inside them) and other
    # unknown blobs enclosed by the region become free as well, otherwise the planner
    # (allow_unknown: false) keeps avoiding obstacles that are gone.
    filled = 0
    if fill == 'free':
        occ_after = occupied_mask(out, meta)
        unknown = ~occ_after & (out < 250) & (out > 50)
        labels = components(unknown & region)
        for lab in range(1, labels.max() + 1):
            blob = labels == lab
            ring = np.zeros_like(blob)
            ring[1:, :] |= blob[:-1, :]
            ring[:-1, :] |= blob[1:, :]
            ring[:, 1:] |= blob[:, :-1]
            ring[:, :-1] |= blob[:, 1:]
            if not (ring & ~blob & ~region).any() and not (ring & ~blob & unknown & ~region).any():
                out[blob] = 254
                filled += int(blob.sum())
    stats = dict(region_cells=int(region.sum()), occupied_in_region=int((occ & region).sum()),
                 erased=int(erase.sum()), kept_in_region=int((occ & region & ~erase).sum()),
                 unknown_filled=filled)
    return out, stats


def parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map_yaml')
    ap.add_argument('-o', '--output', required=True, help='output prefix (writes .pgm/.yaml)')
    ap.add_argument('--rect', nargs=4, type=float, action='append', default=[],
                    metavar=('XMIN', 'YMIN', 'XMAX', 'YMAX'))
    ap.add_argument('--poly', action='append', default=[], help='"x,y x,y x,y ..."')
    ap.add_argument('--regions-yaml', help='YAML with key movable_regions: [[[x,y],...],...]')
    ap.add_argument('--force', action='store_true',
                    help='erase all occupied cells in the regions, even blobs touching walls')
    ap.add_argument('--fill', choices=['free', 'unknown'], default='free')
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    polygons = [[(a[0], a[1]), (a[2], a[1]), (a[2], a[3]), (a[0], a[3])] for a in args.rect]
    for text in args.poly:
        polygons.append([tuple(float(v) for v in pt.split(',')) for pt in text.split()])
    if args.regions_yaml:
        with open(args.regions_yaml) as f:
            polygons += [[tuple(p) for p in poly] for poly in yaml.safe_load(f)['movable_regions']]
    if not polygons:
        print('no regions given (--rect/--poly/--regions-yaml)', file=sys.stderr)
        return 2
    meta, img = load_map(args.map_yaml)
    out, stats = clean(img, meta, polygons, args.force, args.fill)
    prefix = args.output[:-5] if args.output.endswith('.yaml') else args.output
    os.makedirs(os.path.dirname(os.path.abspath(prefix)), exist_ok=True)
    write_pgm(prefix + '.pgm', out)
    meta = dict(meta)
    meta['image'] = os.path.basename(prefix) + '.pgm'
    with open(prefix + '.yaml', 'w') as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)
    print(f'regions={len(polygons)} {stats} -> {prefix}.yaml')
    if stats['kept_in_region']:
        print(f'note: {stats["kept_in_region"]} occupied cells in the regions were kept because '
              'their blob touches the region border (walls?). Use --force to erase them.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
