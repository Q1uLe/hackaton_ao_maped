"""Find out which predefined ArUco dictionary the real markers belong to.

  dict_probe --image photo.jpg [--image other.png ...]
  dict_probe --topic /camera/color/image_raw/compressed --frames 10

Notes: dictionaries are nested (4X4_50 codes are the first 50 of 4X4_100/250/1000), so the
same ids show up in several of them; pick the SMALLEST dictionary (and the smallest marker
size, e.g. 4X4 vs 5X5) with plausible ids. A random wrong dictionary gives few/odd ids.
"""
import argparse
import collections
import sys

import cv2
import numpy as np

from go1_aruco.core import MarkerDetector, decode_gray, dictionary_names


def probe_images(grays, min_side_px=12.0, ecr=0.2):
    result = {}
    for name in dictionary_names():
        det = MarkerDetector(name, error_correction_rate=ecr, min_side_px=min_side_px,
                             refine=False, min_side_ratio=0.2)
        counts = collections.Counter()
        for g in grays:
            for d in det.detect(g):
                counts[d.id] += 1
        result[name] = counts
    return result


def report(result):
    rows = sorted(result.items(), key=lambda kv: (-sum(kv[1].values()), kv[0]))
    print('%-24s %6s  ids (id:count)' % ('dictionary', 'hits'))
    for name, c in rows:
        if not c:
            continue
        print('%-24s %6d  %s' % (name, sum(c.values()), dict(sorted(c.items()))))
    if not any(result.values()):
        print('nothing decoded in any dictionary: check focus/size, try --min-side 8')
        return None
    # smallest dictionary reaching the max number of distinct ids
    best = max(len(c) for c in result.values())
    cands = [n for n, c in result.items() if len(c) == best]
    cands.sort(key=lambda n: (int(n.split('_')[-1]) if n.split('_')[-1].isdigit() else 10 ** 6, n))
    print('\nMost distinct ids: %d. Probable dictionary (smallest of the best): %s' % (best, cands[0]))
    return cands[0]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--image', action='append', default=[])
    ap.add_argument('--topic', help='CompressedImage topic')
    ap.add_argument('--frames', type=int, default=10)
    ap.add_argument('--min-side', type=float, default=12.0)
    ap.add_argument('--ecr', type=float, default=0.2)
    a = ap.parse_args(argv)
    grays = []
    for p in a.image:
        g = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if g is None:
            print('cannot read', p, file=sys.stderr)
            return 1
        grays.append(g)
    if a.topic:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage
        rclpy.init()
        node = rclpy.create_node('dict_probe')
        node.create_subscription(
            CompressedImage, a.topic,
            lambda m: grays.append(decode_gray(bytes(m.data))) if len(grays) < a.frames else None,
            QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=1))
        import time
        t0 = time.time()
        while len(grays) < a.frames and time.time() - t0 < 30 and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
        node.destroy_node()
        rclpy.shutdown()
    if not grays:
        print('no images (use --image or --topic)', file=sys.stderr)
        return 1
    print('%d image(s)' % len(grays))
    report(probe_images(grays, a.min_side, a.ecr))
    return 0


if __name__ == '__main__':
    sys.exit(main())
