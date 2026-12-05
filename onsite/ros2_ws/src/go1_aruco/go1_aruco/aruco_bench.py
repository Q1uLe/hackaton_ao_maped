"""Benchmark JPEG decode + ArUco detection per frame, to budget the Jetson Nano.

  aruco_bench --sizes 464x400,928x800,640x480,1280x720 --iters 100
"""
import argparse
import statistics
import time

import cv2
import numpy as np

from go1_aruco.core import MarkerDetector, Preprocessor, Undistorter, annotate, decode_gray
from go1_aruco.synth import render


def bench(size, reduce, iters, dictionary, with_marker=True):
    w, h = size
    rng = np.random.default_rng(1)
    data, _, _ = render(dictionary, 5, black_px=0.12 * h, size=size, yaw_deg=20, noise_sigma=3, rng=rng)
    det = MarkerDetector(dictionary, min_side_px=12)
    pre = Preprocessor()
    td, tp, tt, tc = [], [], [], []
    for _ in range(iters):
        c0 = time.thread_time()
        t0 = time.perf_counter()
        g = decode_gray(data, reduce)
        t1 = time.perf_counter()
        g = pre(g)
        t2 = time.perf_counter()
        det.detect(g)
        t3 = time.perf_counter()
        td.append(t1 - t0)
        tp.append(t2 - t1)
        tt.append(t3 - t2)
        tc.append(time.thread_time() - c0)
    ms = lambda v: 1e3 * statistics.mean(v)
    p95 = lambda v: 1e3 * sorted(v)[int(0.95 * (len(v) - 1))]
    total = [a + b + c for a, b, c in zip(td, tp, tt)]
    return ms(td), ms(tp), ms(tt), ms(total), p95(total), ms(tc), len(data)


def bench_extra(size, iters, dictionary):
    """Cost of optional stages on one frame size: undistortion and the debug image."""
    w, h = size
    data, _, _ = render(dictionary, 5, black_px=0.12 * h, size=size, yaw_deg=20, noise_sigma=3,
                        rng=np.random.default_rng(1))
    det = MarkerDetector(dictionary, min_side_px=12)
    g = decode_gray(data)
    rows = []
    for label, und in (('undistort guess110 x1.0', Undistorter.guess_fisheye(110, None, 1.0, 1.0)),
                       ('undistort guess110 x1.5', Undistorter.guess_fisheye(110, None, 1.0, 1.5))):
        und(g)                                   # maps are built once; not part of the per-frame cost
        t = []
        for _ in range(iters):
            c0 = time.thread_time()
            out = und(g)
            det.detect(out)
            t.append(time.thread_time() - c0)
        rows.append((label, 1e3 * statistics.mean(t), 0))
    t0 = []
    for _ in range(iters):
        c0 = time.thread_time()
        det.detect(g)
        t0.append(time.thread_time() - c0)
    rows.insert(0, ('detect only (baseline)', 1e3 * statistics.mean(t0), 0))
    dets = det.detect(g)
    for width in (320, 480, 640):
        for q in (50, 60, 80):
            t, nb = [], 0
            for _ in range(iters):
                c0 = time.thread_time()
                img = annotate(g, dets, {5}, 'cam', width)
                ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, q])
                t.append(time.thread_time() - c0)
                nb = len(buf)
            rows.append(('debug frame w=%d q=%d' % (width, q), 1e3 * statistics.mean(t), nb))
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--sizes', default='464x400,928x800,640x480,1280x720')
    ap.add_argument('--reduce', default='1,2', help='JPEG decode reduction factors to try')
    ap.add_argument('--iters', type=int, default=60)
    ap.add_argument('--dictionary', default='DICT_4X4_50')
    a = ap.parse_args(argv)
    print('opencv %s, threads=%d' % (cv2.__version__, cv2.getNumThreads()))
    print('%-10s %-6s %8s %8s %8s %9s %8s %8s %7s' % (
        'size', 'reduce', 'dec ms', 'pre ms', 'det ms', 'total ms', 'p95 ms', 'cpu ms', 'jpegKB'))
    for s in a.sizes.split(','):
        w, h = (int(v) for v in s.split('x'))
        for r in (int(x) for x in a.reduce.split(',')):
            d, p, t, tot, p95, cpu, nb = bench((w, h), r, a.iters, a.dictionary)
            print('%-10s %-6d %8.2f %8.2f %8.2f %9.2f %8.2f %8.2f %7.0f' % (
                s, r, d, p, t, tot, p95, cpu, nb / 1024.0))
    print('\noptional stages (thread CPU ms per frame; KB = bytes sent per debug frame)')
    for s in a.sizes.split(','):
        w, h = (int(v) for v in s.split('x'))
        print(s)
        for label, ms, nb in bench_extra((w, h), max(a.iters // 2, 10), a.dictionary):
            print('   %-28s %7.2f ms %s' % (label, ms, ('%5.1f KB' % (nb / 1024.0)) if nb else ''))


if __name__ == '__main__':
    main()
