"""Detection rate on synthetic fisheye frames by marker position, before/after undistortion.

  python3 test/fisheye_eval.py [N_per_cell]
"""
import sys
import time

import numpy as np

from go1_aruco.core import MarkerDetector, Preprocessor, StreamProcessor, Undistorter, decode_gray
from go1_aruco.synth import render_fisheye

SIZE = (464, 400)
K = np.array([[240.0, 0, 232.0], [0, 240.0, 200.0], [0, 0, 1]])
D = np.array([0.12, -0.08, 0.03, -0.005])
POS = {'centre': (0.0, 0.25), 'mid': (0.4, 0.65), 'edge': (0.7, 0.88)}
SIZES = [28, 40, 60]


def target(rng, rlo, rhi):
    r, a = rng.uniform(rlo, rhi), rng.uniform(0, 2 * np.pi)
    u = SIZE[0] / 2 + r * (SIZE[0] / 2) * np.cos(a)
    v = SIZE[1] / 2 + r * (SIZE[1] / 2) * np.sin(a)
    return u, v


def methods(min_side=18):
    det = lambda **kw: MarkerDetector(min_side_px=min_side, **kw)
    u_true = lambda bal, sc: Preprocessor(undistort=Undistorter('fisheye', K, D, SIZE, bal, out_scale=sc))
    u_guess = lambda hf, bal, sc: Preprocessor(undistort=Undistorter.guess_fisheye(hf, SIZE, bal, sc))
    return {
        'raw (current)': StreamProcessor(det(), Preprocessor()),
        'raw + tolerant 2nd pass': StreamProcessor(det(), Preprocessor(), 1, det(poly_accuracy=0.08)),
        'undistort calibrated b=1 x1': StreamProcessor(det(), u_true(1.0, 1.0)),
        'undistort calibrated b=1 x1.5': StreamProcessor(det(), u_true(1.0, 1.5)),
        'undistort GUESS 110deg b=1 x1.5': StreamProcessor(det(), u_guess(110, 1.0, 1.5)),
    }


def run(n=20, seed=11):
    rng = np.random.default_rng(seed)
    ms = methods()
    res = {m: {p: [0, 0, 0] for p in POS} for m in ms}    # trials, correct, wrong
    cpu = {m: [0.0, 0] for m in ms}
    for pos, (lo, hi) in POS.items():
        for size in SIZES:
            for _ in range(n):
                mid = int(rng.integers(0, 50))
                data, _ = render_fisheye('DICT_4X4_50', mid, size, target(rng, lo, hi), K, D,
                                         rng=rng, jpeg_q=int(rng.integers(60, 91)),
                                         yaw_deg=float(rng.uniform(-35, 35)))
                for m, sp in ms.items():
                    t0 = time.thread_time()
                    _, ok, _ = sp.process(data)
                    cpu[m][0] += time.thread_time() - t0
                    cpu[m][1] += 1
                    ids = [d.id for d in ok]
                    r = res[m][pos]
                    r[0] += 1
                    r[1] += int(mid in ids)
                    r[2] += sum(1 for i in ids if i != mid)
    return res, cpu


def table(res, cpu):
    lines = ['%-34s %8s %8s %8s %6s %9s' % ('method', 'centre', 'mid', 'edge', 'wrong', 'ms/frame')]
    for m, r in res.items():
        rates = ['%.2f' % (r[p][1] / max(r[p][0], 1)) for p in POS]
        wrong = sum(r[p][2] for p in POS)
        lines.append('%-34s %8s %8s %8s %6d %9.1f' % (m, *rates, wrong, 1e3 * cpu[m][0] / cpu[m][1]))
    return '\n'.join(lines)


if __name__ == '__main__':
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    res, cpu = run(n)
    print('trials per cell: %d x %d sizes %s' % (n, len(SIZES), SIZES))
    print(table(res, cpu))
