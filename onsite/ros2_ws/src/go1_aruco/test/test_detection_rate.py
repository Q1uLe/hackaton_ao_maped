"""Detection rate vs apparent marker size (synthetic), false positives on negatives.

Run with -s to see the tables:  pytest -s test/test_detection_rate.py
"""
import collections

import numpy as np

from go1_aruco.core import Confirmer, MarkerDetector, decode_gray
from go1_aruco.synth import negative_image, render

BINS = [(0, 12), (12, 16), (16, 20), (20, 25), (25, 30), (30, 40), (40, 60), (60, 1000)]
SIZES = [(464, 400), (928, 800)]


def side_min(quad):
    q = np.asarray(quad)
    return min(np.linalg.norm(q[i] - q[(i + 1) % 4]) for i in range(4))


def run_rate(n_trials=900, seed=3, **detector_kw):
    rng = np.random.default_rng(seed)
    det = MarkerDetector('DICT_4X4_50', min_side_px=0, min_side_ratio=0.0, **detector_kw)
    rows = collections.defaultdict(lambda: [0, 0, 0])   # trials, correct, wrong id
    for _ in range(n_trials):
        size = SIZES[rng.integers(0, 2)]
        black = float(np.exp(rng.uniform(np.log(10), np.log(130))))
        w, h = size
        mid = int(rng.integers(0, 50))
        data, _, quad = render(
            'DICT_4X4_50', mid, black, size=size,
            yaw_deg=rng.uniform(0, 55), pitch_deg=rng.uniform(-12, 12),
            blur_sigma=rng.uniform(0, 1.2) * (size[0] / 464.0) ** 0.5,
            noise_sigma=rng.uniform(0, 6), gain=rng.uniform(0.5, 1.2),
            jpeg_q=int(rng.integers(50, 91)), barrel=rng.uniform(0, 0.15),
            center=(rng.uniform(0.25, 0.75) * w, rng.uniform(0.3, 0.7) * h), rng=rng)
        eff = side_min(quad)
        res = det.detect(decode_gray(data))
        ids = [d.id for d in res]
        row = next(b for b in BINS if b[0] <= eff < b[1])
        rows[row][0] += 1
        rows[row][1] += int(mid in ids)
        rows[row][2] += sum(1 for i in ids if i != mid)
    return rows


def recommend(rows, target=0.9):
    for b in BINS:
        if all(rows[x][0] == 0 or rows[x][1] / rows[x][0] >= target
               for x in BINS if x[0] >= b[0]) and rows[b][0] > 0:
            return b[0]
    return None


def format_table(rows):
    lines = ['min side px   trials  detected  rate   wrong-id']
    for b in BINS:
        t, c, wr = rows[b]
        lines.append('%4d-%-4s   %6d  %8d  %5.2f  %6d' % (
            b[0], b[1] if b[1] < 1000 else 'inf', t, c, c / t if t else float('nan'), wr))
    return '\n'.join(lines)


def test_detection_rate_table():
    rows = run_rate()
    print('\n' + format_table(rows))
    rec = recommend(rows)
    print('smallest min-side with rate >= 0.9 for all larger bins:', rec)
    assert rec is not None and rec <= 25
    # big markers must be found almost always, and never with a wrong id
    for b in BINS:
        if b[0] >= 40 and rows[b][0]:
            assert rows[b][1] / rows[b][0] >= 0.9
    assert sum(r[2] for r in rows.values()) == 0


def test_negatives_no_false_confirmations():
    rng = np.random.default_rng(7)
    det = MarkerDetector('DICT_4X4_50', min_side_px=18)
    raw = MarkerDetector('DICT_4X4_50', min_side_px=0, min_side_ratio=0.0)
    conf = Confirmer(3, 3.0)
    raw_hits = frames = 0
    t = 0.0
    kinds = ['noise', 'rects', 'checker', 'randbits', 'lines']
    for i in range(1000):
        data, _ = negative_image(kinds[i % 5], SIZES[i % 2], rng)
        g = decode_gray(data)
        raw_hits += len(raw.detect(g))
        conf.update(t, 'cam', det.detect(g))
        frames += 1
        t += 0.2
    print('\nnegatives: %d frames, raw false detections=%d, confirmed=%s' % (frames, raw_hits, conf.ids()))
    assert conf.ids() == []


def test_negatives_with_guess_undistortion_no_false_confirmations():
    from go1_aruco.core import Preprocessor, Undistorter
    rng = np.random.default_rng(9)
    pre = Preprocessor(undistort=Undistorter.guess_fisheye(110, None, 1.0, 1.5))
    det = MarkerDetector('DICT_4X4_50', min_side_px=18)
    conf = Confirmer(3, 4.0)
    t = 0.0
    kinds = ['noise', 'rects', 'checker', 'randbits', 'lines']
    for i in range(500):
        data, _ = negative_image(kinds[i % 5], SIZES[0], rng)
        conf.update(t, 'cam', det.detect(pre(decode_gray(data))))
        t += 0.2
    assert conf.ids() == []
