"""aruco_replay: run the detector core offline over saved frames or a rosbag2.

  aruco_replay --frames DIR  [--fps 5] [--camera NAME]     # folder of JPEG/PNG; subfolders = cameras
  aruco_replay --bag BAG_DIR [--topic /cam/compressed=camera_left ...]
Common:
  --params config/aruco.yaml    detector parameters (the aruco_detector section)
  --set min_side_px=15 --set camera_left.rotate=90         override parameters
  --sweep min_side_px=12,15,18,25                          confirmed IDs per value
  --annotate OUTDIR             write annotated frames (green=accepted, red=rejected)
  --json out.json               machine-readable report

Timing: bag = message timestamps, folder = index / --fps. The per-stream rate limit and the
confirmation window use that time, i.e. the same rules as the node.
"""
import argparse
import collections
import glob
import json
import os
import statistics
import sys
import time

import cv2
import numpy as np
import yaml

from go1_aruco.core import Confirmer, build_detector, build_stream_processor

DEFAULT_TOPICS = ['/camera_left/image_raw/compressed', '/camera_right/image_raw/compressed',
                  '/camera/color/image_raw/compressed']
DEFAULT_NAMES = ['camera_left', 'camera_right', 'camera']


# ------------------------------------------------------------------ sources
def frames_from_folder(root, fps, camera):
    """Yield (t, camera, jpeg_or_png_bytes, label)."""
    subs = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d)))
    groups = [(d, os.path.join(root, d)) for d in subs] or [(camera, root)]
    out = []
    for cam, path in groups:
        files = sorted(f for ext in ('jpg', 'jpeg', 'png', 'JPG', 'PNG')
                       for f in glob.glob(os.path.join(path, '*.' + ext)))
        for i, f in enumerate(files):
            with open(f, 'rb') as fh:
                out.append((i / fps, cam, fh.read(), os.path.basename(f)))
    return sorted(out, key=lambda x: (x[0], x[1]))


def frames_from_bag(uri, topic_map, max_frames=0):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage
    last = None
    for storage in ('sqlite3', 'mcap'):
        try:
            reader = rosbag2_py.SequentialReader()
            reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id=storage),
                        rosbag2_py.ConverterOptions('', ''))
            break
        except Exception as e:      # wrong storage plugin
            last = e
            reader = None
    if reader is None:
        raise RuntimeError('cannot open bag %s: %s' % (uri, last))
    out, t0, n = [], None, 0
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        cam = topic_map.get(topic)
        if cam is None:
            continue
        msg = deserialize_message(data, CompressedImage)
        t0 = t_ns if t0 is None else t0
        out.append(((t_ns - t0) * 1e-9, cam, bytes(msg.data), '%s@%.2f' % (cam, (t_ns - t0) * 1e-9)))
        n += 1
        if max_frames and n >= max_frames:
            break
    return out


# ------------------------------------------------------------------ analysis
def analyse(frames, params, annotate_dir=None, min_period_scale=0.85):
    get = lambda k, dv: params.get(k, dv)
    detector = build_detector(get)
    cams = sorted({f[1] for f in frames})
    procs = {c: build_stream_processor(get, c, detector, get('decode_reduce', 1)) for c in cams}
    default_rate = float(params.get('max_rate_hz', 5.0))
    conf = Confirmer(int(params.get('confirm_frames', 3)), float(params.get('confirm_window_s', 4.0)))
    stats = {c: dict(frames=0, rate_skipped=0, errors=0, times=[], dets=collections.defaultdict(list),
                     rej=collections.defaultdict(lambda: collections.Counter()),
                     shape=None) for c in cams}
    last_t = {}
    confirmed_log = []
    if annotate_dir:
        os.makedirs(annotate_dir, exist_ok=True)
    for t, cam, data, label in frames:
        st = stats[cam]
        rate = float(params.get(cam + '.max_rate_hz', default_rate))
        if rate > 0 and cam in last_t and t - last_t[cam] < min_period_scale / rate:
            st['rate_skipped'] += 1
            continue
        last_t[cam] = t
        t0 = time.perf_counter()
        try:
            gray, ok, bad = procs[cam].process(data)
        except Exception:
            st['errors'] += 1
            continue
        st['times'].append(time.perf_counter() - t0)
        st['frames'] += 1
        st['shape'] = gray.shape[::-1]
        for d in ok:
            st['dets'][d.id].append(d.side_px)
        for mid, why, side in bad:
            st['rej'][mid][why] += 1
            st['dets'][mid]            # make the id appear even if never accepted
        for mid, info in conf.update(t, cam, ok):
            confirmed_log.append({'id': mid, 'camera': cam, 't': round(t, 2),
                                  'side_px': info['side_px'], 'label': label})
        if annotate_dir and (ok or bad):
            img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            for d in ok:
                p = d.corners.astype(np.int32).reshape(-1, 1, 2)
                cv2.polylines(img, [p], True, (0, 255, 0), 2)
                cv2.putText(img, '%d %.0fpx' % (d.id, d.side_px), tuple(p[0, 0]),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            # rejected: re-detect raw to get the corners
            for mid, quad in detector.detect_raw(gray):
                if not any(mid == d.id and np.allclose(quad, d.corners) for d in ok):
                    p = quad.astype(np.int32).reshape(-1, 1, 2)
                    cv2.polylines(img, [p], True, (0, 0, 255), 1)
                    cv2.putText(img, '%d?' % mid, tuple(p[0, 0]), cv2.FONT_HERSHEY_SIMPLEX,
                                0.5, (0, 0, 255), 1)
            cv2.imwrite(os.path.join(annotate_dir, '%s_%s.jpg' % (cam, os.path.splitext(label)[0].replace('/', '_'))), img)
    return {'cams': stats, 'confirmed': confirmed_log, 'confirmed_ids': conf.ids(),
            'params': {k: params[k] for k in ('min_side_px', 'confirm_frames', 'confirm_window_s',
                                              'max_rate_hz', 'dictionary') if k in params}}


def p95(v):
    return sorted(v)[int(0.95 * (len(v) - 1))] if v else 0.0


def report(res):
    lines = []
    for cam, st in res['cams'].items():
        t = st['times']
        lines.append('== %s: %d frames processed (%d skipped by rate limit, %d errors), image %s, '
                     '%.1f ms/frame (p95 %.1f)' % (cam, st['frames'], st['rate_skipped'], st['errors'],
                                                    st['shape'], 1e3 * statistics.mean(t) if t else 0,
                                                    1e3 * p95(t)))
        ids = sorted(set(st['dets']) | set(st['rej']))
        if not ids:
            lines.append('   no marker candidates at all')
        for i in ids:
            sides = st['dets'].get(i, [])
            rej = dict(st['rej'].get(i, {}))
            s = ('accepted %3d, side px min/med/max %.0f/%.0f/%.0f' % (
                len(sides), min(sides), statistics.median(sides), max(sides))) if sides else 'accepted   0'
            lines.append('   id %-3d %s%s' % (i, s, ('   rejected: %s' % rej) if rej else ''))
    lines.append('')
    for c in res['confirmed']:
        lines.append('CONFIRMED id=%d by %s at t=%.1fs (side %.0fpx, %s)' % (
            c['id'], c['camera'], c['t'], c['side_px'], c['label']))
    lines.append('CONFIRMED IDS with %s: %s' % (res['params'], res['confirmed_ids']))
    return '\n'.join(lines)


def load_params(path):
    if not path:
        return {}
    with open(path) as f:
        data = yaml.safe_load(f)
    if 'ros__parameters' not in data:
        data = next(iter(data.values()))
    return dict(data['ros__parameters'])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--frames')
    ap.add_argument('--bag')
    ap.add_argument('--topic', action='append', default=[], help='TOPIC=camera_name (repeatable)')
    ap.add_argument('--camera', default='camera', help='camera name for a flat frames folder')
    ap.add_argument('--fps', type=float, default=5.0)
    ap.add_argument('--max-frames', type=int, default=0)
    ap.add_argument('--params')
    ap.add_argument('--set', action='append', default=[])
    ap.add_argument('--sweep')
    ap.add_argument('--annotate')
    ap.add_argument('--json')
    a = ap.parse_args(argv)
    if bool(a.frames) == bool(a.bag):
        ap.error('give exactly one of --frames / --bag')
    params = load_params(a.params)
    for kv in a.set:
        k, v = kv.split('=', 1)
        params[k] = yaml.safe_load(v)
    if a.frames:
        frames = frames_from_folder(a.frames, a.fps, a.camera)
    else:
        tmap = dict(zip(params.get('topics', DEFAULT_TOPICS), params.get('camera_names', DEFAULT_NAMES)))
        for tv in a.topic:
            t, c = tv.split('=', 1)
            tmap[t] = c
        frames = frames_from_bag(a.bag, tmap, a.max_frames)
    if a.max_frames:
        frames = frames[:a.max_frames]
    if not frames:
        print('no frames found', file=sys.stderr)
        return 1
    print('%d frames, cameras: %s' % (len(frames), sorted({f[1] for f in frames})))
    res = analyse(frames, params, a.annotate)
    print(report(res))
    if a.sweep:
        key, vals = a.sweep.split('=', 1)
        print('\nSWEEP %s' % key)
        for v in vals.split(','):
            p2 = dict(params)
            p2[key] = yaml.safe_load(v)
            r = analyse(frames, p2)
            print('  %s=%s -> confirmed %s' % (key, v, r['confirmed_ids']))
    if a.json:
        def clean(o):
            if isinstance(o, dict):
                return {str(k): clean(v) for k, v in o.items()}
            if isinstance(o, (list, tuple)):
                return [clean(v) for v in o]
            if isinstance(o, (np.floating, np.integer)):
                return o.item()
            return o
        slim = {'confirmed': res['confirmed'], 'confirmed_ids': res['confirmed_ids'], 'cams': {
            c: {'frames': s['frames'], 'rate_skipped': s['rate_skipped'],
                'ms_per_frame': 1e3 * statistics.mean(s['times']) if s['times'] else 0,
                'detections': {str(i): v for i, v in s['dets'].items()},
                'rejected': {str(i): dict(v) for i, v in s['rej'].items()}}
            for c, s in res['cams'].items()}}
        with open(a.json, 'w') as f:
            json.dump(clean(slim), f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
