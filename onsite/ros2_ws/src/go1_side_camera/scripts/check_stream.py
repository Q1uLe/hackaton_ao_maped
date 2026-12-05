#!/usr/bin/env python3
"""Stream checker for go1_side_camera (works with any CompressedImage topic).

Subscribes (sensor-data QoS), decodes the JPEGs, measures rate / latency / size, optionally
verifies an ArUco marker (cv2.aruco) and the test-pattern frame counter, and reports the CPU
use of the driver process (read from /proc). Exit code 0 = all checks passed.

  ros2 run go1_side_camera check_stream.py --topic /camera_left/image_raw/compressed \
      --duration 10 --marker-id 7 --min-rate 10
Without --marker-id only rate/decode are checked (real camera). --counter checks the
test-pattern counter strip (source:=test_pattern only).
"""
import argparse
import os
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

ARUCO_DICTS = {'4X4_50': 'DICT_4X4_50', '4X4_100': 'DICT_4X4_100', '5X5_50': 'DICT_5X5_50',
               '6X6_50': 'DICT_6X6_50', 'ORIGINAL': 'DICT_ARUCO_ORIGINAL'}


def proc_cpu_seconds(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            parts = f.read().rsplit(')', 1)[1].split()
        return (int(parts[11]) + int(parts[12])) / os.sysconf('SC_CLK_TCK')
    except Exception:
        return None


def find_pid(name):
    try:
        out = subprocess.check_output(['pgrep', '-f', name], text=True).split()
        return int(out[0]) if out else None
    except Exception:
        return None


def read_counter(gray):
    w = gray.shape[1]
    cc = max(8, w // 48)
    v = 0
    for i in range(16):
        x0, y0 = 2 + i * cc + cc // 4, 2 + cc // 4
        m = gray[y0:y0 + max(1, cc // 2), x0:x0 + max(1, cc // 2)].mean()
        v = (v << 1) | (1 if m > 127 else 0)
    return v


class Checker(Node):
    def __init__(self, topic):
        super().__init__('check_stream')
        self.rows = []  # (recv_time, stamp, size, frame_id, fmt, jpeg)
        self.create_subscription(CompressedImage, topic, self.cb, qos_profile_sensor_data)

    def cb(self, m):
        now = self.get_clock().now().nanoseconds * 1e-9
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.rows.append((now, st, len(m.data), m.header.frame_id, m.format, bytes(m.data)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/camera_left/image_raw/compressed')
    ap.add_argument('--duration', type=float, default=10.0)
    ap.add_argument('--min-rate', type=float, default=10.0)
    ap.add_argument('--marker-id', type=int, default=-1, help='expected ArUco id (-1: skip)')
    ap.add_argument('--dict', default='4X4_50', choices=list(ARUCO_DICTS))
    ap.add_argument('--counter', action='store_true', help='check test-pattern frame counter')
    ap.add_argument('--pid', type=int, default=0, help='driver PID for CPU (default: pgrep side_camera_node)')
    ap.add_argument('--save', default='', help='save the last decoded frame to this file')
    a = ap.parse_args()

    rclpy.init()
    node = Checker(a.topic)
    pid = a.pid or find_pid('side_camera_node')
    t_start = time.time()
    cpu0 = proc_cpu_seconds(pid) if pid else None
    while time.time() - t_start < a.duration and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    wall = time.time() - t_start
    cpu1 = proc_cpu_seconds(pid) if pid else None
    rows = node.rows
    ok = True

    def check(cond, msg):
        nonlocal ok
        print(('PASS ' if cond else 'FAIL ') + msg)
        ok = ok and cond

    check(len(rows) >= 3, f'received {len(rows)} messages in {wall:.1f} s on {a.topic}')
    if len(rows) < 3:
        return 1
    rx = np.array([r[0] for r in rows])
    rate = (len(rows) - 1) / (rx[-1] - rx[0])
    check(rate >= a.min_rate, f'rate {rate:.1f} Hz (min {a.min_rate})')
    check(all(r[4] == 'jpeg' for r in rows), f'format == jpeg ({set(r[4] for r in rows)})')
    check(len(set(r[3] for r in rows)) == 1, f'frame_id {set(r[3] for r in rows)}')
    lat = np.array([r[0] - r[1] for r in rows]) * 1000.0
    print(f'INFO latency (receive - header.stamp): mean {lat.mean():.1f} ms, p95 {np.percentile(lat, 95):.1f} ms, '
          f'max {lat.max():.1f} ms')
    check(abs(lat.mean()) < 500, 'stamps are close to receive time (|mean latency| < 500 ms)')
    sizes = np.array([r[2] for r in rows]) / 1024.0
    print(f'INFO jpeg size mean {sizes.mean():.0f} KB -> {sizes.mean() * rate / 1024:.2f} MB/s')

    # Decode every message; marker / counter checks on all of them.
    dec_ok = marker_ok = 0
    counters = []
    dct = None
    if a.marker_id >= 0:
        dct = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICTS[a.dict]))
    last_img = None
    for r in rows:
        img = cv2.imdecode(np.frombuffer(r[5], np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        dec_ok += 1
        last_img = img
        if dct is not None:
            if hasattr(cv2.aruco, 'ArucoDetector'):
                corners, ids, _ = cv2.aruco.ArucoDetector(dct, cv2.aruco.DetectorParameters()).detectMarkers(img)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(img, dct)
            if ids is not None and a.marker_id in ids.flatten().tolist():
                marker_ok += 1
        if a.counter:
            counters.append(read_counter(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)))
    check(dec_ok == len(rows), f'JPEG decode {dec_ok}/{len(rows)} ({last_img.shape[1]}x{last_img.shape[0]})')
    if dct is not None:
        check(marker_ok >= 0.95 * len(rows), f'ArUco id {a.marker_id} ({a.dict}) found in {marker_ok}/{len(rows)} frames')
    if a.counter:
        c = np.array(counters)
        d = np.diff(c) % 65536
        check(np.all(d >= 1), f'frame counter strictly increasing (first {c[0]}, last {c[-1]}, '
                              f'dropped by rate limit {int(d.sum() - len(d))})')
    if cpu0 is not None and cpu1 is not None:
        print(f'INFO driver pid {pid}: CPU {(cpu1 - cpu0) / wall * 100:.0f} % of one core over {wall:.1f} s')
    else:
        print('INFO CPU: driver PID not found (pass --pid)')
    if a.save and last_img is not None:
        cv2.imwrite(a.save, last_img)
    print('RESULT', 'PASS' if ok else 'FAIL')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
