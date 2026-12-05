#!/usr/bin/env python3
"""Read-only probe of the ROS 2 graph for scripts/collect_feedback.sh.

Subscribes (never publishes, never calls services) to every topic for N seconds and writes
  <out>/ros_probe.txt   human summary: nodes, topics with types / publisher counts / rates / age of stamps
  <out>/ros_probe.json  the same, machine readable, plus the first message of every topic (big arrays shortened,
                        image/map data dropped)
Run inside a container with ROS sourced:  python3 ros_probe.py --out DIR [--seconds 8]
"""
import argparse
import json
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message

SKIP_TOPICS = {'/rosout', '/parameter_events'}
SKIP_TYPES = {'sensor_msgs/msg/Image', 'sensor_msgs/msg/PointCloud2'}  # heavy raw streams: listed, not subscribed
LATCHED = {'/tf_static', '/map', '/aruco/unique_ids', '/mission/state', '/map_metadata'}
MAX_LIST = 40


def shorten(obj):
    if isinstance(obj, dict):
        return {k: shorten(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        if len(obj) > MAX_LIST:
            return [shorten(v) for v in obj[:8]] + ['... %d items in total' % len(obj)]
        return [shorten(v) for v in obj]
    if isinstance(obj, (bytes, bytearray)):
        return '<%d bytes>' % len(obj)
    if hasattr(obj, 'tolist'):
        return shorten(obj.tolist())
    return obj


class Probe(Node):
    def __init__(self):
        super().__init__('feedback_probe')
        self.stats = {}

    def watch(self, topic, type_str):
        msg_type = get_message(type_str)
        latched = topic in LATCHED
        qos = QoSProfile(depth=5 if not latched else 1,
                         reliability=QoSReliabilityPolicy.RELIABLE if latched else QoSReliabilityPolicy.BEST_EFFORT,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL if latched else QoSDurabilityPolicy.VOLATILE)
        st = {'type': type_str, 'n': 0, 't0': None, 't1': None, 'ages': [], 'first': None}
        self.stats[topic] = st

        def cb(msg, st=st):
            now = time.monotonic()
            st['n'] += 1
            st['t0'] = st['t0'] or now
            st['t1'] = now
            hdr = getattr(msg, 'header', None)
            if hdr is not None and len(st['ages']) < 200:
                stamp = hdr.stamp.sec + hdr.stamp.nanosec * 1e-9
                if stamp > 1e6:
                    st['ages'].append(self.get_clock().now().nanoseconds * 1e-9 - stamp)
            if st['first'] is None:
                st['first'] = shorten(message_to_ordereddict(msg))
        self.create_subscription(msg_type, topic, cb, qos)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--seconds', type=float, default=8.0)
    args = ap.parse_args()

    rclpy.init()
    node = Probe()
    end = time.monotonic() + 2.5  # discovery
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    topics = {}
    for name, types in sorted(node.get_topic_names_and_types()):
        topics[name] = {'types': types, 'publishers': node.count_publishers(name),
                        'subscribers': node.count_subscribers(name)}
    nodes = sorted('%s%s' % (ns if ns != '/' else '', '/' + n) for n, ns in node.get_node_names_and_namespaces())

    skipped = []
    for name, info in topics.items():
        t = info['types'][0]
        if name in SKIP_TOPICS or info['publishers'] == 0:
            continue
        if t in SKIP_TYPES:
            skipped.append(name)
            continue
        try:
            node.watch(name, t)
        except Exception as exc:  # unknown type etc.
            info['error'] = str(exc)

    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    report = {'seconds': args.seconds, 'nodes': nodes, 'skipped_heavy_topics': skipped, 'topics': {}}
    lines = ['nodes (%d):' % len(nodes)] + ['  ' + n for n in nodes]
    lines += ['', '%-46s %-40s %4s %8s %s' % ('topic', 'type', 'pubs', 'Hz', 'stamp age s (min/median/max)')]
    for name, info in topics.items():
        st = node.stats.get(name)
        rec = dict(info)
        hz, age = '', ''
        if st:
            n = st['n']
            rec['messages'] = n
            if n > 1 and st['t1'] > st['t0']:
                rec['hz'] = round((n - 1) / (st['t1'] - st['t0']), 2)
                hz = '%.2f' % rec['hz']
            elif n == 1:
                hz = 'latched/1'
            else:
                hz = '0'
            if st['ages']:
                a = st['ages']
                rec['stamp_age_s'] = {'min': round(min(a), 3), 'median': round(statistics.median(a), 3), 'max': round(max(a), 3)}
                age = '%.3f/%.3f/%.3f' % (min(a), statistics.median(a), max(a))
            rec['first_message'] = st['first']
        elif name in skipped:
            hz = '(not probed: raw image/cloud)'
        report['topics'][name] = rec
        lines.append('%-46s %-40s %4d %8s %s' % (name, info['types'][0], info['publishers'], hz, age))
    with open(args.out + '/ros_probe.txt', 'w') as f:
        f.write('\n'.join(lines) + '\n')
    with open(args.out + '/ros_probe.json', 'w') as f:
        json.dump(report, f, indent=1, default=str)
    print('\n'.join(lines))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
