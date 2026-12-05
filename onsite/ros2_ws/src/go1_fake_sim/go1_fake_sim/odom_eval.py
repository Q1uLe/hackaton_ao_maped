"""Odometry vs ground truth during a simulator run (tests only).

Subscribes to odometry topics (default /odom = the one Nav2 uses, /odom_driver = the
legged odometry of the simulator when lidar odometry owns /odom) and to sim/ground_truth.
Every odometry starts at its own zero; it is aligned to the ground-truth pose at its first
message (the robot stands still at the start). Writes the position / yaw error statistics
to `output` (JSON) every 5 s, so stopping the node at any time leaves a result.
"""

import json
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class OdomEval(Node):

    def __init__(self):
        super().__init__('odom_eval')
        topics = list(self.declare_parameter('topics', ['/odom', '/odom_driver']).value)
        self.output = self.declare_parameter('output', '').value
        self.gt = None
        self.gt_dist = 0.0
        self.data = {t: dict(origin=None, n=0, sum_e=0.0, max_e=0.0, sum_y=0.0, max_y=0.0,
                             last=None) for t in topics}
        for t in topics:
            self.create_subscription(Odometry, t, lambda m, t=t: self.on_odom(t, m), 20)
        self.create_subscription(Odometry, 'sim/ground_truth', self.on_gt, 50)
        self.create_timer(5.0, self.write)

    def on_gt(self, msg):
        p = msg.pose.pose
        g = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.gt is not None:
            self.gt_dist += math.hypot(g[0] - self.gt[0], g[1] - self.gt[1])
        self.gt = g

    def on_odom(self, topic, msg):
        if self.gt is None:
            return
        d = self.data[topic]
        p = msg.pose.pose
        o = (p.position.x, p.position.y, yaw_of(p.orientation))
        if d['origin'] is None:
            # odom pose o corresponds to gt now: world = G0 * O0^-1 * o
            g = self.gt
            dyaw = wrap(g[2] - o[2])
            c, s = math.cos(dyaw), math.sin(dyaw)
            d['origin'] = (g[0] - (c * o[0] - s * o[1]), g[1] - (s * o[0] + c * o[1]), dyaw)
            return
        ox, oy, oyaw = d['origin']
        c, s = math.cos(oyaw), math.sin(oyaw)
        w = (ox + c * o[0] - s * o[1], oy + s * o[0] + c * o[1], wrap(oyaw + o[2]))
        e = math.hypot(w[0] - self.gt[0], w[1] - self.gt[1])
        ey = abs(wrap(w[2] - self.gt[2]))
        d['n'] += 1
        d['sum_e'] += e
        d['sum_y'] += ey
        d['max_e'] = max(d['max_e'], e)
        d['max_y'] = max(d['max_y'], ey)
        d['last'] = (e, ey)

    def summary(self):
        out = dict(gt_distance_m=round(self.gt_dist, 2))
        for t, d in self.data.items():
            if not d['n']:
                out[t] = None
                continue
            out[t] = dict(samples=d['n'],
                          pos_err_mean=round(d['sum_e'] / d['n'], 3),
                          pos_err_max=round(d['max_e'], 3),
                          pos_err_final=round(d['last'][0], 3),
                          yaw_err_mean_deg=round(math.degrees(d['sum_y'] / d['n']), 2),
                          yaw_err_max_deg=round(math.degrees(d['max_y']), 2),
                          yaw_err_final_deg=round(math.degrees(d['last'][1]), 2))
        return out

    def write(self):
        if self.output:
            with open(self.output, 'w') as f:
                json.dump(self.summary(), f, indent=1)


def main(args=None):
    rclpy.init(args=args)
    node = OdomEval()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.write()
        print('ODOM_EVAL ' + json.dumps(node.summary()), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
