"""/scan_raw -> /scan: drop rays that hit the robot itself or are out of range.

Rules (all parameters):
  * range_min / range_max: shorter rays -> NaN (ignored by SLAM, AMCL and costmaps),
    longer or missing rays -> +inf ("nothing up to max range", lets costmaps clear).
  * mask_sectors_deg: flat list [a0, a1, a0, a1, ...] of angular sectors in the laser
    frame (degrees, counter-clockwise from a0 to a1) -> NaN. For mounts/legs/cables.
  * body_box: [xmin, xmax, ymin, ymax] in base_frame; points that land inside -> NaN.
    Needs the STATIC TF base_frame -> laser (chains of static frames are resolved).
    Only /tf_static is subscribed (a Python listener on /tf costs a lot of CPU on
    the Jetson); a laser mounted via a dynamic TF is not supported.
The output keeps the input geometry (angle_min, increment, frame), so it is a drop-in
replacement for the raw scan.
"""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


def sector_mask(angles, sectors):
    """Boolean mask of angles (rad) inside any (a0, a1) sector, counter-clockwise a0 -> a1."""
    mask = np.zeros(len(angles), dtype=bool)
    for a0, a1 in sectors:
        span = (a1 - a0) % (2 * math.pi)
        mask |= ((angles - a0) % (2 * math.pi)) <= span
    return mask


def filter_ranges(ranges, angle_min, angle_inc, range_min, range_max,
                  sectors=(), box=None, mount=(0.0, 0.0, 0.0)):
    """Pure function used by the node and the unit tests.

    mount = (x, y, yaw) of the laser in the base frame (for the body box).
    Returns (filtered float32 array, counters dict).
    """
    r = np.asarray(ranges, dtype=np.float64).copy()
    n = len(r)
    angles = angle_min + np.arange(n) * angle_inc
    counts = {}
    finite = np.isfinite(r)
    too_close = finite & (r < range_min)
    too_far = ~np.isnan(r) & ~too_close & ((r > range_max) | ~finite)
    out = r.copy()
    out[too_far] = np.inf
    out[too_close] = np.nan
    counts['too_close'] = int(too_close.sum())
    if sectors:
        m = sector_mask(angles, sectors)
        out[m] = np.nan
        counts['sector'] = int(m.sum())
    if box is not None:
        xmin, xmax, ymin, ymax = box
        mx, my, myaw = mount
        valid = np.isfinite(out)
        a = angles + myaw
        px = mx + r * np.cos(a)
        py = my + r * np.sin(a)
        inside = valid & (px >= xmin) & (px <= xmax) & (py >= ymin) & (py <= ymax)
        out[inside] = np.nan
        counts['box'] = int(inside.sum())
    return out.astype(np.float32), counts


class ScanFilter(Node):

    def __init__(self):
        super().__init__('scan_filter')
        p = self.declare_parameter
        self.range_min = float(p('range_min', 0.10).value)
        self.range_max = float(p('range_max', 12.0).value)
        sec = [float(v) for v in p('mask_sectors_deg', [0.0, 0.0]).value]
        self.sectors = [(math.radians(sec[i]), math.radians(sec[i + 1]))
                        for i in range(0, len(sec) - 1, 2) if sec[i] != sec[i + 1]]
        box = [float(v) for v in p('body_box', [-0.33, 0.38, -0.17, 0.17]).value]
        self.use_box = bool(p('use_body_box', True).value) and len(box) == 4
        self.box = box if self.use_box else None
        self.base_frame = p('base_frame', 'base_link').value
        self.mount = None
        self.static = {}     # child -> (parent, x, y, yaw)
        static_qos = QoSProfile(depth=100, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=QoSReliabilityPolicy.RELIABLE,
                                history=QoSHistoryPolicy.KEEP_LAST)
        self.create_subscription(TFMessage, '/tf_static', self.on_static, static_qos)
        self.pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.sub = self.create_subscription(LaserScan, 'scan_raw', self.on_scan,
                                            qos_profile_sensor_data)
        self.total = {}
        self.n = 0
        self.create_timer(30.0, self.report)
        self.get_logger().info(
            f'scan_filter: range [{self.range_min}, {self.range_max}] m, '
            f'sectors(deg)={[(round(math.degrees(a), 1), round(math.degrees(b), 1)) for a, b in self.sectors]}, '
            f'body_box={self.box}')

    def on_static(self, msg):
        for t in msg.transforms:
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.static[t.child_frame_id.lstrip('/')] = (
                t.header.frame_id.lstrip('/'), t.transform.translation.x,
                t.transform.translation.y, yaw)

    def lookup_mount(self, frame):
        """Compose static transforms frame -> ... -> base_frame as planar (x, y, yaw)."""
        x = y = yaw = 0.0
        cur = frame.lstrip('/')
        for _ in range(10):
            if cur == self.base_frame:
                self.get_logger().info(f'laser mount in {self.base_frame}: x={x:.3f} '
                                       f'y={y:.3f} yaw={math.degrees(yaw):.1f}deg')
                return (x, y, yaw)
            if cur not in self.static:
                break
            parent, px, py, pyaw = self.static[cur]
            # pose of `frame` in parent = parent->cur transform applied to current pose
            x, y = px + x * math.cos(pyaw) - y * math.sin(pyaw), \
                py + x * math.sin(pyaw) + y * math.cos(pyaw)
            yaw += pyaw
            cur = parent
        self.get_logger().warn(f'no static TF {self.base_frame}->{frame} yet; body box off',
                               throttle_duration_sec=5.0)
        return None

    def on_scan(self, msg):
        box = None
        if self.use_box:
            if self.mount is None:
                self.mount = self.lookup_mount(msg.header.frame_id)
            if self.mount is not None:
                box = self.box
        out, counts = filter_ranges(msg.ranges, msg.angle_min, msg.angle_increment,
                                    self.range_min, self.range_max, self.sectors, box,
                                    self.mount or (0.0, 0.0, 0.0))
        msg.ranges = out.tolist()
        msg.range_min = float(self.range_min)
        msg.range_max = float(self.range_max)
        msg.intensities = []
        self.pub.publish(msg)
        self.n += 1
        for k, v in counts.items():
            self.total[k] = self.total.get(k, 0) + v

    def report(self):
        if self.n:
            avg = {k: round(v / self.n, 1) for k, v in self.total.items()}
            self.get_logger().info(f'scans={self.n}, masked rays per scan: {avg}')


def main(args=None):
    rclpy.init(args=args)
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
