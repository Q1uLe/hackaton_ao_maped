"""Save the current SLAM map: <dir>/<name>.pgm + .yaml (map_server format) and the
slam_toolbox pose graph <dir>/<name>.posegraph/.data.

  ros2 run go1_nav save_map --ros-args -p dir:=/data/maps -p name:=course

The PGM/YAML is written directly from /map (transient local), so it does not depend
on map_saver_cli. The pose graph is optional (needs slam_toolbox running); a failure
there is reported but the PGM is still saved.
"""

import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy


def write_map(grid, prefix, occupied_thresh=0.65, free_thresh=0.25):
    """Write an OccupancyGrid as trinary PGM + YAML. Returns the yaml path."""
    w, h = grid.info.width, grid.info.height
    data = np.array(grid.data, dtype=np.int16).reshape(h, w)
    img = np.full((h, w), 205, dtype=np.uint8)            # unknown
    img[(data >= 0) & (data <= free_thresh * 100)] = 254   # free
    img[data >= occupied_thresh * 100] = 0                 # occupied
    img = np.flipud(img)                                   # PGM row 0 = top (max y)
    with open(prefix + '.pgm', 'wb') as f:
        f.write(f'P5\n# go1_nav save_map\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())
    o = grid.info.origin
    q = o.orientation
    yaw = float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    with open(prefix + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(prefix)}.pgm\n'
                f'mode: trinary\n'
                f'resolution: {grid.info.resolution:.6f}\n'
                f'origin: [{o.position.x:.6f}, {o.position.y:.6f}, {yaw:.6f}]\n'
                f'negate: 0\n'
                f'occupied_thresh: {occupied_thresh}\n'
                f'free_thresh: {free_thresh}\n')
    return prefix + '.yaml'


class SaveMap(Node):

    def __init__(self):
        super().__init__('save_map')
        self.dir = self.declare_parameter('dir', '/data/maps').value
        self.name = self.declare_parameter('name', 'course').value
        self.timeout = float(self.declare_parameter('timeout', 10.0).value)
        self.posegraph = bool(self.declare_parameter('posegraph', True).value)
        self.map = None
        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)

    def on_map(self, msg):
        self.map = msg

    def run(self):
        os.makedirs(self.dir, exist_ok=True)
        prefix = os.path.join(self.dir, self.name)
        end = time.monotonic() + self.timeout
        while self.map is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
        if self.map is None:
            self.get_logger().error('no /map received: is slam_toolbox running?')
            return 1
        path = write_map(self.map, prefix)
        info = self.map.info
        self.get_logger().info(f'map saved: {path} ({info.width}x{info.height} @ '
                               f'{info.resolution} m)')
        if not self.posegraph:
            return 0
        try:
            from slam_toolbox.srv import SerializePoseGraph
        except ImportError:
            self.get_logger().warn('slam_toolbox python interfaces missing: pose graph skipped')
            return 0
        cli = self.create_client(SerializePoseGraph, 'slam_toolbox/serialize_map')
        if not cli.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn('slam_toolbox/serialize_map not available: pose graph skipped')
            return 0
        req = SerializePoseGraph.Request()
        req.filename = prefix
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=self.timeout)
        if fut.result() is None:
            self.get_logger().warn('pose graph serialization timed out')
        else:
            self.get_logger().info(f'pose graph saved: {prefix}.posegraph/.data '
                                   f'(result={fut.result().result})')
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = SaveMap()
    try:
        rc = node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(rc)
