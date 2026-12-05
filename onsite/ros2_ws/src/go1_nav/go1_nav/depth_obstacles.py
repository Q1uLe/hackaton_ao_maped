"""Obstacles below the lidar plane from the front RealSense depth image -> virtual LaserScan.

The 2D lidar sees only its own plane (~0.4 m above the floor); a low box is invisible to it.
This node samples the depth image sparsely (every `stride`-th pixel, at most `rate_hz`),
projects the samples to base_link with the static TF base_link -> <depth optical frame>
(so a pitched camera is handled), keeps the points in a height band above the floor and
within a short range, and publishes ONE LaserScan in base_link:

  * a bin (1 deg by default) with >= `min_points` obstacle points -> range of the nearest one
    (the costmap marks it);
  * a bin where enough pixels are valid but none is an obstacle -> +inf (with
    `inf_is_valid: true` the costmap clears along the ray, up to its raytrace_max_range);
  * a bin with too few valid pixels (black, too close, out of the camera view) -> NaN
    (no information: nothing is marked or cleared).

Why a LaserScan and not a PointCloud2: ~90 floats per message instead of thousands of
points, and the obstacle layer raytraces 90 rays instead of one per point (cheap on the
Jetson Nano next to Nav2). We lose the height of the obstacle, which the costmap does
not need (the band filter is applied here).

Use it in a SEPARATE obstacle layer (go1_nav/config/nav2_depth.yaml): if it were a second
source of the lidar layer, the lidar rays passing ABOVE a low box would clear its cells.

Pure numpy core (DepthProjector) + a thin ROS node (DepthObstacles); the core is unit-tested.
"""

import math

import numpy as np

# ----------------------------------------------------------------------------- core


def quat_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class DepthProjector:
    """Sparse depth samples -> virtual scan bins in base_link.

    K: 3x3 intrinsics of the depth image; (width, height): image size;
    R, t: rotation / translation of the optical frame in base_link (p_base = R p_opt + t).
    """

    def __init__(self, K, width, height, R, t, stride=4, base_height=0.30,
                 min_height=0.06, max_height=0.55, min_range=0.10, max_range=1.8,
                 min_depth=0.15, max_depth=4.0, angle_min=-0.8, angle_max=0.8,
                 angle_increment=math.radians(1.0), min_points=3, min_valid_ratio=0.3):
        self.width, self.height, self.stride = int(width), int(height), max(1, int(stride))
        fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
        o = self.stride // 2
        self.rows = np.arange(o, self.height, self.stride)
        self.cols = np.arange(o, self.width, self.stride)
        vv, uu = np.meshgrid(self.rows, self.cols, indexing='ij')
        rays_opt = np.stack(((uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, dtype=float)),
                            axis=-1).reshape(-1, 3)             # z_opt = 1: point = depth * ray
        self.R = np.asarray(R, dtype=float)
        self.t = np.asarray(t, dtype=float)
        self.rays = rays_opt @ self.R.T                          # in base_link
        self.floor_z = -float(base_height)
        self.min_h, self.max_h = float(min_height), float(max_height)
        self.min_r, self.max_r = float(min_range), float(max_range)
        self.min_d, self.max_d = float(min_depth), float(max_depth)
        self.angle_min, self.inc = float(angle_min), float(angle_increment)
        self.nbins = int(round((float(angle_max) - self.angle_min) / self.inc)) + 1
        self.min_points = int(min_points)
        self.min_valid_ratio = float(min_valid_ratio)
        # every sample belongs to the bin of its ray direction (also when its depth is invalid).
        # Only rays that would meet the floor within max_depth count for "is this bin seen":
        # an upward ray into open space returns nothing on a real camera and says nothing.
        ray_az = np.arctan2(self.rays[:, 1], self.rays[:, 0])
        self.ray_bin = np.floor((ray_az - self.angle_min) / self.inc + 0.5).astype(int)
        with np.errstate(divide='ignore', invalid='ignore'):
            floor_depth = np.where(self.rays[:, 2] < -1e-6,
                                   (self.floor_z - self.t[2]) / self.rays[:, 2], np.inf)
        self.expect = (floor_depth <= self.max_d) & (self.ray_bin >= 0) & (self.ray_bin < self.nbins)
        self.samples_per_bin = np.bincount(self.ray_bin[self.expect], minlength=self.nbins)

    def near_floor_distance(self):
        """Horizontal distance from base_link to the nearest floor point in view (the
        camera is blind closer than this: use it as raytrace_min_range of the layer)."""
        down = self.rays[:, 2] < -1e-6
        if not down.any():
            return math.inf
        s = (self.floor_z - self.t[2]) / self.rays[down, 2]
        p = self.t[None, :2] + s[:, None] * self.rays[down, :2]
        return float(np.hypot(p[:, 0], p[:, 1]).min())

    def sample(self, depth_m):
        """Sparse samples (flattened like self.rays) of a full-size depth image in metres."""
        return depth_m[np.ix_(self.rows, self.cols)].reshape(-1)

    def scan(self, depth_samples):
        """depth_samples (N,) metres (0/NaN = invalid) -> (ranges[nbins], stats dict)."""
        d = np.asarray(depth_samples, dtype=float)
        valid = np.isfinite(d) & (d >= self.min_d) & (d <= self.max_d)
        p = self.t[None, :] + d[valid, None] * self.rays[valid]
        h = p[:, 2] - self.floor_z
        r = np.hypot(p[:, 0], p[:, 1])
        b = np.floor((np.arctan2(p[:, 1], p[:, 0]) - self.angle_min) / self.inc + 0.5).astype(int)
        inb = (b >= 0) & (b < self.nbins)
        obst = inb & (h >= self.min_h) & (h <= self.max_h) & (r >= self.min_r) & (r <= self.max_r)

        n_valid = np.bincount(self.ray_bin[valid & self.expect], minlength=self.nbins)
        n_obst = np.bincount(b[obst], minlength=self.nbins)
        nearest = np.full(self.nbins, np.inf)
        np.minimum.at(nearest, b[obst], r[obst])

        ranges = np.full(self.nbins, np.nan)
        seen = (self.samples_per_bin > 0) & \
            (n_valid >= self.min_valid_ratio * np.maximum(self.samples_per_bin, 1))
        ranges[seen] = np.inf
        hit = n_obst >= self.min_points
        ranges[hit] = nearest[hit]
        stats = dict(valid=int(valid.sum()), samples=int(len(d)),
                     obstacle_points=int(obst.sum()), bins_hit=int(hit.sum()),
                     bins_clear=int((seen & ~hit).sum()))
        return ranges, stats


def depth_image_to_m(encoding, data, width, height, step):
    """sensor_msgs/Image (16UC1 mm or 32FC1 m) -> float32 array in metres (0 = invalid)."""
    buf = np.frombuffer(bytes(data) if not isinstance(data, (bytes, bytearray)) else data,
                        dtype=np.uint8)
    if encoding in ('16UC1', 'mono16'):
        img = buf.view('<u2').reshape(height, step // 2)[:, :width]
        return img.astype(np.float32) * 0.001
    if encoding == '32FC1':
        img = buf.view('<f4').reshape(height, step // 4)[:, :width]
        return np.nan_to_num(img, nan=0.0, posinf=0.0, neginf=0.0)
    raise ValueError(f'unsupported depth encoding {encoding!r} (need 16UC1 or 32FC1)')


# ----------------------------------------------------------------------------- ROS node


def main(args=None):
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    class DepthObstacles(Node):

        def __init__(self):
            super().__init__('depth_obstacles')
            p = self.declare_parameter
            # defaults = go1_bringup/sensors.launch.py (realsense2_camera, camera_name "camera")
            self.depth_topic = p('depth_topic', '/camera/depth/image_rect_raw').value
            self.info_topic = p('info_topic', '/camera/depth/camera_info').value
            self.scan_topic = p('scan_topic', '/depth_obstacles/scan').value
            self.base_frame = p('base_frame', 'base_link').value
            self.rate_hz = float(p('rate_hz', 5.0).value)
            self.cfg = dict(
                stride=int(p('stride', 4).value),
                base_height=float(p('base_height', 0.30).value),    # MEASURE: base_link above floor
                min_height=float(p('min_height', 0.06).value),
                max_height=float(p('max_height', 0.55).value),
                min_range=float(p('min_range', 0.10).value),
                max_range=float(p('max_range', 1.8).value),
                min_depth=float(p('min_depth', 0.15).value),
                max_depth=float(p('max_depth', 4.0).value),
                angle_min=float(p('angle_min', -0.8).value),
                angle_max=float(p('angle_max', 0.8).value),
                angle_increment=math.radians(float(p('angle_increment_deg', 1.0).value)),
                min_points=int(p('min_points', 3).value),
                min_valid_ratio=float(p('min_valid_ratio', 0.3).value))
            self.info = None
            self.proj = None
            self.proj_key = None
            self.last_t = None
            self.count = 0
            self.busy_s = 0.0
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.pub = self.create_publisher(LaserScan, self.scan_topic, 5)
            self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
            self.create_subscription(Image, self.depth_topic, self.on_depth, qos_profile_sensor_data)
            self.create_timer(30.0, self.report)
            self.get_logger().info(f'depth_obstacles: {self.depth_topic} -> {self.scan_topic} '
                                   f'({self.base_frame}), {self.cfg}')

        def on_info(self, msg):
            self.info = msg

        def projector(self, msg):
            key = (msg.header.frame_id, msg.width, msg.height)
            if self.proj is not None and self.proj_key == key:
                return self.proj
            if self.info is None:
                return None
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id, Time())
            except TransformException as e:
                self.get_logger().warn(f'no TF {self.base_frame} <- {msg.header.frame_id}: {e}',
                                       throttle_duration_sec=5.0)
                return None
            q, tr = tf.transform.rotation, tf.transform.translation
            K = np.array(self.info.k, dtype=float).reshape(3, 3)
            if self.info.width and (self.info.width != msg.width):     # info of another profile
                s = msg.width / float(self.info.width)
                K[:2] *= s
            self.proj = DepthProjector(K, msg.width, msg.height, quat_to_matrix(q.x, q.y, q.z, q.w),
                                       [tr.x, tr.y, tr.z], **self.cfg)
            self.proj_key = key
            self.get_logger().info(
                f'camera {msg.header.frame_id} {msg.width}x{msg.height} at base_link '
                f'({tr.x:.2f}, {tr.y:.2f}, {tr.z:.2f}); {len(self.proj.rays)} samples, '
                f'{self.proj.nbins} bins; floor visible from '
                f'{self.proj.near_floor_distance():.2f} m (set raytrace_min_range >= this)')
            return self.proj

        def on_depth(self, msg):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.last_t is not None and 0.0 <= t - self.last_t < 0.95 / self.rate_hz:
                return
            proj = self.projector(msg)
            if proj is None:
                return
            self.last_t = t
            import time
            t0 = time.process_time()
            try:
                depth = depth_image_to_m(msg.encoding, msg.data, msg.width, msg.height, msg.step)
            except ValueError as e:
                self.get_logger().error(str(e), throttle_duration_sec=10.0)
                return
            ranges, self.stats = proj.scan(proj.sample(depth))
            out = LaserScan()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.base_frame
            out.angle_min = proj.angle_min
            out.angle_increment = proj.inc
            out.angle_max = proj.angle_min + (proj.nbins - 1) * proj.inc
            out.range_min = 0.05
            # +inf bins become range_max - eps in the costmap (inf_is_valid): keep range_max
            # above obstacle_max_range of the layer so a clearing ray never marks its end.
            out.range_max = proj.max_r + 0.4
            out.scan_time = 1.0 / self.rate_hz
            out.ranges = ranges.astype(np.float32).tolist()
            self.pub.publish(out)
            self.count += 1
            self.busy_s += time.process_time() - t0

        def report(self):
            if self.count:
                self.get_logger().info(
                    f'{self.count} scans, {1000 * self.busy_s / self.count:.1f} ms CPU each, '
                    f'last {getattr(self, "stats", {})}')
                self.count, self.busy_s = 0, 0.0

    from .node_runner import run
    run(DepthObstacles, args)
