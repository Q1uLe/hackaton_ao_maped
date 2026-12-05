"""Lidar odometry fallback: /scan (+ /imu/data yaw if present) -> /odom and TF odom -> base_link.

Alternative to the stock-gait driver odometry (HighState), selected with odometry:=lidar
(go1_nav navigation/mapping launch, go1_bringup). In that mode the driver must NOT publish
the TF (go1_bringup passes publish_tf:=false and moves its odometry to /odom_driver).

Method (LidarOdometry, pure numpy/scipy, unit-tested):
  * scan points -> base_link (static TF base_link -> laser), 5 cm voxel downsampling;
  * every scan is matched against the current KEYFRAME (not the previous scan, which
    accumulates drift at standstill and at low speed), starting from a constant-velocity
    prediction; a new keyframe after 0.25 m / 0.2 rad of motion or after a failed match;
  * with a fresh IMU yaw: rotation from the IMU (relative to its value at start),
    translation from scan matching (fit_translation); without IMU: full 3-DoF match
    (estimate_delta). Matching code: scan_match.py, copied from the team's odometry_block;
  * a match that is unobservable (e.g. a featureless corridor), has too little overlap or
    disagrees with the prediction by more than max_correction is rejected: the pose
    follows the prediction (IMU yaw + decaying velocity) until matching recovers.
The pose is published at publish_rate_hz, extrapolated from the last scan with the
current velocity (like the participant OdometryNode), so TF never lags a whole scan.
"""

import math

import numpy as np

from .scan_match import Reference, estimate_delta, fit_translation


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """Pose a (x, y, yaw) followed by relative pose b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def relative(a, b):
    """Pose b expressed in the frame of pose a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2]))


def transform_points(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return points @ np.array([[c, s], [-s, c]]) + np.array(pose[:2])


def voxel_downsample(points, size):
    if size <= 0 or len(points) == 0:
        return points
    keys = np.floor(points / size).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(idx)]


class LidarOdometry:
    """Keyframe scan-to-scan odometry of base_link in a fixed odom frame."""

    def __init__(self, key_distance=0.25, key_yaw=0.2, voxel=0.05, max_range=8.0,
                 max_correction=0.25, max_yaw_correction=0.25, velocity_decay=0.5):
        self.key_distance, self.key_yaw = key_distance, key_yaw
        self.voxel, self.max_range = voxel, max_range
        self.max_corr, self.max_yaw_corr = max_correction, max_yaw_correction
        self.decay = velocity_decay
        self.pose = (0.0, 0.0, 0.0)
        self.vel = (0.0, 0.0, 0.0)          # odom frame, per second
        self.t = None
        self.key = None                     # (Reference, key_pose)
        self.imu_offset = None              # odom yaw - imu yaw
        self.stats = dict(scans=0, matched=0, predicted=0, keyframes=0)

    def prepare(self, points_base):
        p = np.asarray(points_base, dtype=float)
        p = p[np.hypot(p[:, 0], p[:, 1]) <= self.max_range] if len(p) else p.reshape(0, 2)
        return voxel_downsample(p, self.voxel)

    def _set_key(self, pts, pose):
        self.key = (Reference(pts), pose)
        self.stats['keyframes'] += 1

    def update(self, t, points_base, imu_yaw=None):
        """Add a scan (points in base_link, time t in s). Returns 'init'|'match'|'predict'."""
        pts = self.prepare(points_base)
        self.stats['scans'] += 1
        if self.t is None:
            self.t = t
            if imu_yaw is not None:
                self.imu_offset = wrap(self.pose[2] - imu_yaw)
            self._set_key(pts, self.pose)
            return 'init'
        dt = t - self.t
        if dt <= 0.0:
            return 'skip'
        pred = (self.pose[0] + self.vel[0] * dt, self.pose[1] + self.vel[1] * dt,
                wrap(self.pose[2] + self.vel[2] * dt))
        if imu_yaw is not None:
            if self.imu_offset is None:
                self.imu_offset = wrap(self.pose[2] - imu_yaw)
            pred = (pred[0], pred[1], wrap(imu_yaw + self.imu_offset))
        ref, key_pose = self.key
        rel_pred = relative(key_pose, pred)
        est = None
        if ref.ok and len(pts) >= 12:
            moved = transform_points(pts, rel_pred)         # current scan in the key frame
            if imu_yaw is not None:
                d = fit_translation(ref, moved)
                if d is not None:
                    est = (d[0], d[1], 0.0)
            else:
                est = estimate_delta(ref, moved)
        if est is not None and (math.hypot(est[0], est[1]) > self.max_corr
                                or abs(est[2]) > self.max_yaw_corr):
            est = None
        if est is not None:
            # p_key = R(est) * (R(pred) p + t_pred) + t_est
            c, s = math.cos(est[2]), math.sin(est[2])
            rel = (c * rel_pred[0] - s * rel_pred[1] + est[0],
                   s * rel_pred[0] + c * rel_pred[1] + est[1], wrap(rel_pred[2] + est[2]))
            new = compose(key_pose, rel)
            self.stats['matched'] += 1
            status = 'match'
        else:
            new = pred
            self.stats['predicted'] += 1
            status = 'predict'
        a = 0.6                                              # velocity smoothing
        v = ((new[0] - self.pose[0]) / dt, (new[1] - self.pose[1]) / dt,
             wrap(new[2] - self.pose[2]) / dt)
        if status == 'match':
            self.vel = tuple(a * v[i] + (1 - a) * self.vel[i] for i in range(3))
        else:
            self.vel = tuple(self.decay * x for x in self.vel)
        self.pose, self.t = new, t
        rel_now = relative(key_pose, new)
        if (status == 'predict' or math.hypot(rel_now[0], rel_now[1]) > self.key_distance
                or abs(rel_now[2]) > self.key_yaw):
            self._set_key(pts, new)
        return status

    def pose_at(self, t):
        """Pose extrapolated to time t (at most 0.3 s ahead of the last scan)."""
        if self.t is None:
            return self.pose
        dt = min(max(t - self.t, 0.0), 0.3)
        return (self.pose[0] + self.vel[0] * dt, self.pose[1] + self.vel[1] * dt,
                wrap(self.pose[2] + self.vel[2] * dt))

    def body_twist(self):
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        return (c * self.vel[0] + s * self.vel[1], -s * self.vel[0] + c * self.vel[1], self.vel[2])


# ----------------------------------------------------------------------------- ROS node


def main(args=None):
    import time

    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, LaserScan
    from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

    from .scan_match import convert_ranges_to_coords

    class LidarOdomNode(Node):

        def __init__(self):
            super().__init__('lidar_odom')
            p = self.declare_parameter
            self.scan_topic = p('scan_topic', '/scan').value
            self.imu_topic = p('imu_topic', '/imu/data').value
            self.odom_topic = p('odom_topic', '/odom').value
            self.odom_frame = p('odom_frame', 'odom').value
            self.base_frame = p('base_frame', 'base_link').value
            self.use_imu = bool(p('use_imu', True).value)
            self.imu_max_age = float(p('imu_max_age', 0.1).value)
            self.publish_tf = bool(p('publish_tf', True).value)
            rate = float(p('publish_rate_hz', 30.0).value)
            self.core = LidarOdometry(
                key_distance=float(p('key_distance', 0.25).value),
                key_yaw=float(p('key_yaw', 0.2).value),
                voxel=float(p('voxel', 0.05).value),
                max_range=float(p('max_range', 8.0).value),
                max_correction=float(p('max_correction', 0.25).value),
                max_yaw_correction=float(p('max_yaw_correction', 0.25).value))
            self.mount = None
            self.imu = []                     # (t, yaw)
            self.cpu = 0.0
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
            self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 20)
            self.create_subscription(LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)
            if self.use_imu:
                self.create_subscription(Imu, self.imu_topic, self.on_imu, 50)
            self.create_timer(1.0 / rate, self.publish)
            self.create_timer(30.0, self.report)
            self.get_logger().info(f'lidar_odom: {self.scan_topic} (+{self.imu_topic if self.use_imu else "no IMU"}) '
                                   f'-> {self.odom_topic}, TF {self.odom_frame}->{self.base_frame}: '
                                   f'{self.publish_tf}')

        @staticmethod
        def stamp_s(st):
            return st.sec + st.nanosec * 1e-9

        def on_imu(self, msg):
            q = msg.orientation
            if msg.orientation_covariance[0] < 0 or (q.x == q.y == q.z == 0.0 and q.w in (0.0, 1.0)
                                                     and msg.orientation_covariance[0] == 0.0):
                return                      # no orientation in this IMU message
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.imu.append((self.stamp_s(msg.header.stamp), yaw))
            if len(self.imu) > 100:
                del self.imu[:50]

        def imu_yaw_at(self, t):
            if not self.imu:
                return None
            ts, yaw = min(self.imu, key=lambda s: abs(s[0] - t))
            return yaw if abs(ts - t) <= self.imu_max_age else None

        def on_scan(self, msg):
            if self.mount is None:
                try:
                    tf = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id, Time())
                except TransformException as e:
                    self.get_logger().warn(f'no TF {self.base_frame} <- {msg.header.frame_id}: {e}',
                                           throttle_duration_sec=5.0)
                    return
                q = tf.transform.rotation
                self.mount = (tf.transform.translation.x, tf.transform.translation.y,
                              math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            t0 = time.process_time()
            pts = convert_ranges_to_coords(np.asarray(msg.ranges, dtype=float), msg.angle_min,
                                           msg.angle_max, msg.angle_increment,
                                           range_min=msg.range_min, range_max=msg.range_max)
            pts = transform_points(pts, self.mount) if len(pts) else pts.reshape(0, 2)
            t = self.stamp_s(msg.header.stamp)
            self.core.update(t, pts, self.imu_yaw_at(t) if self.use_imu else None)
            self.cpu += time.process_time() - t0

        def publish(self):
            if self.core.t is None:
                return
            now = self.get_clock().now()
            x, y, yaw = self.core.pose_at(now.nanoseconds * 1e-9)
            od = Odometry()
            od.header.stamp = now.to_msg()
            od.header.frame_id = self.odom_frame
            od.child_frame_id = self.base_frame
            od.pose.pose.position.x, od.pose.pose.position.y = float(x), float(y)
            od.pose.pose.orientation.z, od.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            od.pose.covariance[0] = od.pose.covariance[7] = 0.01
            od.pose.covariance[35] = 0.02
            vx, vy, wz = self.core.body_twist()
            od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = vx, vy, wz
            self.odom_pub.publish(od)
            if self.tf_pub is not None:
                tfm = TransformStamped()
                tfm.header = od.header
                tfm.child_frame_id = self.base_frame
                tfm.transform.translation.x, tfm.transform.translation.y = float(x), float(y)
                tfm.transform.rotation = od.pose.pose.orientation
                self.tf_pub.sendTransform(tfm)

        def report(self):
            st = self.core.stats
            if st['scans']:
                self.get_logger().info(f'{st}, {1000 * self.cpu / st["scans"]:.1f} ms CPU per scan, '
                                       f'IMU: {"yes" if self.imu else "no"}')

    from .node_runner import run
    run(LidarOdomNode, args)
