"""Publish self-masked odometry scans and IMU-leveled mapping scans."""

from collections import Counter, deque
from copy import deepcopy
import math

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from .scan_preparation import project_scan


class ScanFilter(Node):
    """Keep the odometry input independent of the new mapping preparation."""

    def __init__(self):
        super().__init__('course_scan_filter')
        self.min_height = self.declare_parameter('min_height', -.18).value
        self.max_imu_gap = self.declare_parameter('max_imu_gap', .10).value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.broadcaster = TransformBroadcaster(self)
        self.publisher = self.create_publisher(LaserScan, '/course/scan', qos_profile_sensor_data)
        self.mapping_publisher = self.create_publisher(
            LaserScan, '/course/scan_level', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            LaserScan, '/scan', self.filter_scan, qos_profile_sensor_data)
        self.imu_subscription = self.create_subscription(
            Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.orientations = deque(maxlen=1000)
        self.pending = deque()
        self.counts = Counter()
        self.log_timer = self.create_timer(5., self.report)
        self.get_logger().info(
            f'Scan preparation: mapping=/course/scan_level, '
            f'min_height={self.min_height:.3f} m relative to trunk; rejected rays stay NaN')

    def report(self):
        """Keep cumulative preparation and rejection statistics in ROS logs."""
        self.get_logger().info(f'Scan preparation counters: {dict(self.counts)}')

    def mount(self, frame, stamp):
        """Resolve the stamped sensor mount in trunk coordinates."""
        return self.tf.lookup_transform('trunk', frame, Time.from_msg(stamp)).transform

    def on_imu(self, msg):
        """Buffer world-to-trunk orientations, accounting for the IMU mount."""
        q = msg.orientation
        values = np.array([q.x, q.y, q.z, q.w])
        if msg.orientation_covariance[0] < 0 or not np.isfinite(values).all():
            self.counts['invalid_imu'] += 1
            return
        if np.linalg.norm(values) < 1e-6:
            self.counts['invalid_imu'] += 1
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.orientations and stamp <= self.orientations[-1][0]:
            self.counts['unordered_imu'] += 1
            return
        try:
            mount = self.mount(msg.header.frame_id, msg.header.stamp)
        except TransformException:
            self.counts['imu_tf_missing'] += 1
            return
        mq = mount.rotation
        world_trunk = (Rotation.from_quat(values)
                       * Rotation.from_quat([mq.x, mq.y, mq.z, mq.w]).inv())
        self.orientations.append((stamp, world_trunk.as_quat()))
        self.process_pending()

    def filter_scan(self, scan):
        """Preserve the existing self-masked scan used by odometry."""
        self.counts['received'] += 1
        if len(self.pending) >= 10:
            self.pending.popleft()
            self.counts['queue_overflow'] += 1
        self.pending.append(scan)
        try:
            mount = self.mount(scan.header.frame_id, scan.header.stamp)
        except TransformException:
            self.counts['raw_tf_missing'] += 1
            self.process_pending()
            return
        raw = deepcopy(scan)
        p, q = mount.translation, mount.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        for i, distance in enumerate(raw.ranges):
            if not raw.range_min <= distance <= raw.range_max:
                continue
            angle = yaw + raw.angle_min + i * raw.angle_increment
            x = p.x + distance * math.cos(angle)
            y = p.y + distance * math.sin(angle)
            if abs(x) <= .40 and abs(y) <= .29:
                raw.ranges[i] = math.nan
        self.publisher.publish(raw)
        self.counts['raw_published'] += 1
        self.process_pending()

    def process_pending(self):
        """Interpolate orientation at the scan stamp before projecting points."""
        while self.pending and len(self.orientations) >= 2:
            scan = self.pending[0]
            stamp = Time.from_msg(scan.header.stamp).nanoseconds
            if stamp > self.orientations[-1][0]:
                return
            self.pending.popleft()
            times = np.array([item[0] for item in self.orientations], dtype=np.int64)
            right = int(np.searchsorted(times, stamp, side='right'))
            if right == 0:
                self.counts['imu_too_old'] += 1
                continue
            right = min(right, len(times)-1)
            left = right-1
            if max(abs(stamp-times[left]), abs(times[right]-stamp)) > self.max_imu_gap*1e9:
                self.counts['imu_gap'] += 1
                continue
            seconds = (times[[left, right]]-times[left]) * 1e-9
            orientation = Slerp(seconds, Rotation.from_quat([
                self.orientations[left][1], self.orientations[right][1]]))(
                    [(stamp-times[left])*1e-9])[0]
            rotation = orientation.as_matrix()
            yaw = math.atan2(rotation[1, 0], rotation[0, 0])
            level = Rotation.from_euler('z', -yaw).as_matrix() @ rotation
            try:
                mount = self.mount(scan.header.frame_id, scan.header.stamp)
            except TransformException:
                self.counts['mapping_tf_missing'] += 1
                continue
            q, p = mount.rotation, mount.translation
            mount_rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            if not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0:
                self.counts['invalid_scan'] += 1
                continue
            ranges, increment, origin, counts = project_scan(
                scan.ranges, scan.angle_min, scan.angle_increment,
                scan.range_min, scan.range_max, mount_rotation,
                np.array([p.x, p.y, p.z]), level, self.min_height)
            result = LaserScan()
            result.header = deepcopy(scan.header)
            result.header.frame_id = 'course_scan_level'
            result.angle_min = -math.pi
            result.angle_max = -math.pi + (len(ranges)-1)*increment
            result.angle_increment = increment
            result.scan_time = scan.scan_time
            result.range_min = scan.range_min
            result.range_max = scan.range_max
            result.ranges = ranges.astype(np.float32).tolist()
            transform = TransformStamped()
            transform.header.stamp = scan.header.stamp
            transform.header.frame_id = 'trunk'
            transform.child_frame_id = result.header.frame_id
            transform.transform.translation.x = float(origin[0])
            transform.transform.translation.y = float(origin[1])
            transform.transform.translation.z = float(origin[2])
            transform.transform.rotation.w = 1.
            self.broadcaster.sendTransform(transform)
            self.mapping_publisher.publish(result)
            self.counts['mapping_published'] += 1
            self.counts.update(counts)


def main(args=None):
    """Run the T5 scan preparation node."""
    rclpy.init(args=args)
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
