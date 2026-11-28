"""Adapt the shared scan odometry to the Course start and Nav2 velocity feedback."""

import math
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from odometry_block.lidar_odometry import convert_ranges_to_coords
from odometry_block.odometry import OdometryNode
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_py import TransformException

from .scan_motion import imu_course_delta


class CourseOdometry(OdometryNode):
    """Express the lidar trajectory in the initial trunk frame."""

    def __init__(self):
        super().__init__()
        self.destroy_subscription(self.lidar_listener)
        self.lidar_listener = self.create_subscription(
            LaserScan, '/scan', self.lidar_callback, qos_profile_sensor_data)

    def imu_callback(self, msg):
        """Retain stamped, normalized orientations for matching lidar scans."""
        q = msg.orientation
        values = np.array([q.x, q.y, q.z, q.w])
        if msg.orientation_covariance[0] < 0 or not np.isfinite(values).all():
            return
        norm = np.linalg.norm(values)
        if norm < 1e-6:
            return
        if not hasattr(self, 'orientations'):
            self.orientations = deque(maxlen=200)
        stamp = msg.header.stamp
        self.orientations.append((stamp.sec * 1_000_000_000 + stamp.nanosec, values / norm))

    def lidar_callback(self, msg):
        """Level scans with IMU and constrain their rotation during matching."""
        stamp = msg.header.stamp
        t_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        orientations = getattr(self, 'orientations', ())
        if not orientations:
            return
        imu_stamp, q = min(orientations, key=lambda item: abs(item[0] - t_ns))
        if abs(imu_stamp - t_ns) > 100_000_000:
            return
        xq, yq, zq, wq = q
        rotation = np.array([
            [1-2*(yq*yq+zq*zq), 2*(xq*yq-zq*wq), 2*(xq*zq+yq*wq)],
            [2*(xq*yq+zq*wq), 1-2*(xq*xq+zq*zq), 2*(yq*zq-xq*wq)],
            [2*(xq*zq-yq*wq), 2*(yq*zq+xq*wq), 1-2*(xq*xq+yq*yq)]])
        imu_yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        try:
            mount = self.tf_buffer.lookup_transform(
                'trunk', msg.header.frame_id, Time()).transform
        except TransformException:
            return
        mq = mount.rotation
        mount_rotation = Rotation.from_quat([mq.x, mq.y, mq.z, mq.w]).as_matrix()
        points = convert_ranges_to_coords(
            msg.ranges, msg.angle_min, msg.angle_max, msg.angle_increment,
            range_min=msg.range_min, range_max=msg.range_max)
        body = np.column_stack((points, np.zeros(len(points)))) @ mount_rotation.T
        body += [mount.translation.x, mount.translation.y, mount.translation.z]
        external = (np.abs(body[:, 0]) > 0.40) | (np.abs(body[:, 1]) > 0.29)
        c, s = math.cos(imu_yaw), math.sin(imu_yaw)
        level = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) @ rotation
        leveled = body @ level.T
        points = leveled[external & (leveled[:, 2] > -0.18), :2]
        if len(points) < 12:
            return
        previous = self.last_scan
        if previous is not None and t_ns <= previous[1]:
            return
        x, y, yaw, _ = self.curr_pose
        self.last_scan = points, t_ns, imu_yaw
        self.curr_pose = x, y, yaw, t_ns
        self.last_movement = None
        if previous is None or self.scan_frame != msg.header.frame_id:
            self.scan_frame = msg.header.frame_id
            return
        dt_ns = t_ns - previous[1]
        dyaw = math.remainder(imu_yaw - previous[2], 2 * math.pi)
        delta = imu_course_delta(previous[0], points, dt_ns * 1e-9, dyaw)
        move_x = move_y = 0.0
        if delta is not None:
            dx, dy, _ = delta
            c, s = math.cos(yaw), math.sin(yaw)
            move_x, move_y = c * dx - s * dy, s * dx + c * dy
        self.curr_pose = x + move_x, y + move_y, yaw + dyaw, t_ns
        self.last_movement = move_x, move_y, dyaw, dt_ns

    def publish_pose(self):
        """Publish the trunk pose and body-frame velocity with matching TF."""
        if self.scan_frame is None:
            return
        now = self.get_clock().now()
        x, y, yaw = self.estimate_pose_at(now.nanoseconds)
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'trunk'
        pose = odom.pose.pose
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.orientation.z = math.sin(yaw / 2.0)
        pose.orientation.w = math.cos(yaw / 2.0)

        if self.last_movement and now.nanoseconds - self.curr_pose[3] < 350_000_000:
            dx, dy, dyaw, elapsed_ns = self.last_movement
            dt = elapsed_ns * 1e-9
            relative_yaw = yaw
            cr, sr = math.cos(relative_yaw), math.sin(relative_yaw)
            wz = dyaw / dt
            twist = odom.twist.twist
            twist.linear.x = (cr * dx + sr * dy) / dt
            twist.linear.y = (-sr * dx + cr * dy) / dt
            twist.angular.z = wz

        transform = TransformStamped(header=odom.header, child_frame_id='trunk')
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.rotation = pose.orientation
        self.odom_publisher.publish(odom)
        self.tf_publisher.sendTransform(transform)


def main(args=None):
    """Run the T5 odometry adapter."""
    rclpy.init(args=args)
    node = CourseOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
