"""/odom + TF odom -> base_link for the Gazebo test bench.

source:=lidar (default): the team's remote-stage scan odometry (participant/.../odometry_block +
aruko/course_odometry.py + aruko/scan_motion.imu_course_delta), copied here and re-framed:
IMU yaw increments, scan-to-scan translation with the rotation fixed by the IMU.
source:=ground_truth: /odom/ground_truth of Gazebo re-published in our frames (diagnostics only:
separates navigation problems from odometry problems).

The simulator's body frame is `trunk`; base_link == trunk (identity static TF published by the launch
file), so the trunk pose is the base_link pose.
"""

import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, LaserScan
from tf2_py import TransformException
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from .lidar_odometry import _local_surfaces, convert_ranges_to_coords


def imu_course_delta(previous, current, dt, dyaw):
    """Fit translation after fixing scan rotation from the measured IMU yaw.

    Copied from participant/ros2_ws/src/aruko/aruko/scan_motion.py (unchanged logic).
    """
    if not 0.0 < dt <= 0.25 or abs(dyaw) > 0.04 + 1.6 * dt:
        return None
    tree = cKDTree(previous)
    usable, normals = _local_surfaces(previous, tree)
    c, s = math.cos(dyaw), math.sin(dyaw)
    rotated = current @ np.array([[c, s], [-s, c]])
    translation = np.zeros(2)
    for _ in range(20):
        moved = rotated + translation
        distance, index = tree.query(moved)
        matched = (distance < 0.3) & usable[index]
        if matched.sum() < 12:
            return None
        normal = normals[index[matched]]
        residual = np.sum(normal * (moved[matched] - previous[index[matched]]), axis=1)
        weight = np.sqrt(0.03 / np.maximum(0.03, np.abs(residual)))
        step, _, _, singular = np.linalg.lstsq(
            normal * weight[:, None], -residual * weight, rcond=None)
        if singular[-1] < 0.1 * singular[0]:
            return None
        translation += step
        if np.linalg.norm(step) < 2e-4:
            break
    distance, index = tree.query(rotated + translation)
    if np.mean(distance < 0.15) < 0.5:
        return None
    if np.linalg.norm(translation) > 0.025 + 0.8 * dt:
        return None
    return float(translation[0]), float(translation[1]), dyaw


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SimOdometry(Node):
    def __init__(self):
        super().__init__('sim_odometry')
        p = self.declare_parameter
        self.source = p('source', 'lidar').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        self.body_frame = p('body_frame', 'trunk').value  # frame of the simulator body (scan mount lookup)
        self.publish_rate = float(p('publish_rate', 30.0).value)
        scan_topic = p('scan_topic', '/scan_raw').value
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_pub = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose = None  # x, y, yaw, t_ns of the last update
        self.last_movement = None  # dx, dy, dyaw, dt_ns (odom frame)
        self.twist = (0.0, 0.0, 0.0)
        self.gt_origin = None
        self.orientations = deque(maxlen=200)
        self.last_scan = None
        self.scans = self.matched = 0
        if self.source == 'ground_truth':
            self.create_subscription(Odometry, '/odom/ground_truth', self.on_gt, 50)
        elif self.source == 'lidar':
            self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
            self.create_timer(1.0 / self.publish_rate, self.publish)
            self.create_timer(10.0, self.report)
        else:
            raise ValueError(f'unknown source {self.source}')
        self.get_logger().info(f'source={self.source}, {self.odom_frame} -> {self.base_frame}')

    # ---------------- ground truth ----------------
    def on_gt(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_of(msg.pose.pose.orientation)
        if self.gt_origin is None:
            self.gt_origin = (p.x, p.y, yaw)
        ox, oy, oyaw = self.gt_origin
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        x, y = c * (p.x - ox) - s * (p.y - oy), s * (p.x - ox) + c * (p.y - oy)
        rel = math.remainder(yaw - oyaw, 2 * math.pi)
        # Gazebo p3d twist is in the world frame: rotate it into the body frame.
        v = msg.twist.twist.linear
        cy, sy = math.cos(yaw), math.sin(yaw)
        self.twist = (cy * v.x + sy * v.y, -sy * v.x + cy * v.y, msg.twist.twist.angular.z)
        self.send(msg.header.stamp, x, y, rel)

    # ---------------- lidar (team code) ----------------
    def on_imu(self, msg):
        q = msg.orientation
        values = np.array([q.x, q.y, q.z, q.w])
        if msg.orientation_covariance[0] < 0 or not np.isfinite(values).all():
            return
        norm = np.linalg.norm(values)
        if norm < 1e-6:
            return
        st = msg.header.stamp
        self.orientations.append((st.sec * 1_000_000_000 + st.nanosec, values / norm))

    def on_scan(self, msg):
        st = msg.header.stamp
        t_ns = st.sec * 1_000_000_000 + st.nanosec
        if not self.orientations:
            return
        imu_stamp, q = min(self.orientations, key=lambda item: abs(item[0] - t_ns))
        if abs(imu_stamp - t_ns) > 100_000_000:
            return
        rotation = Rotation.from_quat(q).as_matrix()
        imu_yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        try:
            mount = self.tf_buffer.lookup_transform(self.body_frame, msg.header.frame_id, Time()).transform
        except TransformException:
            return
        mq = mount.rotation
        mount_rotation = Rotation.from_quat([mq.x, mq.y, mq.z, mq.w]).as_matrix()
        points = convert_ranges_to_coords(msg.ranges, msg.angle_min, msg.angle_max, msg.angle_increment,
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
        self.scans += 1
        previous = self.last_scan
        if previous is not None and t_ns <= previous[1]:
            return
        self.last_scan = points, t_ns, imu_yaw
        if self.pose is None or previous is None:
            self.pose = (0.0, 0.0, 0.0, t_ns)
            return
        x, y, yaw, _ = self.pose
        dt_ns = t_ns - previous[1]
        dyaw = math.remainder(imu_yaw - previous[2], 2 * math.pi)
        delta = imu_course_delta(previous[0], points, dt_ns * 1e-9, dyaw)
        move_x = move_y = 0.0
        if delta is not None:
            self.matched += 1
            dx, dy, _ = delta
            c, s = math.cos(yaw), math.sin(yaw)
            move_x, move_y = c * dx - s * dy, s * dx + c * dy
        self.pose = (x + move_x, y + move_y, yaw + dyaw, t_ns)
        self.last_movement = (move_x, move_y, dyaw, dt_ns)

    def publish(self):
        if self.pose is None:
            return
        now = self.get_clock().now()
        x, y, yaw, t_scan = self.pose
        twist = (0.0, 0.0, 0.0)
        if self.last_movement is not None:
            dx, dy, dyaw, dt_ns = self.last_movement
            alpha = max(0.0, min(1.0, (now.nanoseconds - t_scan) / dt_ns))
            x, y, yaw = x + alpha * dx, y + alpha * dy, yaw + alpha * dyaw
            if now.nanoseconds - t_scan < 350_000_000:
                dt = dt_ns * 1e-9
                c, s = math.cos(yaw), math.sin(yaw)
                twist = ((c * dx + s * dy) / dt, (-s * dx + c * dy) / dt, dyaw / dt)
        self.twist = twist
        self.send(now.to_msg(), x, y, yaw)

    def report(self):
        if self.scans:
            self.get_logger().info(f'scans {self.scans}, translation matched {self.matched} '
                                   f'({100.0 * self.matched / self.scans:.0f} %)')

    # ---------------- output ----------------
    def send(self, stamp, x, y, yaw):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = map(float, self.twist)
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = float(x)
        tf.transform.translation.y = float(y)
        tf.transform.rotation = odom.pose.pose.orientation
        self.odom_pub.publish(odom)
        self.tf_pub.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = SimOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
