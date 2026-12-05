"""Synthetic RealSense depth for the fake simulator (tests only).

Publishes /camera/depth/image_rect_raw (16UC1, mm) and /camera/depth/camera_info like
realsense2_camera with camera_name "camera" (go1_bringup/sensors.launch.py), plus the static
TFs base_link -> camera_link (pose + pitch) -> camera_depth_optical_frame, so go1_nav
depth_obstacles runs on it unchanged. Geometry from the world file: floor, walls and tall
obstacles (infinitely high), LOW obstacles with their real height (front face and top),
which the simulated 2D lidar does not see. Pinhole, no distortion; depth noise grows with
distance, 1 % dropout, nothing closer than 0.2 m or beyond 6 m (0 = invalid).
Rendered on a coarse grid (render_stride) and up-sampled, to stay cheap.
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

from .world import World

OPT_TO_LINK = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)   # rpy(-90, 0, -90 deg)


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def quat_from_matrix(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


class DepthRenderer:
    """Depth (m) of the world seen from a camera on the robot; pure numpy."""

    def __init__(self, world, width=424, height=240, hfov_deg=87.0, vfov_deg=58.0,
                 cam_xyz=(0.28, 0.0, 0.05), pitch_deg=0.0, body_height=0.30, stride=4):
        self.world = world
        self.w, self.h, self.stride = width, height, stride
        self.fx = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
        self.fy = (height / 2) / math.tan(math.radians(vfov_deg) / 2)
        self.cx, self.cy = width / 2, height / 2
        self.cam = np.array(cam_xyz, dtype=float)
        self.body_height = body_height
        self.R = rot_y(math.radians(pitch_deg)) @ OPT_TO_LINK        # optical -> base_link
        rows = np.arange(stride // 2, height, stride)
        cols = np.arange(stride // 2, width, stride)
        vv, uu = np.meshgrid(rows, cols, indexing='ij')
        rays = np.stack(((uu - self.cx) / self.fx, (vv - self.cy) / self.fy,
                         np.ones_like(uu, float)), -1).reshape(-1, 3)
        self.rays = rays @ self.R.T                                   # base_link, z_opt = 1
        self.shape = vv.shape

    def render(self, x, y, yaw, rng=None):
        c, s = math.cos(yaw), math.sin(yaw)
        ox = x + c * self.cam[0] - s * self.cam[1]
        oy = y + s * self.cam[0] + c * self.cam[1]
        oz = self.body_height + self.cam[2]                           # camera above the floor
        rx = c * self.rays[:, 0] - s * self.rays[:, 1]
        ry = s * self.rays[:, 0] + c * self.rays[:, 1]
        rz = self.rays[:, 2]
        hor = np.hypot(rx, ry)
        az = np.arctan2(ry, rx)
        slope = rz / np.maximum(hor, 1e-9)
        d_tall = self.world.raycast(ox, oy, az, 12.0)
        d_low, h_low = self.world.raycast_low(ox, oy, az)
        with np.errstate(divide='ignore', invalid='ignore'):
            d_floor = np.where(slope < -1e-9, oz / -slope, np.inf)
            z_low = oz + slope * d_low
            d_top = np.where(slope < -1e-9, (oz - h_low) / -slope, np.inf)
        far = np.minimum(d_tall, d_floor)
        front = np.isfinite(d_low) & (d_low < far) & (z_low <= h_low) & (z_low >= 0)
        top = np.isfinite(d_low) & ~front & (d_top > d_low) & (d_top < d_low + 0.3) & (d_top < far)
        d_h = np.where(front, d_low, np.where(top, d_top, far))
        depth = d_h / np.maximum(hor, 1e-9)                           # along the optical axis
        if rng is not None:
            depth = depth + rng.normal(0, 1, depth.shape) * (0.002 + 0.002 * depth ** 2)
            depth[rng.random(depth.shape) < 0.01] = 0.0
        depth[~np.isfinite(depth) | (depth < 0.2) | (depth > 6.0)] = 0.0
        img = depth.reshape(self.shape)
        img = np.repeat(np.repeat(img, self.stride, 0), self.stride, 1)[:self.h, :self.w]
        return img


class FakeDepth(Node):

    def __init__(self):
        super().__init__('fake_depth')
        p = self.declare_parameter
        seed = int(p('seed', 0).value)
        world = World.from_file(p('world', '').value, p('layout', 'training').value, seed)
        self.pitch = float(p('pitch_deg', 0.0).value)
        self.cam = [float(v) for v in p('camera_xyz', [0.28, 0.0, 0.05]).value]
        self.r = DepthRenderer(world, int(p('width', 424).value), int(p('height', 240).value),
                               float(p('hfov_deg', 87.0).value), float(p('vfov_deg', 58.0).value),
                               self.cam, self.pitch, float(p('body_height', 0.30).value),
                               int(p('render_stride', 4).value))
        self.rng = np.random.default_rng(seed + 555)
        self.pub = self.create_publisher(Image, '/camera/depth/image_rect_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/depth/camera_info',
                                              qos_profile_sensor_data)
        self.pose = None
        self.create_subscription(Odometry, 'sim/ground_truth', self.on_gt, 10)
        self.create_timer(1.0 / float(p('rate_hz', 6.0).value), self.tick)
        self.static = StaticTransformBroadcaster(self)
        self.static.sendTransform([
            self.tf('base_link', 'camera_link', self.cam, rot_y(math.radians(self.pitch))),
            self.tf('camera_link', 'camera_depth_optical_frame', [0.0, 0.0, 0.0], OPT_TO_LINK)])
        low = [o for o in world.obstacles() if World.is_low(o)]
        self.get_logger().info(f'fake_depth: {self.r.w}x{self.r.h}, pitch {self.pitch} deg, '
                               f'{len(low)} low obstacles')

    def tf(self, parent, child, xyz, R):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
            [float(v) for v in xyz]
        q = quat_from_matrix(R)
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
         t.transform.rotation.w) = q
        return t

    def on_gt(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     2 * math.atan2(q.z, q.w), msg.header.stamp)

    def tick(self):
        if self.pose is None:
            return
        x, y, yaw, stamp = self.pose
        depth = self.r.render(x, y, yaw, self.rng)
        img = Image()
        img.header.stamp = stamp
        img.header.frame_id = 'camera_depth_optical_frame'
        img.height, img.width = depth.shape
        img.encoding = '16UC1'
        img.is_bigendian = 0
        img.step = img.width * 2
        img.data = np.round(depth * 1000.0).astype('<u2').tobytes()
        info = CameraInfo()
        info.header = img.header
        info.height, info.width = img.height, img.width
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [self.r.fx, 0.0, self.r.cx, 0.0, self.r.fy, self.r.cy, 0.0, 0.0, 1.0]
        info.p = [self.r.fx, 0.0, self.r.cx, 0.0, 0.0, self.r.fy, self.r.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self.info_pub.publish(info)
        self.pub.publish(img)


def main(args=None):
    rclpy.init(args=args)
    node = FakeDepth()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
