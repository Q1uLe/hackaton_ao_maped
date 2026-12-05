"""Synthetic camera frames for the fake simulator (tests only).

Publishes CompressedImage (JPEG) for camera_left, camera_right and the RealSense
(`camera`) with the ArUco markers of the world file rendered by a pinhole model when
they are in view and not hidden by walls/obstacles (2D ray cast to the marker centre).
Enough to run go1_aruco + go1_mission end to end; not photo-realistic (no lens
distortion, no motion blur, flat grey walls with noise).
"""

import math

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from .world import World

# name -> (topic, x, y, z (above base_link), yaw, width, height, hfov_deg)
DEFAULT_CAMERAS = {
    'camera_left': ('/camera_left/image_raw/compressed', 0.05, 0.09, 0.0, math.pi / 2,
                    464, 400, 100.0),
    'camera_right': ('/camera_right/image_raw/compressed', 0.05, -0.09, 0.0, -math.pi / 2,
                     464, 400, 100.0),
    'camera': ('/camera/color/image_raw/compressed', 0.28, 0.0, 0.05, 0.0, 640, 480, 69.0),
}


def marker_texture(marker_id, px=160):
    """DICT_4X4_50 marker: 6x6 black cells + one white cell margin (8 cells total)."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    cell = px // 8
    if hasattr(cv2.aruco, 'generateImageMarker'):
        m = cv2.aruco.generateImageMarker(d, marker_id, cell * 6)
    else:
        m = cv2.aruco.drawMarker(d, marker_id, cell * 6)
    return cv2.copyMakeBorder(m, cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255)


class FakeCameras(Node):

    def __init__(self):
        super().__init__('fake_cameras')
        p = self.declare_parameter
        world_file = p('world', '').value
        seed = int(p('seed', 0).value)
        self.world = World.from_file(world_file, p('layout', 'training').value, seed)
        self.rate = float(p('rate_hz', 5.0).value)
        self.body_height = float(p('body_height', 0.30).value)   # base_link above the floor
        self.jpeg_q = int(p('jpeg_quality', 75).value)
        self.marker_size = float(p('marker_size', 0.0).value)    # 0 = per marker from world
        self.rng = np.random.default_rng(seed + 77)
        self.markers = [dict(m) for m in self.world.markers]
        for m in self.markers:
            m['tex'] = marker_texture(int(m['id']))
        self.cams = {}
        for name, spec in DEFAULT_CAMERAS.items():
            topic, x, y, z, yaw, w, h, hfov = spec
            f = (w / 2) / math.tan(math.radians(hfov) / 2)
            bg = np.full((h, w), 140, np.float32)
            bg += cv2.resize(self.rng.normal(0, 1, (h // 8, w // 8)).astype(np.float32),
                             (w, h), interpolation=cv2.INTER_CUBIC) * 10
            self.cams[name] = dict(pub=self.create_publisher(CompressedImage, topic,
                                                             qos_profile_sensor_data),
                                   x=x, y=y, z=z, yaw=yaw, w=w, h=h, f=f, bg=bg)
        self.pose = None
        self.create_subscription(Odometry, 'sim/ground_truth', self.on_gt, 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.visible_count = {}
        self.get_logger().info(f'fake_cameras: {len(self.markers)} markers, '
                               f'{list(self.cams)} at {self.rate} Hz')

    def on_gt(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     2 * math.atan2(q.z, q.w), msg.header.stamp)

    def render(self, cam, rx, ry, ryaw):
        c, s = math.cos(ryaw), math.sin(ryaw)
        cx = rx + cam['x'] * c - cam['y'] * s
        cy = ry + cam['x'] * s + cam['y'] * c
        cz = self.body_height + cam['z']
        cyaw = ryaw + cam['yaw']
        fwd = np.array([math.cos(cyaw), math.sin(cyaw), 0.0])
        right = np.array([math.sin(cyaw), -math.cos(cyaw), 0.0])
        down = np.array([0.0, 0.0, -1.0])
        img = cam['bg'] + self.rng.normal(0, 3, cam['bg'].shape).astype(np.float32)
        shown = []
        for m in self.markers:
            mc = np.array([m['x'], m['y'], m['z']])
            rel = mc - np.array([cx, cy, cz])
            depth = rel @ fwd
            if depth < 0.15 or depth > 4.0:
                continue
            n = np.array([math.cos(m['yaw']), math.sin(m['yaw']), 0.0])
            if rel @ n >= 0:          # we see the back of the marker
                continue
            dist2d = math.hypot(rel[0], rel[1])
            ray = self.world.raycast(cx, cy, np.array([math.atan2(rel[1], rel[0])]), 12.0)[0]
            if ray < dist2d - 0.05:   # hidden by a wall or an obstacle
                continue
            half = (self.marker_size or m.get('size', 0.25)) / 2
            mright = np.cross(-n, np.array([0.0, 0.0, 1.0]))
            up = np.array([0.0, 0.0, 1.0])
            corners3 = [mc - mright * half + up * half, mc + mright * half + up * half,
                        mc + mright * half - up * half, mc - mright * half - up * half]
            pts = []
            for p3 in corners3:
                r = p3 - np.array([cx, cy, cz])
                d = r @ fwd
                if d < 0.05:
                    break
                pts.append([cam['w'] / 2 + cam['f'] * (r @ right) / d,
                            cam['h'] / 2 + cam['f'] * (r @ down) / d])
            if len(pts) < 4:
                continue
            pts = np.float32(pts)
            if (pts[:, 0].max() < 0 or pts[:, 0].min() > cam['w']
                    or pts[:, 1].max() < 0 or pts[:, 1].min() > cam['h']):
                continue
            tex = m['tex']
            src = np.float32([[0, 0], [tex.shape[1], 0], [tex.shape[1], tex.shape[0]],
                              [0, tex.shape[0]]])
            H = cv2.getPerspectiveTransform(src, pts)
            warped = cv2.warpPerspective(tex.astype(np.float32), H, (cam['w'], cam['h']),
                                         flags=cv2.INTER_LINEAR, borderValue=-1)
            mask = cv2.warpPerspective(np.ones(tex.shape, np.float32), H,
                                       (cam['w'], cam['h']), flags=cv2.INTER_LINEAR)
            img = img * (1 - mask) + np.maximum(warped, 0) * mask
            shown.append(int(m['id']))
        return np.clip(img, 0, 255).astype(np.uint8), shown

    def tick(self):
        if self.pose is None:
            return
        rx, ry, ryaw, stamp = self.pose
        for name, cam in self.cams.items():
            img, shown = self.render(cam, rx, ry, ryaw)
            for i in shown:
                self.visible_count[i] = self.visible_count.get(i, 0) + 1
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_q])
            if not ok:
                continue
            msg = CompressedImage()
            msg.header.stamp = stamp
            msg.header.frame_id = name
            msg.format = 'jpeg'
            msg.data = buf.tobytes()
            cam['pub'].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeCameras()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(f'frames with marker visible: {node.visible_count}')
        node.destroy_node()
        rclpy.try_shutdown()
