"""Camera streams for the contract, rate limited (sim time).

The simulator's gazebo_ros_camera already publishes JPEG on /camera_left/image_raw/compressed and
/camera_right/image_raw/compressed (image_transport, lazily, at the camera rate): exactly the contract
topics, so the side cameras need nothing. Only the front RGB-D camera needs a rename:
  /camera/image_raw/compressed -> /camera/color/image_raw/compressed  (default: relay, no re-encoding)
An input ending in /compressed is relayed (CompressedImage); any other input is a raw sensor_msgs/Image
that is JPEG-encoded here (rgb8/bgr8/mono8, numpy + cv2, no cv_bridge).
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class ImageCompressor(Node):
    def __init__(self):
        super().__init__('image_compressor')
        p = self.declare_parameter
        inputs = p('inputs', ['/camera/image_raw/compressed']).value
        outputs = p('outputs', ['/camera/color/image_raw/compressed']).value
        frames = p('frame_ids', ['camera_color_optical_frame']).value
        self.period_ns = int(1e9 / float(p('max_rate_hz', 5.0).value))
        self.quality = int(p('jpeg_quality', 80).value)
        if not (len(inputs) == len(outputs) == len(frames)):
            raise ValueError('inputs, outputs and frame_ids must have the same length')
        out_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.streams = []
        for src, dst, frame in zip(inputs, outputs, frames):
            st = {'pub': self.create_publisher(CompressedImage, dst, out_qos), 'frame': frame, 'last': None,
                  'n_in': 0, 'n_out': 0, 'name': src}
            if src.endswith('/compressed'):
                self.create_subscription(CompressedImage, src, lambda m, s=st: self.on_compressed(s, m),
                                         qos_profile_sensor_data)
            else:
                self.create_subscription(Image, src, lambda m, s=st: self.on_image(s, m), qos_profile_sensor_data)
            self.streams.append(st)
        self.create_timer(30.0, self.report)

    def _due(self, st, msg):
        st['n_in'] += 1
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if st['last'] is not None and 0 <= stamp_ns - st['last'] < self.period_ns:
            return False
        st['last'] = stamp_ns
        return True

    def on_compressed(self, st, msg):
        if not self._due(st, msg):
            return
        msg.header.frame_id = st['frame']
        st['pub'].publish(msg)
        st['n_out'] += 1

    def on_image(self, st, msg):
        if not self._due(st, msg):
            return
        channels = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(msg.encoding)
        if channels is None:
            self.get_logger().warn(f'{st["name"]}: unsupported encoding {msg.encoding}', throttle_duration_sec=10.0)
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * channels]
        img = img.reshape(msg.height, msg.width, channels) if channels == 3 else img.reshape(msg.height, msg.width)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        out = CompressedImage()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = st['frame']
        out.format = 'jpeg'
        out.data = buf.tobytes()
        st['pub'].publish(out)
        st['n_out'] += 1

    def report(self):
        self.get_logger().info(', '.join(f'{s["name"]}: in {s["n_in"]} out {s["n_out"]}' for s in self.streams))


def main(args=None):
    rclpy.init(args=args)
    node = ImageCompressor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
