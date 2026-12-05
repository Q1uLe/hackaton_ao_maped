#!/usr/bin/env python3
"""Minimal viewer of a CompressedImage topic (needs a display + cv2): for the judges' stand.
  ros2 run go1_side_camera view_stream.py /camera_left/image_raw/compressed
Press q / Esc to quit. Alternative without this script: rqt_image_view (needs compressed_image_transport)."""
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class Viewer(Node):
    def __init__(self, topic):
        super().__init__('view_stream')
        self.n = 0
        self.create_subscription(CompressedImage, topic, self.cb, qos_profile_sensor_data)

    def cb(self, m):
        img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        self.n += 1
        cv2.putText(img, f'{m.header.frame_id} #{self.n}', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.imshow(m.header.frame_id or 'camera', img)
        if cv2.waitKey(1) in (27, ord('q')):
            raise KeyboardInterrupt


def main():
    rclpy.init()
    node = Viewer(sys.argv[1] if len(sys.argv) > 1 else '/camera_left/image_raw/compressed')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
