"""Save one JPEG from each contract camera topic to a directory (debug)."""
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

out = sys.argv[1] if len(sys.argv) > 1 else '/runs/frames'
topics = ['/camera_left/image_raw/compressed', '/camera_right/image_raw/compressed',
          '/camera/color/image_raw/compressed']
rclpy.init()
n = rclpy.create_node('grab_frames')
got = {}
for t in topics:
    n.create_subscription(CompressedImage, t, lambda m, t=t: got.setdefault(t, m), qos_profile_sensor_data)
for _ in range(300):
    rclpy.spin_once(n, timeout_sec=0.1)
    if len(got) == len(topics):
        break
for t, m in got.items():
    name = f'{out}/{t.strip("/").split("/")[0]}.jpg'
    open(name, 'wb').write(bytes(m.data))
    print(name, len(m.data))
