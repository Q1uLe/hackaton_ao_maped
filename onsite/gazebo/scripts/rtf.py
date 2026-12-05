"""Measure the real-time factor from /clock and the rate of a few topics (sim-time Hz and wall Hz)."""
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
rclpy.init()
n = rclpy.create_node('onsite_gazebo_rtf')
clk, counts = [], {}
n.create_subscription(Clock, '/clock', lambda m: clk.append((time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9)),
                      qos_profile_sensor_data)
for topic, typ in (('/scan_raw', LaserScan), ('/camera_left/image_raw', Image),
                   ('/camera_right/image_raw', Image), ('/camera/image_raw', Image)):
    counts[topic] = 0
    n.create_subscription(typ, topic, lambda m, t=topic: counts.__setitem__(t, counts[t] + 1), qos_profile_sensor_data)
t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.1)
wall = clk[-1][0] - clk[0][0]
sim = clk[-1][1] - clk[0][1]
print(f'RTF {sim / wall:.3f} (sim {sim:.1f} s in wall {wall:.1f} s)')
for t, c in counts.items():
    print(f'{t}: {c} msgs, {c / sim:.1f} Hz sim, {c / wall:.1f} Hz wall')
