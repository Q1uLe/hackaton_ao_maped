"""Scripted "operator" for the mapping run: drives /cmd_vel through waypoints using the simulator's
ground truth (/odom/ground_truth, world frame = map frame of a map started at the spawn pose).

It replaces the human with a teleop on the training run; mapping itself only sees our odometry and scan.
Waypoints: flat list [x1, y1, x2, y2, ...]. Exits after the last waypoint (or on timeout) with zero speed.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class ScriptedDriver(Node):
    def __init__(self):
        super().__init__('scripted_driver')
        p = self.declare_parameter
        flat = list(p('waypoints', [0.0, 0.0]).value)
        self.points = [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]
        self.v = float(p('linear_speed', 0.25).value)
        self.w = float(p('angular_speed', 0.5).value)
        self.min_v = float(p('min_linear', 0.12).value)
        self.turn_in_place = float(p('turn_in_place_rad', 0.5).value)
        self.tol = float(p('tolerance', 0.2).value)
        self.timeout = float(p('timeout_s', 1500.0).value)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom/ground_truth', self.on_gt, 10)
        self.pose = None
        self.index = 0
        self.start = None
        self.done = False
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'{len(self.points)} waypoints')

    def on_gt(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def tick(self):
        if self.done or self.pose is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None:
            self.start = now
        cmd = Twist()
        if self.index >= len(self.points) or now - self.start > self.timeout:
            self.done = True
            self.pub.publish(cmd)
            self.get_logger().info(f'finished: waypoint {self.index}/{len(self.points)}, {now - self.start:.0f} s sim')
            return
        x, y, yaw = self.pose
        tx, ty = self.points[self.index]
        dist = math.hypot(tx - x, ty - y)
        if dist < self.tol:
            self.get_logger().info(f'waypoint {self.index} ({tx:.1f}, {ty:.1f}) reached')
            self.index += 1
            return
        err = math.remainder(math.atan2(ty - y, tx - x) - yaw, 2 * math.pi)
        cmd.angular.z = max(-self.w, min(self.w, 1.5 * err))
        if abs(err) < self.turn_in_place:
            cmd.linear.x = max(self.min_v, min(self.v, 0.8 * dist)) * (1.0 - abs(err) / self.turn_in_place * 0.5)
        elif abs(cmd.angular.z) < 0.3:
            cmd.angular.z = math.copysign(0.3, err)
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ScriptedDriver()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
        for _ in range(5):
            node.pub.publish(Twist())
    except KeyboardInterrupt:
        node.pub.publish(Twist())
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
