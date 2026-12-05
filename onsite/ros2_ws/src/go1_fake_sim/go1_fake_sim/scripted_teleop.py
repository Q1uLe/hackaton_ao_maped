"""Scripted "operator" for the mapping rehearsal (tests only).

Drives the simulated robot along `mapping_route` of the world file like a person with
a joystick: turn in place towards the next point, then walk at a constant speed with
small steering corrections, short pauses at corners. Uses the ground-truth pose (the
operator sees the robot). Exits when the route is done.
"""

import json
import math

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class ScriptedTeleop(Node):

    def __init__(self):
        super().__init__('scripted_teleop')
        world = self.declare_parameter('world', '').value
        self.speed = float(self.declare_parameter('speed', 0.25).value)
        self.turn = float(self.declare_parameter('turn_speed', 0.45).value)
        self.pause = float(self.declare_parameter('corner_pause', 1.0).value)
        with open(world) as f:
            self.route = [tuple(p) for p in yaml.safe_load(f)['mapping_route']]
        self.pose = None
        self.i = 0
        self.mode = 'turn'
        self.pause_until = None
        self.done = False
        # landmarks: (ground truth pose, SLAM map pose) at every reached route point, so
        # that rehearsal goals can be placed where an operator would click on THIS map
        self.landmarks_file = self.declare_parameter('landmarks', '').value
        self.landmarks = []
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'sim/ground_truth', self.on_gt, 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'route with {len(self.route)} points')

    def on_gt(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     2 * math.atan2(q.z, q.w))

    def record_landmark(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException as e:
            self.get_logger().warn(f'no map->base_link: {e}')
            return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.landmarks.append({'gt': list(self.pose),
                               'map': [t.translation.x, t.translation.y, yaw]})
        if self.landmarks_file:
            with open(self.landmarks_file, 'w') as f:
                json.dump(self.landmarks, f, indent=1)

    def tick(self):
        if self.pose is None or self.done:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        cmd = Twist()
        if self.pause_until is not None:
            if now < self.pause_until:
                self.pub.publish(cmd)
                return
            self.pause_until = None
        x, y, yaw = self.pose
        tx, ty = self.route[self.i]
        dist = math.hypot(tx - x, ty - y)
        err = wrap(math.atan2(ty - y, tx - x) - yaw)
        if dist < 0.15:
            self.record_landmark()
            self.i += 1
            self.mode = 'turn'
            self.pause_until = now + self.pause
            self.pub.publish(cmd)
            if self.i >= len(self.route):
                self.done = True
                self.get_logger().info(json.dumps({'teleop_done': True, 'pose': self.pose}))
            return
        if self.mode == 'turn':
            if abs(err) < 0.12:
                self.mode = 'walk'
            else:
                cmd.angular.z = math.copysign(self.turn, err)
        if self.mode == 'walk':
            if abs(err) > 0.6:
                self.mode = 'turn'
            cmd.linear.x = self.speed if dist > 0.4 else max(0.15, self.speed * dist / 0.4)
            cmd.angular.z = max(-0.5, min(0.5, 1.5 * err))
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ScriptedTeleop()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        for _ in range(5):
            node.pub.publish(Twist())
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
