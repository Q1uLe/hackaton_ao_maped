"""cmd_vel_nav -> cmd_vel: never send speeds the stock gait cannot execute.

The stock gait does not start below a minimal walking speed (~0.1 m/s, exact value
unknown). Controllers and recoveries ramp speeds through small values, which on the
real robot means "the robot stands still while Nav2 thinks it moves". This node:
  * linear (vx, vy as a vector): |v| < deadband_ratio * min_linear -> 0,
    otherwise scaled up to at least min_linear; capped at max_linear;
  * angular: if the robot is not walking (linear = 0), |wz| < deadband_ratio *
    min_angular -> 0, otherwise at least min_angular; capped at max_angular.
    While walking any yaw rate is passed through (the gait steers while walking);
  * input timeout -> one zero command (the driver has its own timeout as well).
"""

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def gate(vx, vy, wz, min_lin, min_ang, max_lin, max_ang, ratio=0.5):
    """Pure function: returns the gated (vx, vy, wz)."""
    lin = math.hypot(vx, vy)
    if lin < ratio * min_lin:
        vx = vy = 0.0
    else:
        target = min(max(lin, min_lin), max_lin)
        vx, vy = vx * target / lin, vy * target / lin
    walking = vx != 0.0 or vy != 0.0
    a = abs(wz)
    if not walking:
        if a < ratio * min_ang:
            wz = 0.0
        else:
            wz = math.copysign(min(max(a, min_ang), max_ang), wz)
    else:
        wz = math.copysign(min(a, max_ang), wz)
    return vx, vy, wz


class CmdVelGate(Node):

    def __init__(self):
        super().__init__('cmd_vel_gate')
        p = self.declare_parameter
        self.min_lin = float(p('min_linear', 0.12).value)
        self.min_ang = float(p('min_angular', 0.25).value)
        self.max_lin = float(p('max_linear', 0.35).value)
        self.max_ang = float(p('max_angular', 0.7).value)
        self.ratio = float(p('deadband_ratio', 0.5).value)
        self.timeout = float(p('timeout', 0.5).value)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Twist, 'cmd_vel_nav', self.on_cmd, 10)
        self.last_in = None
        self.last_nonzero = False
        self.create_timer(0.1, self.watchdog)
        self.get_logger().info(
            f'cmd_vel_gate: linear [{self.min_lin}, {self.max_lin}] m/s, '
            f'angular [{self.min_ang}, {self.max_ang}] rad/s, deadband ratio {self.ratio}')

    def on_cmd(self, msg):
        vx, vy, wz = gate(msg.linear.x, msg.linear.y, msg.angular.z, self.min_lin,
                          self.min_ang, self.max_lin, self.max_ang, self.ratio)
        out = Twist()
        out.linear.x, out.linear.y, out.angular.z = vx, vy, wz
        self.pub.publish(out)
        self.last_in = self.get_clock().now()
        self.last_nonzero = vx != 0.0 or vy != 0.0 or wz != 0.0

    def watchdog(self):
        if self.last_in is None or not self.last_nonzero:
            return
        if (self.get_clock().now() - self.last_in).nanoseconds * 1e-9 > self.timeout:
            self.pub.publish(Twist())
            self.last_nonzero = False
            self.get_logger().warn('cmd_vel_nav timeout: sent zero')


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.pub.publish(Twist())
        except Exception:  # noqa: BLE001 - best effort stop on shutdown
            pass
        node.destroy_node()
        rclpy.try_shutdown()
