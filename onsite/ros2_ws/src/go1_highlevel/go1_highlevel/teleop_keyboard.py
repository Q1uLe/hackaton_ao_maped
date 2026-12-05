#!/usr/bin/env python3
"""Tiny keyboard teleop: publishes geometry_msgs/Twist on /cmd_vel (space = stop)."""
import select
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

HELP = """
Go1 keyboard teleop  (the terminal must be focused)
  w / s : forward / backward        q / e : turn left / right
  a / d : strafe left / right       space or x : STOP
  + / - : linear speed  +/-0.05     ] / [ : angular speed +/-0.1
  Ctrl-C or Esc : stop and quit
A pressed key latches the command (re-sent at the publish rate) until another key or space.
If the latch is not wanted, set -p key_timeout:=0.5 (the command is dropped after that time).
"""

# key -> (lin_x, lin_y, ang_z) direction
KEYS = {'w': (1, 0, 0), 's': (-1, 0, 0), 'a': (0, 1, 0), 'd': (0, -1, 0),
        'q': (0, 0, 1), 'e': (0, 0, -1)}


class TeleopState:
    """Key handling without any I/O (unit-testable)."""

    def __init__(self, lin=0.2, ang=0.4, lin_max=0.35, ang_max=0.7):
        self.lin, self.ang = lin, ang
        self.lin_max, self.ang_max = lin_max, ang_max
        self.dir = (0, 0, 0)
        self.stamp = 0.0

    def key(self, ch: str, now: float) -> bool:
        """Returns False when the program should quit."""
        if ch in ('\x03', '\x1b'):
            self.dir = (0, 0, 0)
            return False
        if ch in (' ', 'x'):
            self.dir = (0, 0, 0)
        elif ch in KEYS:
            self.dir = KEYS[ch]
            self.stamp = now
        elif ch == '+':
            self.lin = min(self.lin + 0.05, self.lin_max)
        elif ch == '-':
            self.lin = max(self.lin - 0.05, 0.05)
        elif ch == ']':
            self.ang = min(self.ang + 0.1, self.ang_max)
        elif ch == '[':
            self.ang = max(self.ang - 0.1, 0.1)
        return True

    def twist(self, now: float, key_timeout: float = 0.0):
        if key_timeout > 0 and now - self.stamp > key_timeout:
            self.dir = (0, 0, 0)
        d = self.dir
        return (d[0] * self.lin, d[1] * self.lin, d[2] * self.ang)


def main(args=None):
    import termios
    import tty
    if not sys.stdin.isatty():
        print('teleop_keyboard needs an interactive terminal', file=sys.stderr)
        return 1
    rclpy.init(args=args)
    node = Node('teleop_keyboard')
    node.declare_parameter('cmd_vel_topic', '/cmd_vel')
    node.declare_parameter('linear_speed', 0.2)
    node.declare_parameter('angular_speed', 0.4)
    node.declare_parameter('max_linear_speed', 0.35)
    node.declare_parameter('max_angular_speed', 0.7)
    node.declare_parameter('rate_hz', 10.0)
    node.declare_parameter('key_timeout', 0.0)
    g = lambda k: node.get_parameter(k).value  # noqa: E731
    pub = node.create_publisher(Twist, g('cmd_vel_topic'), 10)
    st = TeleopState(g('linear_speed'), g('angular_speed'), g('max_linear_speed'),
                     g('max_angular_speed'))
    period = 1.0 / g('rate_hz')
    print(HELP)
    old = termios.tcgetattr(sys.stdin)
    quiet_frames = 0
    try:
        tty.setcbreak(sys.stdin.fileno())
        run = True
        while run and rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], period)
            now = time.monotonic()
            while ready:  # drain all pending keys
                ch = sys.stdin.read(1)
                run = st.key(ch, now) and run
                ready, _, _ = select.select([sys.stdin], [], [], 0)
            v = st.twist(now, g('key_timeout'))
            if any(v):
                quiet_frames = 3
            if any(v) or quiet_frames > 0:
                quiet_frames = max(0, quiet_frames - (0 if any(v) else 1))
                m = Twist()
                m.linear.x, m.linear.y, m.angular.z = v
                pub.publish(m)
            print(f'\rlin {st.lin:.2f} m/s  ang {st.ang:.2f} rad/s  cmd '
                  f'[{v[0]:+.2f} {v[1]:+.2f} {v[2]:+.2f}]   ', end='', flush=True)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        for _ in range(3):
            pub.publish(Twist())
            time.sleep(0.02)
        print('\nstopped')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
