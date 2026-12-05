"""Record survey waypoints into a route YAML during training sessions.

Sources:
  * RViz2 "Publish Point" (/clicked_point): appends a goto at that point, yaw = direction from the
    previous waypoint (or `default_yaw` for the first one);
  * current robot pose (TF map -> base_link): service ~/record_pose or key `p` + Enter;
  * ~/record_spin or key `s`: appends a stop-and-look spin; `u`: undo last; `q`: quit.
"""
import math
import sys
import threading

import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from go1_mission.route import quat_to_yaw


class RouteRecorder(Node):
    def __init__(self):
        super().__init__('route_recorder')
        d = self.declare_parameter
        self.path = d('output', 'route.yaml').value
        self.append = d('append', True).value
        self.default_yaw = d('default_yaw', 0.0).value
        self.spin_angle = d('spin_angle', 6.283).value
        self.spin_step = d('spin_step', 1.571).value
        self.spin_pause = d('spin_pause_s', 1.0).value
        self.timeout = d('timeout_s', 90.0).value
        self.retries = d('retries', 1).value
        self.items = []
        if self.append:
            try:
                with open(self.path) as f:
                    data = yaml.safe_load(f)
                if isinstance(data, dict):
                    data = data.get('route')
                self.items = list(data or [])
            except OSError:
                pass
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PointStamped, '/clicked_point', self._on_point, 10)
        self.create_service(Trigger, '~/record_pose', self._srv(self.record_pose))
        self.create_service(Trigger, '~/record_spin', self._srv(self.record_spin))
        self.create_service(Trigger, '~/undo', self._srv(self.undo))
        self.get_logger().info('route_recorder: file=%s (%d items). Keys + Enter: p=pose s=spin u=undo q=quit'
                               % (self.path, len(self.items)))
        if sys.stdin is not None and sys.stdin.isatty():
            threading.Thread(target=self._keys, daemon=True).start()

    def _srv(self, fn):
        def cb(req, resp):
            resp.success, resp.message = fn()
            return resp
        return cb

    def _last_xy(self):
        for it in reversed(self.items):
            if it.get('type') == 'goto':
                return it['x'], it['y']
        return None

    def _on_point(self, msg):
        if msg.header.frame_id not in ('map', ''):
            self.get_logger().warn('clicked point frame is %r, expected map' % msg.header.frame_id)
        x, y = msg.point.x, msg.point.y
        last = self._last_xy()
        yaw = math.atan2(y - last[1], x - last[0]) if last and math.hypot(x - last[0], y - last[1]) > 0.05 \
            else self.default_yaw
        self._add_goto(x, y, yaw)

    def record_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception as e:
            return False, 'no TF map->base_link: %s' % e
        q = t.transform.rotation
        self._add_goto(t.transform.translation.x, t.transform.translation.y,
                       quat_to_yaw(q.z, q.w, q.x, q.y))
        return True, 'pose recorded'

    def record_spin(self):
        self.items.append({'type': 'spin', 'angle': round(self.spin_angle, 3),
                           'step': round(self.spin_step, 3), 'pause_s': self.spin_pause,
                           'timeout_s': 40.0})
        self._save()
        return True, 'spin recorded'

    def undo(self):
        if not self.items:
            return False, 'empty'
        self.items.pop()
        self._save()
        return True, 'removed last'

    def _add_goto(self, x, y, yaw):
        self.items.append({'type': 'goto', 'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 3),
                           'timeout_s': self.timeout, 'retries': self.retries,
                           'name': 'wp%d' % len(self.items)})
        self._save()
        self.get_logger().info('recorded goto (%.2f, %.2f, yaw %.2f); %d items' % (x, y, yaw, len(self.items)))

    def _save(self):
        with open(self.path, 'w') as f:
            yaml.safe_dump({'route': self.items}, f, default_flow_style=None, sort_keys=False)

    def _keys(self):
        for line in sys.stdin:
            c = line.strip().lower()
            if c == 'p':
                self.get_logger().info(self.record_pose()[1])
            elif c == 's':
                self.get_logger().info(self.record_spin()[1])
            elif c == 'u':
                self.get_logger().info(self.undo()[1])
            elif c == 'q':
                rclpy.shutdown()
                return


def main(args=None):
    rclpy.init(args=args)
    node = RouteRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
