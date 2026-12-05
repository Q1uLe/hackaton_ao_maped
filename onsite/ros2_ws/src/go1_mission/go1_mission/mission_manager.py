"""Mission manager: first RViz2 goal starts the run; survey route; final goal; ArUco result."""
import json
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from go1_mission.route import Item, RouteError, load_route, quat_to_yaw, yaw_to_quat
from go1_mission.runner import FAILED, RUNNING, SUCCEEDED, MissionRunner

WAITING, STARTING, RUNNING_S, DONE, ABORTED = 'WAITING_GOAL', 'STARTING', 'RUNNING', 'DONE', 'ABORTED'


class ActionTask:
    """Wraps one action goal; non-blocking, driven by rclpy callbacks."""

    def __init__(self, client, goal, label, wait_s):
        self.state = RUNNING
        self.reason = ''
        self._handle = None
        self._cancel = False
        self.label = label
        if not client.wait_for_server(timeout_sec=wait_s):
            self.state, self.reason = FAILED, 'action server %s not available' % label
            return
        client.send_goal_async(goal).add_done_callback(self._on_accept)

    def _on_accept(self, fut):
        try:
            self._handle = fut.result()
        except Exception as e:
            self.state, self.reason = FAILED, 'send error: %s' % e
            return
        if not self._handle.accepted:
            self.state, self.reason = FAILED, 'goal rejected'
            return
        if self._cancel:
            self._handle.cancel_goal_async()
        self._handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        try:
            status = fut.result().status
        except Exception as e:
            self.state, self.reason = FAILED, 'result error: %s' % e
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.state = SUCCEEDED
        else:
            self.state, self.reason = FAILED, 'status %d' % status

    def cancel(self):
        self._cancel = True
        if self._handle is not None and self.state == RUNNING:
            self._handle.cancel_goal_async()


class Backend:
    def __init__(self, node, spin_wait_s, nav_wait_s):
        self.node = node
        self.nav = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.spin_client = ActionClient(node, Spin, 'spin')
        self.spin_wait_s = spin_wait_s
        self.nav_wait_s = nav_wait_s
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.clear_clients = [
            node.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'),
            node.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')]

    def pose(self):
        """Robot pose (x, y, yaw) in map from TF, or None."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                quat_to_yaw(q.z, q.w, q.x, q.y))

    def clear_costmaps(self):
        for c in self.clear_clients:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())

    def navigate(self, item):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = item.x
        goal.pose.pose.position.y = item.y
        if item.qz is not None:
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = item.qz, item.qw
        else:
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = yaw_to_quat(item.yaw)
        return ActionTask(self.nav, goal, 'navigate_to_pose', self.nav_wait_s)

    def spin(self, item):
        goal = Spin.Goal()
        goal.target_yaw = float(item.angle)
        goal.time_allowance = Duration(seconds=item.timeout_s).to_msg()
        return ActionTask(self.spin_client, goal, 'spin', self.spin_wait_s)


class MissionManager(Node):
    def __init__(self, **kwargs):
        super().__init__('mission_manager', **kwargs)
        d = self.declare_parameter
        self.route_path = d('route', '').value
        self.results_dir = d('results_dir', '/tmp/go1_results').value
        self.rearm = d('rearm_after_done', False).value
        self.retry_delay_s = d('retry_delay_s', 1.0).value
        self.final_retry_delay_s = d('final_retry_delay_s', 3.0).value
        self.clear_costmaps = d('clear_costmaps_between_attempts', True).value
        self.near_dist = d('final_near_dist_m', 0.35).value
        self.yaw_tol_deg = d('final_yaw_tol_deg', 15.0).value
        self.final_timeout_s = d('final_timeout_s', 300.0).value
        self.survey_budget_s = d('survey_budget_s', 0.0).value
        self.default_timeout_s = d('default_timeout_s', 40.0).value
        self.default_retries = d('default_retries', 0).value
        self.reset_service = d('aruco_reset_service', '/aruco_detector/reset').value
        self.reset_wait_s = d('aruco_reset_wait_s', 2.0).value
        self.ids_settle_s = d('ids_settle_s', 1.0).value
        self.nav_wait_s = d('nav_server_wait_s', 30.0).value
        self.spin_wait_s = d('spin_server_wait_s', 2.0).value
        self.zero_cmd_count = d('zero_cmd_count', 8).value
        tick_hz = d('tick_hz', 10.0).value

        self.state = WAITING
        self.runner = None
        self.unique_ids = []
        self.final_goal = None
        self.t_start_wall = None
        self.result_path = ''
        self._t0 = 0.0
        self._reset_fut = None
        self._reset_t = 0.0
        self._zero_left = 0
        self._finish_t = None
        self._last_state_json = ''
        self._last_state_t = 0.0
        self._t_end = None

        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_state = self.create_publisher(String, '/mission/state', latched)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/goal_pose', self._on_goal, 10)
        self.create_subscription(String, '/aruco/unique_ids', self._on_ids, latched)
        self.create_service(Trigger, '~/abort', self._on_abort)
        self.reset_client = self.create_client(Trigger, self.reset_service)
        self.backend = Backend(self, self.spin_wait_s, self.nav_wait_s)
        self.create_timer(1.0 / tick_hz, self._tick)
        self._publish_state(force=True)
        self.get_logger().info('mission_manager ready, route=%r, waiting for /goal_pose' % self.route_path)

    # ---------------------------------------------------------------- inputs
    def _on_ids(self, msg):
        try:
            self.unique_ids = sorted(json.loads(msg.data).get('ids', []))
        except ValueError:
            pass

    def _on_goal(self, msg):
        if self.state != WAITING:
            self.get_logger().info('goal ignored: mission is %s (single start)' % self.state)
            return
        if msg.header.frame_id not in ('map', ''):
            self.get_logger().error('goal frame %r is not "map": ignored, set the goal again'
                                    % msg.header.frame_id)
            return
        try:
            items = load_route(self.route_path, default_timeout=self.default_timeout_s,
                               default_retries=self.default_retries)
        except (RouteError, OSError, ValueError) as e:
            self.get_logger().error('bad route file %r: %s -> going straight to the goal'
                                    % (self.route_path, e))
            items = []
        p = msg.pose
        final = Item('goto', 'FINAL', x=p.position.x, y=p.position.y,
                     yaw=quat_to_yaw(p.orientation.z, p.orientation.w, p.orientation.x, p.orientation.y),
                     timeout_s=self.final_timeout_s, retries=0, final=True,
                     qz=p.orientation.z, qw=p.orientation.w)
        if abs(p.orientation.z) + abs(p.orientation.w) + abs(p.orientation.x) + abs(p.orientation.y) < 1e-6:
            final.qz, final.qw = yaw_to_quat(0.0)
        self.final_goal = final
        self.runner = MissionRunner(items + [final], self.backend, self.retry_delay_s, 3.0,
                                    self.survey_budget_s, log=self.get_logger().info,
                                    final_retry_delay_s=self.final_retry_delay_s,
                                    near_dist=self.near_dist, yaw_tol_deg=self.yaw_tol_deg,
                                    clear_costmaps=self.clear_costmaps)
        self.t_start_wall = time.time()
        self._t0 = time.monotonic()
        self.state = STARTING
        self._zero_left = 0
        self._t_end = None
        self.get_logger().warn('MISSION START: %d route items + final goal (%.2f, %.2f)'
                               % (len(items), final.x, final.y))
        if self.reset_client.service_is_ready():
            self._reset_fut = self.reset_client.call_async(Trigger.Request())
            self._reset_t = time.monotonic()
        else:
            self.get_logger().warn('aruco reset service %s not available, continuing' % self.reset_service)
        self._publish_state(force=True)

    def _on_abort(self, request, response):
        if self.state in (STARTING, RUNNING_S):
            self.get_logger().error('ABORT requested')
            if self.runner is not None:
                self.runner.abort(time.monotonic() - self._t0)
            self.state = ABORTED
            self._begin_finish()
            response.success, response.message = True, 'aborted'
        else:
            response.success, response.message = False, 'not running (%s)' % self.state
        return response

    # ------------------------------------------------------------------ tick
    def _tick(self):
        now = time.monotonic()
        if self.state == STARTING:
            waiting = (self._reset_fut is not None and not self._reset_fut.done()
                       and now - self._reset_t < self.reset_wait_s)
            if not waiting:
                self.state = RUNNING_S
                self.runner.start(now - self._t0)
        if self.state == RUNNING_S:
            self.runner.tick(now - self._t0)
            if self.runner.finished:
                self.state = DONE
                self._begin_finish()
        if self._zero_left > 0:
            self.pub_cmd.publish(Twist())
            self._zero_left -= 1
        if self._finish_t is not None and self._zero_left == 0 \
                and now - self._finish_t >= self.ids_settle_s:
            self._write_result()
            self._finish_t = None
            if self.rearm:
                self.state = WAITING
                self.get_logger().warn('re-armed: waiting for a new /goal_pose')
        self._publish_state()

    def _begin_finish(self):
        self._zero_left = self.zero_cmd_count
        self._finish_t = self._t_end = time.monotonic()
        self.pub_cmd.publish(Twist())

    # ---------------------------------------------------------------- outputs
    def _state_dict(self):
        r = self.runner
        end = self._t_end if self._t_end is not None else time.monotonic()
        cur = r.current if r else None
        return {'state': self.state,
                'item_index': r.index if r else -1,
                'item_count': len(r.items) if r else 0,
                'item': cur.describe() if cur else '',
                'elapsed_s': round(end - self._t0, 1) if r else 0.0,
                'final_reached': bool(r and r.final_reached),
                'final_result': r.final_result if r else '',
                'final_position_ok': r.final_position_ok if r else None,
                'final_yaw_error_deg': r.final_yaw_error_deg if r else None,
                'final_attempts': len(r.final_attempts) if r else 0,
                'skipped': [x['desc'] for x in r.records
                            if x['result'] in ('skipped', 'failed')] if r else [],
                'unique_ids': self.unique_ids}

    def _publish_state(self, force=False):
        s = self._state_dict()
        key = json.dumps({k: v for k, v in s.items() if k != 'elapsed_s'})
        now = time.monotonic()
        if force or key != self._last_state_json or now - self._last_state_t >= 0.5:
            self._last_state_json, self._last_state_t = key, now
            self.pub_state.publish(String(data=json.dumps(s)))

    def _write_result(self):
        stamp = time.strftime('%Y%m%d_%H%M%S', time.localtime(self.t_start_wall))
        out_dir = os.path.join(self.results_dir, stamp)
        r = self.runner
        result = {'ids': self.unique_ids,
                  'state': self.state,
                  'final_reached': r.final_reached,
                  'final': r.final_info(),
                  'final_goal': {'x': self.final_goal.x, 'y': self.final_goal.y, 'yaw': self.final_goal.yaw},
                  'duration_s': round(time.time() - self.t_start_wall, 1),
                  'items': r.records}
        try:
            os.makedirs(out_dir, exist_ok=True)
            self.result_path = os.path.join(out_dir, 'aruco_ids.json')
            with open(self.result_path, 'w') as f:
                json.dump(result, f, indent=1)
        except OSError as e:
            self.get_logger().error('cannot write result: %s' % e)
        self.get_logger().warn('MISSION %s, final goal reached: %s (%s, position_ok=%s, yaw_err=%s deg, %d failed attempts)'
                               % (self.state, r.final_reached, r.final_result, r.final_position_ok,
                                  r.final_yaw_error_deg, len(r.final_attempts)))
        self.get_logger().warn('FINAL ARUCO IDS (%d): %s   [file: %s]'
                               % (len(self.unique_ids), self.unique_ids, self.result_path))


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.state in (STARTING, RUNNING_S):
            node.get_logger().error('shutdown during the run: stopping')
            for _ in range(3):
                node.pub_cmd.publish(Twist())
            if node.runner is not None:
                node.runner.abort(0.0)
            node.state = ABORTED
            node._write_result()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
