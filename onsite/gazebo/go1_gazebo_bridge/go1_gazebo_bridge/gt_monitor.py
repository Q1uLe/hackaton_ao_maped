"""Referee for the Gazebo rehearsal: sends the operator goal, watches ground truth, writes a JSON result.

mode:=mission  publish ONE /goal_pose (as RViz2 would) once go1_mission is WAITING_GOAL; finish when
               /mission/state becomes DONE or ABORTED.
mode:=nav2     send the goal straight to the /navigate_to_pose action (smoke test without go1_mission).
mode:=watch    no goal; finish on timeout or Ctrl+C (mapping run).

Measured (from the simulator's ground truth /odom/ground_truth, world frame == map frame because the
robot spawns at the origin with yaw 0 and our odometry/map start there):
  goal reached (distance and yaw at the end), duration (sim and wall), path length,
  contact episodes: robot rectangle `footprint` overlapping a wall / baffle / cylinder of the world file
  (geometric proxy: the simulator exposes no body-contact topic; feet contacts are not used),
  minimum clearance, localization error of TF map->base_link vs ground truth, odometry drift,
  ArUco unique IDs (/aruco/unique_ids) vs markers present in the world, wrong IDs.
"""

import json
import math
import os
import signal
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_py import TransformException
from tf2_ros import Buffer, TransformListener

from .world_model import clearance, contacts, load_world


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GtMonitor(Node):
    def __init__(self):
        super().__init__('gt_monitor')
        p = self.declare_parameter
        self.mode = p('mode', 'mission').value
        self.label = p('label', 'run').value
        self.out_json = p('out_json', '/runs/result.json').value
        self.world = load_world(p('world_file', '').value)
        self.goal = (float(p('goal_x', 22.7).value), float(p('goal_y', 0.0).value), float(p('goal_yaw', 0.0).value))
        self.goal_tol = float(p('goal_tolerance', 0.5).value)
        self.goal_delay = float(p('goal_delay_s', 5.0).value)
        self.timeout = float(p('timeout_s', 1800.0).value)
        self.footprint = list(p('footprint', [-0.25, 0.30, -0.15, 0.15]).value)
        self.episode_gap = float(p('episode_gap_s', 1.0).value)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/odom/ground_truth', self.on_gt, 50)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(String, '/aruco/unique_ids', self.on_ids, latched)
        self.create_subscription(String, '/aruco/detections', self.on_det, 10)
        self.create_subscription(String, '/mission/state', self.on_state, latched)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, self._nav_type(), 'navigate_to_pose') if self.mode == 'nav2' else None
        self.gt = None
        self.gt_first = None
        self.odom = None
        self.odom_first = None
        self.path = 0.0
        self.ids = []
        self.detected_any = set()
        self.state = {}
        self.states_seen = []
        self.cmd_count = 0
        self.episodes = []
        self.last_hit = None
        self.min_clear = None
        self.loc_err = []
        self.t_start = None
        self.goal_sent_sim = None
        self.goal_sent_wall = None
        self.goal_attempts = 0
        self.end_sim = None
        self.end_reason = None
        self.nav_result = None
        self.finished = False
        self.wall0 = time.monotonic()
        self.create_timer(0.5, self.tick)
        self.create_timer(1.0, self.sample_tf)
        self.get_logger().info(f'mode={self.mode}, world: {len(self.world["boxes"])} boxes, '
                               f'{len(self.world["cylinders"])} cylinders, markers {sorted(self.world["markers"])}')

    @staticmethod
    def _nav_type():
        from nav2_msgs.action import NavigateToPose
        return NavigateToPose

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------- callbacks ----------------
    def on_gt(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_of(msg.pose.pose.orientation)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.gt is not None:
            self.path += math.hypot(p.x - self.gt[0], p.y - self.gt[1]) if (self.goal_sent_sim is not None or self.mode == 'watch') else 0.0
        else:
            self.gt_first = (p.x, p.y, yaw)
        self.gt = (p.x, p.y, yaw, t)
        if self.goal_sent_sim is None and self.mode != 'watch':
            return
        if self.finished:
            return
        hits = contacts(self.world, p.x, p.y, yaw, self.footprint)
        if hits:
            if self.last_hit is None or t - self.last_hit > self.episode_gap:
                self.episodes.append({'start_sim': round(t, 2), 'end_sim': round(t, 2), 'obstacles': sorted(set(hits)),
                                      'x': round(p.x, 2), 'y': round(p.y, 2)})
                self.get_logger().warn(f'CONTACT with {hits} at ({p.x:.2f}, {p.y:.2f})')
            else:
                ep = self.episodes[-1]
                ep['end_sim'] = round(t, 2)
                ep['obstacles'] = sorted(set(ep['obstacles']) | set(hits))
            self.last_hit = t

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        if self.odom_first is None:
            self.odom_first = self.odom

    def on_ids(self, msg):
        try:
            self.ids = sorted(int(i) for i in json.loads(msg.data).get('ids', []))
        except (ValueError, TypeError):
            pass

    def on_det(self, msg):
        try:
            self.detected_any.update(int(i) for i in json.loads(msg.data).get('ids', []))
        except (ValueError, TypeError):
            pass

    def on_state(self, msg):
        try:
            self.state = json.loads(msg.data)
        except ValueError:
            return
        s = self.state.get('state')
        if not self.states_seen or self.states_seen[-1]['state'] != s or self.states_seen[-1].get('item') != self.state.get('item'):
            self.states_seen.append({'t_sim': round(self.sim_now(), 1), 'state': s, 'item': self.state.get('item')})
            self.get_logger().info(f'mission: {s} item={self.state.get("item")}')

    def on_cmd(self, _msg):
        self.cmd_count += 1

    # ---------------- periodic ----------------
    def sample_tf(self):
        if self.gt is None or self.finished:
            return
        if self.mode != 'watch' and self.goal_sent_sim is None:
            return
        x, y, yaw, _ = self.gt
        d = clearance(self.world, x, y, yaw, self.footprint)
        self.min_clear = d if self.min_clear is None else min(self.min_clear, d)
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        tyaw = yaw_of(tf.transform.rotation)
        self.loc_err.append((math.hypot(tx - x, ty - y), abs(math.remainder(tyaw - yaw, 2 * math.pi))))

    def tick(self):
        if self.finished:
            return
        now = self.sim_now()
        if now <= 0.0 or self.gt is None:
            return
        if self.t_start is None:
            self.t_start = now
        if now - self.t_start > self.timeout:
            self.finish('timeout')
            return
        if self.mode == 'mission':
            st = self.state.get('state')
            if self.goal_sent_sim is None or (st == 'WAITING_GOAL' and now - self.goal_sent_sim > 10.0):
                if st == 'WAITING_GOAL' and self.goal_pub.get_subscription_count() > 0 and now - self.t_start > self.goal_delay:
                    self.send_goal_topic(now)
            elif st in ('DONE', 'ABORTED'):
                if self.end_sim is None:
                    self.end_sim = now
                if now - self.end_sim > 3.0:
                    self.finish('mission ' + st)
        elif self.mode == 'nav2':
            if self.goal_sent_sim is None and now - self.t_start > self.goal_delay and self.nav_client.server_is_ready():
                self.send_goal_action(now)
            if self.nav_result is not None:
                self.end_sim = self.end_sim or now
                self.finish('nav2 result ' + self.nav_result)

    def goal_msg(self, now):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = self.goal[0], self.goal[1]
        msg.pose.orientation.z = math.sin(self.goal[2] / 2)
        msg.pose.orientation.w = math.cos(self.goal[2] / 2)
        return msg

    def send_goal_topic(self, now):
        self.goal_pub.publish(self.goal_msg(now))
        self.goal_attempts += 1
        if self.goal_sent_sim is None:
            self.goal_sent_sim, self.goal_sent_wall = now, time.monotonic()
            self.path = 0.0
        self.get_logger().info(f'/goal_pose sent ({self.goal_attempts}): {self.goal}')

    def send_goal_action(self, now):
        goal = self._nav_type().Goal()
        goal.pose = self.goal_msg(now)
        self.goal_sent_sim, self.goal_sent_wall = now, time.monotonic()
        self.path = 0.0
        self.goal_attempts += 1
        fut = self.nav_client.send_goal_async(goal)

        def accepted(f):
            handle = f.result()
            if not handle.accepted:
                self.nav_result = 'rejected'
                return
            handle.get_result_async().add_done_callback(
                lambda r: setattr(self, 'nav_result', {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(
                    r.result().status, str(r.result().status))))
        fut.add_done_callback(accepted)
        self.get_logger().info(f'navigate_to_pose sent: {self.goal}')

    # ---------------- result ----------------
    def finish(self, reason):
        if self.finished:
            return
        self.finished = True
        self.end_reason = reason
        now = self.sim_now()
        res = {'label': self.label, 'mode': self.mode, 'end_reason': reason}
        if self.gt is not None:
            x, y, yaw, _ = self.gt
            dist = math.hypot(x - self.goal[0], y - self.goal[1])
            yaw_err = abs(math.remainder(yaw - self.goal[2], 2 * math.pi))
            res.update({
                'goal': self.goal,
                'final_gt_pose': [round(x, 3), round(y, 3), round(yaw, 3)],
                'final_distance_to_goal_m': round(dist, 3),
                'final_yaw_error_deg': round(math.degrees(yaw_err), 1),
                'goal_reached': bool(dist <= self.goal_tol),
                'goal_tolerance_m': self.goal_tol,
            })
        if self.goal_sent_sim is not None:
            end = self.end_sim or now
            res['duration_sim_s'] = round(end - self.goal_sent_sim, 1)
            res['duration_wall_s'] = round(time.monotonic() - self.goal_sent_wall, 1)
            res['rtf'] = round(res['duration_sim_s'] / max(res['duration_wall_s'], 1e-3), 3)
        res['goal_attempts'] = self.goal_attempts
        res['path_length_gt_m'] = round(self.path, 2)
        res['contacts'] = {'episodes': len(self.episodes), 'list': self.episodes,
                           'footprint_xmin_xmax_ymin_ymax': self.footprint,
                           'min_clearance_m': None if self.min_clear is None else round(self.min_clear, 3),
                           'method': 'geometric: footprint rectangle at GT pose vs world boxes/cylinders'}
        if self.loc_err:
            pos = sorted(e[0] for e in self.loc_err)
            res['localization_error_map_vs_gt'] = {
                'samples': len(pos), 'mean_m': round(sum(pos) / len(pos), 3),
                'p95_m': round(pos[int(0.95 * (len(pos) - 1))], 3), 'max_m': round(pos[-1], 3),
                'max_yaw_deg': round(math.degrees(max(e[1] for e in self.loc_err)), 1)}
        if self.odom is not None and self.gt is not None and self.gt_first is not None:
            # odom starts at the GT start pose (spawn at the origin); drift = |odom - (gt - gt_first)|
            gx, gy, gyaw = self.gt[0] - self.gt_first[0], self.gt[1] - self.gt_first[1], self.gt[2] - self.gt_first[2]
            res['odom_drift_end'] = {'xy_m': round(math.hypot(self.odom[0] - gx, self.odom[1] - gy), 3),
                                     'yaw_deg': round(math.degrees(abs(math.remainder(self.odom[2] - gyaw, 2 * math.pi))), 1)}
        world_ids = sorted(self.world['markers'])
        found = sorted(set(self.ids) & set(world_ids))
        res['aruco'] = {'unique_ids': self.ids, 'world_marker_ids': world_ids, 'found_correct': found,
                        'n_found_correct': len(found), 'n_world': len(world_ids),
                        'wrong_ids': sorted(set(self.ids) - set(world_ids)),
                        'seen_in_detections_any': sorted(self.detected_any),
                        'missed': sorted(set(world_ids) - set(self.ids))}
        res['mission'] = {'final_state': self.state, 'transitions': self.states_seen}
        if self.nav_result is not None:
            res['nav2_result'] = self.nav_result
        res['cmd_vel_msgs'] = self.cmd_count
        res['wall_total_s'] = round(time.monotonic() - self.wall0, 1)
        os.makedirs(os.path.dirname(self.out_json) or '.', exist_ok=True)
        with open(self.out_json, 'w') as f:
            json.dump(res, f, indent=2)
        self.get_logger().info(f'RESULT ({reason}) -> {self.out_json}: reached={res.get("goal_reached")} '
                               f'dist={res.get("final_distance_to_goal_m")} contacts={len(self.episodes)} '
                               f'aruco={res["aruco"]["n_found_correct"]}/{len(world_ids)} wrong={res["aruco"]["wrong_ids"]}')


def main(args=None):
    # Own SIGINT/SIGTERM handling: the result must be written when the run script stops us
    # (rclpy's handler can raise inside take_message and lose the result).
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = GtMonitor()
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    try:
        while rclpy.ok() and not node.finished and not stop:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.finished:
            node.finish('interrupted')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
