"""Integration rehearsal (tests only): play the operator for go1_mission and score the run.

Waits until Nav2 and go1_mission are up, publishes ONE /goal_pose (as RViz2 "2D Goal
Pose" does) at the finish, follows /mission/state until DONE/ABORTED and checks the
result against the simulator ground truth: final pose error, collisions, clearance,
skipped route items, unique ArUco IDs (right/wrong vs the world file), duration.
"""

import glob
import json
import math
import os
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .nav_rehearsal import Rehearsal, wrap, yaw_of


class MissionRehearsal(Node):

    def __init__(self):
        super().__init__('mission_rehearsal')
        p = self.declare_parameter
        g = [float(v) for v in p('goal', [22.7, 0.0, 0.0]).value]
        self.goal_world = g
        self.landmarks = []
        lm = p('landmarks', '').value
        if lm:
            with open(lm) as f:
                self.landmarks = json.load(f)
        world = p('world', '').value
        self.world_ids = set()
        if world:
            with open(world) as f:
                self.world_ids = {int(m['id']) for m in yaml.safe_load(f).get('markers', [])}
        self.timeout = float(p('timeout', 900.0).value)
        self.output = p('output', '').value
        self.results_dir = p('results_dir', '').value
        self.label = p('label', '').value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.state = {}
        self.ids = []
        self.status = {}
        self.gt = None
        self.state_log = []
        self.create_subscription(String, '/mission/state', self.on_state, latched)
        self.create_subscription(String, '/aruco/unique_ids', self.on_ids, latched)
        self.create_subscription(String, 'sim/status', self.on_status, 10)
        self.create_subscription(Odometry, 'sim/ground_truth', self.on_gt, 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def on_state(self, msg):
        s = json.loads(msg.data)
        if s.get('state') != self.state.get('state') or s.get('item') != self.state.get('item'):
            self.state_log.append([round(time.monotonic(), 1), s.get('state'), s.get('item'),
                                   self.status.get('t')])
            self.get_logger().info(f"mission: {s.get('state')} {s.get('item')}")
        self.state = s

    def on_ids(self, msg):
        self.ids = sorted(json.loads(msg.data).get('ids', []))

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def on_gt(self, msg):
        p = msg.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_of(p.orientation))

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        self.nav.wait_for_server()
        end = time.monotonic() + 120
        while rclpy.ok() and time.monotonic() < end and (
                self.state.get('state') != 'WAITING_GOAL' or self.gt is None
                or self.goal_pub.get_subscription_count() == 0):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.spin_for(8.0)                    # let bt_navigator/AMCL finish activating
        x, y, yaw = Rehearsal._rigid(min(self.landmarks, key=lambda m: math.hypot(
            m['gt'][0] - self.goal_world[0], m['gt'][1] - self.goal_world[1])),
            *self.goal_world) if self.landmarks else self.goal_world
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_pub.publish(msg)              # exactly once, like RViz2
        t0_sim = self.status.get('t', 0.0)
        self.get_logger().info(f'/goal_pose published once: map ({x:.2f}, {y:.2f}, {yaw:.2f})')
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < self.timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.state.get('state') in ('DONE', 'ABORTED'):
                break
        self.spin_for(3.0)
        gx, gy, gyaw = self.gt
        files = sorted(glob.glob(os.path.join(self.results_dir, '*', 'aruco_ids.json'))) \
            if self.results_dir else []
        result_file = json.load(open(files[-1])) if files else None
        ids = self.ids
        st = self.status
        err_xy = math.hypot(gx - self.goal_world[0], gy - self.goal_world[1])
        err_yaw = math.degrees(abs(wrap(gyaw - self.goal_world[2])))
        report = dict(
            label=self.label,
            mission_state=self.state.get('state'),
            final_reached_mission=self.state.get('final_reached'),
            final_err_xy=round(err_xy, 3), final_err_yaw_deg=round(err_yaw, 1),
            goal_ok=err_xy <= 0.25 and err_yaw <= 15.0,
            collisions=st.get('collisions'), min_clearance=st.get('min_clearance'),
            duration_sim_s=round(st.get('t', 0.0) - t0_sim, 1),
            duration_wall_s=round(time.monotonic() - t0, 1),
            skipped=self.state.get('skipped'),
            unique_ids=ids, correct_ids=sorted(set(ids) & self.world_ids),
            wrong_ids=sorted(set(ids) - self.world_ids),
            result_file=files[-1] if files else None,
            result_file_ids=result_file.get('ids') if result_file else None,
            items=result_file.get('items') if result_file else None,
            state_log=self.state_log)
        print('MISSION_RESULT ' + json.dumps(report), flush=True)
        if self.output:
            with open(self.output, 'w') as f:
                json.dump(report, f, indent=1)


def main(args=None):
    rclpy.init(args=args)
    node = MissionRehearsal()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
