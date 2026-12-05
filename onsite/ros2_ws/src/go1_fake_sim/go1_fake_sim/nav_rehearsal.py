"""Rehearsal client (tests only): sends NavigateToPose goals (and optional Spin) like
go1_mission will, and scores the run against the simulator ground truth.

Parameters:
  goals: flat list [x, y, yaw, spin, x, y, yaw, spin, ...] in the map frame (== world);
         spin != 0 -> a 360 deg Spin after reaching that goal
  goal_timeout: s (sim time) per goal; output: JSON path; label: free text
  xy_tol / yaw_tol_deg: acceptance of the final ground-truth pose (0.25 m, 15 deg)
"""

import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Rehearsal(Node):

    def __init__(self):
        super().__init__('nav_rehearsal')
        g = [float(v) for v in self.declare_parameter('goals', [22.7, 0.0, 0.0, 0.0]).value]
        self.goals = [g[i:i + 4] for i in range(0, len(g) - 3, 4)]
        self.goal_timeout = float(self.declare_parameter('goal_timeout', 400.0).value)
        self.output = self.declare_parameter('output', '').value
        self.label = self.declare_parameter('label', '').value
        self.xy_tol = float(self.declare_parameter('xy_tol', 0.25).value)
        self.yaw_tol = math.radians(float(self.declare_parameter('yaw_tol_deg', 15.0).value))
        self.min_walk = float(self.declare_parameter('min_walk', 0.10).value)
        # optional (gt, map) pose pairs recorded while mapping: goals are given in the world
        # frame and converted into the map frame with the nearest pair (local rigid
        # transform) = where an operator would click this place on the saved map.
        lm = self.declare_parameter('landmarks', '').value
        self.landmarks = []
        if lm:
            with open(lm) as f:
                self.landmarks = json.load(f)
        self.trace = []
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin = ActionClient(self, Spin, 'spin')
        self.gt = None
        self.status = {}
        self.amcl = None
        self.loc_err = []          # (t, dxy, dyaw)
        self.cmd_stats = dict(total=0, zero=0, below_min=0)
        self.stall = dict(active=False, since=None, count=0, longest=0.0)
        self.recoveries = 0
        self.create_subscription(Odometry, 'sim/ground_truth', self.on_gt, 20)
        self.create_subscription(String, 'sim/status', self.on_status, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 20)
        self.navigating = False

    # ------------------------------------------------------------------ monitors
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_gt(self, msg):
        p = msg.pose.pose
        self.gt = (p.position.x, p.position.y, yaw_of(p.orientation))
        speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        turning = abs(msg.twist.twist.angular.z) > 0.05
        t = self.now()
        if self.navigating and speed < 0.02 and not turning:
            if self.stall['since'] is None:
                self.stall['since'] = t
            elif t - self.stall['since'] > 3.0 and not self.stall['active']:
                self.stall['active'] = True
                self.stall['count'] += 1
            if self.stall['since'] is not None:
                self.stall['longest'] = max(self.stall['longest'], t - self.stall['since'])
        else:
            self.stall['since'] = None
            self.stall['active'] = False

    def on_status(self, msg):
        self.status = json.loads(msg.data)
        if self.navigating and (not self.trace or self.status['t'] - self.trace[-1][0] >= 1.0):
            self.trace.append([self.status['t'], self.status['x'], self.status['y'],
                               round(self.status['clearance'], 3)])

    def map_to_world(self, x, y, yaw):
        """Inverse of world_to_map (nearest landmark in the map frame)."""
        if not self.landmarks:
            return x, y, yaw
        lm = min(self.landmarks, key=lambda m: math.hypot(m['map'][0] - x, m['map'][1] - y))
        swapped = {'gt': lm['map'], 'map': lm['gt']}
        return self._rigid(swapped, x, y, yaw)

    @staticmethod
    def _rigid(lm, x, y, yaw):
        gx, gy, gyaw = lm['gt']
        mx, my, myaw = lm['map']
        c, s = math.cos(-gyaw), math.sin(-gyaw)
        dx, dy = (x - gx) * c - (y - gy) * s, (x - gx) * s + (y - gy) * c
        c, s = math.cos(myaw), math.sin(myaw)
        return mx + dx * c - dy * s, my + dx * s + dy * c, wrap(yaw - gyaw + myaw)

    def world_to_map(self, x, y, yaw):
        if not self.landmarks:
            return x, y, yaw
        lm = min(self.landmarks, key=lambda m: math.hypot(m['gt'][0] - x, m['gt'][1] - y))
        gx, gy, gyaw = lm['gt']
        mx, my, myaw = lm['map']
        c, s = math.cos(-gyaw), math.sin(-gyaw)
        dx, dy = (x - gx) * c - (y - gy) * s, (x - gx) * s + (y - gy) * c   # in landmark frame
        c, s = math.cos(myaw), math.sin(myaw)
        return mx + dx * c - dy * s, my + dx * s + dy * c, wrap(yaw - gyaw + myaw)

    def on_amcl(self, msg):
        p = msg.pose.pose
        # localization error in the world frame: AMCL pose mapped through the nearest
        # mapping landmark (removes the global distortion of the SLAM map itself)
        self.amcl = self.map_to_world(p.position.x, p.position.y, yaw_of(p.orientation))
        if self.gt is not None:
            self.loc_err.append((self.now(), math.hypot(self.amcl[0] - self.gt[0],
                                                        self.amcl[1] - self.gt[1]),
                                 abs(wrap(self.amcl[2] - self.gt[2]))))

    def on_cmd(self, msg):
        v = math.hypot(msg.linear.x, msg.linear.y)
        self.cmd_stats['total'] += 1
        if v == 0.0 and msg.angular.z == 0.0:
            self.cmd_stats['zero'] += 1
        elif 0.0 < v < self.min_walk:
            self.cmd_stats['below_min'] += 1

    # ------------------------------------------------------------------ actions
    def wait_future(self, fut, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def go(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        rec = {'n': 0, 'events': []}

        def fb(msg):
            n = msg.feedback.number_of_recoveries
            if n > rec['n'] and self.gt is not None:
                rec['events'].append([round(self.now(), 1), round(self.gt[0], 2),
                                      round(self.gt[1], 2)])
            rec['n'] = max(rec['n'], n)
        t0 = self.now()
        for _ in range(60):     # bt_navigator may still be activating: retry
            handle = self.wait_future(self.nav.send_goal_async(goal, feedback_callback=fb), 30.0)
            if handle is not None and handle.accepted:
                break
            time.sleep(1.0)
        if handle is None or not handle.accepted:
            return dict(result='rejected', time=0.0, recoveries=0)
        self.navigating = True
        res_fut = handle.get_result_async()
        status = None
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if res_fut.done():
                status = res_fut.result().status
                break
            if self.now() - t0 > self.goal_timeout:
                self.wait_future(handle.cancel_goal_async(), 10.0)
                status = 'timeout'
                break
        self.navigating = False
        names = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
                 GoalStatus.STATUS_CANCELED: 'canceled'}
        return dict(result=names.get(status, str(status)), time=round(self.now() - t0, 1),
                    recoveries=rec['n'], recovery_at=rec['events'])

    def do_spin(self):
        goal = Spin.Goal()
        goal.target_yaw = 2 * math.pi
        goal.time_allowance.sec = 60
        t0 = self.now()
        handle = self.wait_future(self.spin.send_goal_async(goal), 30.0)
        if handle is None or not handle.accepted:
            return dict(result='rejected')
        res = self.wait_future(handle.get_result_async(), 120.0)
        ok = res is not None and res.status == GoalStatus.STATUS_SUCCEEDED
        return dict(result='succeeded' if ok else 'failed', time=round(self.now() - t0, 1))

    def run(self):
        self.get_logger().info('waiting for navigate_to_pose, spin, amcl_pose, ground truth')
        self.nav.wait_for_server()
        self.spin.wait_for_server()
        end = time.monotonic() + 120
        while rclpy.ok() and (self.amcl is None or self.gt is None) and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        t_start = self.now()
        legs = []
        for i, (x, y, yaw, spin) in enumerate(self.goals):
            self.get_logger().info(f'goal {i}: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}deg)')
            mx, my, myaw = self.world_to_map(x, y, yaw)
            leg = self.go(mx, my, myaw)
            leg['goal_map'] = [round(mx, 3), round(my, 3), round(myaw, 3)]
            for _ in range(20):            # let the robot settle (ground truth)
                rclpy.spin_once(self, timeout_sec=0.05)
            gx, gy, gyaw = self.gt
            leg.update(goal=[x, y, yaw], gt=[round(gx, 3), round(gy, 3), round(gyaw, 3)],
                       err_xy=round(math.hypot(gx - x, gy - y), 3),
                       err_yaw_deg=round(math.degrees(abs(wrap(gyaw - yaw))), 1))
            leg['reached'] = leg['err_xy'] <= self.xy_tol and \
                math.radians(leg['err_yaw_deg']) <= self.yaw_tol
            if spin:
                leg['spin'] = self.do_spin()
            self.get_logger().info(f'leg {i}: {json.dumps(leg)}')
            legs.append(leg)
        st = self.status
        errs = [e[1] for e in self.loc_err]
        yerrs = [math.degrees(e[2]) for e in self.loc_err]
        final = legs[-1] if legs else {}
        report = dict(
            label=self.label,
            success=bool(legs) and all(l_['reached'] for l_ in legs) and st.get('collisions', 1) == 0,
            goal_reached=bool(final.get('reached')),
            final_err_xy=final.get('err_xy'), final_err_yaw_deg=final.get('err_yaw_deg'),
            collisions=st.get('collisions'), contact_steps=st.get('contact_steps'),
            min_clearance=st.get('min_clearance'),
            duration=round(self.now() - t_start, 1), distance=st.get('distance'),
            recoveries=sum(l_['recoveries'] for l_ in legs),
            stalls_over_3s=self.stall['count'], longest_stall_s=round(self.stall['longest'], 1),
            loc_err_mean=round(sum(errs) / len(errs), 3) if errs else None,
            loc_err_max=round(max(errs), 3) if errs else None,
            loc_yaw_err_max_deg=round(max(yerrs), 1) if yerrs else None,
            cmd_vel=self.cmd_stats, legs=legs, trace=self.trace)
        print('REHEARSAL_RESULT ' + json.dumps(report), flush=True)
        if self.output:
            with open(self.output, 'w') as f:
                json.dump(report, f, indent=1)
        return report


def main(args=None):
    rclpy.init(args=args)
    node = Rehearsal()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
