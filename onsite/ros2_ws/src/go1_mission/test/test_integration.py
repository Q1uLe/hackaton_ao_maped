"""Integration: mission_manager against MOCK NavigateToPose and Spin action servers."""
import json
import os
import threading
import time

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go1_mission.mission_manager import MissionManager


class MockNav(Node):
    """x == -1: abort; x == -2: hang until cancelled; otherwise succeed after 0.3 s."""

    def __init__(self):
        super().__init__('mock_nav')
        cb = ReentrantCallbackGroup()
        self.log = []
        self.cancelled = 0
        ActionServer(self, NavigateToPose, 'navigate_to_pose', self._nav,
                     cancel_callback=self._cancel, callback_group=cb)
        ActionServer(self, Spin, 'spin', self._spin, cancel_callback=self._cancel, callback_group=cb)
        self.reset_calls = 0
        self.create_service(Trigger, '/aruco_detector/reset', self._reset, callback_group=cb)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ids_pub = self.create_publisher(String, '/aruco/unique_ids', latched)
        self.ids_pub.publish(String(data=json.dumps({'ids': [3, 7]})))

    def _reset(self, req, resp):
        self.reset_calls += 1
        resp.success = True
        return resp

    def _cancel(self, gh):
        self.cancelled += 1
        return CancelResponse.ACCEPT

    def _run(self, gh, kind, key, result):
        self.log.append((kind, round(key, 2)))
        if key == -1 or key == 9.0:
            gh.abort()
            return result
        if key == -2:
            while not gh.is_cancel_requested:
                time.sleep(0.05)
            gh.canceled()
            return result
        t_end = time.time() + 0.3
        while time.time() < t_end:
            if gh.is_cancel_requested:
                gh.canceled()
                return result
            time.sleep(0.02)
        gh.succeed()
        return result

    def _nav(self, gh):
        return self._run(gh, 'nav', gh.request.pose.pose.position.x, NavigateToPose.Result())

    def _spin(self, gh):
        return self._run(gh, 'spin', gh.request.target_yaw, Spin.Result())


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Rig:
    def __init__(self, tmp_path, route_items, **params):
        route = tmp_path / 'route.yaml'
        route.write_text(json.dumps({'route': route_items}))
        self.tmp = tmp_path
        self.mock = MockNav()
        over = dict(route=str(route) if route_items is not None else '', results_dir=str(tmp_path / 'res'),
                    retry_delay_s=0.2, final_timeout_s=6.0, ids_settle_s=0.3, zero_cmd_count=4,
                    nav_server_wait_s=3.0, tick_hz=20.0)
        over.update(params)
        self.mm = MissionManager(parameter_overrides=[Parameter(k, value=v) for k, v in over.items()])
        self.h = Node('rig_helper')
        self.goal_pub = self.h.create_publisher(PoseStamped, '/goal_pose', 10)
        self.cmds, self.states = [], []
        self.h.create_subscription(Twist, '/cmd_vel', lambda m: self.cmds.append((m.linear.x, m.angular.z)), 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.h.create_subscription(String, '/mission/state', lambda m: self.states.append(json.loads(m.data)), latched)
        self.abort = self.h.create_client(Trigger, '/mission_manager/abort')
        self.ex = MultiThreadedExecutor(num_threads=4)
        for n in (self.mock, self.mm, self.h):
            self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()
        time.sleep(0.5)

    def goal(self, x, y=0.0):
        m = PoseStamped()
        m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.w = 1.0
        self.goal_pub.publish(m)

    def wait_state(self, states, timeout=40.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            if self.mm.state in states:
                return True
            time.sleep(0.05)
        return False

    def close(self):
        self.ex.shutdown()
        for n in (self.mock, self.mm, self.h):
            n.destroy_node()


@pytest.fixture
def make_rig(ros, tmp_path):
    rigs = []

    def make(route, **kw):
        r = Rig(tmp_path, route, **kw)
        rigs.append(r)
        return r
    yield make
    for r in rigs:
        r.close()


def result_of(rig):
    t_end = time.time() + 5.0      # the file is written ids_settle_s after DONE
    while True:
        files = []
        for root, _, fs in os.walk(str(rig.tmp / 'res')):
            files += [os.path.join(root, f) for f in fs if f == 'aruco_ids.json']
        if files or time.time() > t_end:
            break
        time.sleep(0.1)
    assert len(files) == 1, files
    return json.load(open(files[0]))


def test_full_route_order_skip_single_start_and_result(make_rig):
    route = [{'type': 'goto', 'x': 1, 'y': 0, 'name': 'A'},
             {'type': 'spin', 'angle': 2.0, 'name': 'S'},
             {'type': 'goto', 'x': -1, 'y': 0, 'retries': 1, 'name': 'B_fails'},
             {'type': 'goto', 'x': -2, 'y': 0, 'timeout_s': 1.0, 'retries': 0, 'name': 'C_hangs'},
             {'type': 'spin', 'angle': 9.0, 'retries': 0, 'name': 'S_fails'},
             {'type': 'wait', 'seconds': 0.2},
             {'type': 'goto', 'x': 2, 'y': 0, 'name': 'D'}]
    rig = make_rig(route)
    assert rig.mm.state == 'WAITING_GOAL'
    time.sleep(0.3)
    rig.goal(5.0, 1.0)
    time.sleep(1.0)
    rig.goal(8.0)                       # second goal while running: must be ignored
    assert rig.wait_state(('DONE',)), rig.mm.state
    time.sleep(0.6)
    nav = [k for kind, k in rig.mock.log if kind == 'nav']
    spin = [k for kind, k in rig.mock.log if kind == 'spin']
    assert nav == [1.0, -1.0, -1.0, -2.0, 2.0, 5.0], rig.mock.log
    assert spin == [2.0, 9.0]
    assert rig.mock.cancelled >= 1       # the hanging goal was cancelled on timeout
    assert rig.mock.reset_calls == 1     # single start, aruco reset once
    zeros = [c for c in rig.cmds if c == (0.0, 0.0)]
    assert len(zeros) >= 4 and all(c == (0.0, 0.0) for c in rig.cmds)
    res = result_of(rig)
    assert res['ids'] == [3, 7] and res['final_reached'] and res['state'] == 'DONE'
    results = {x['name']: x['result'] for x in res['items']}
    assert results['B_fails'] == 'skipped' and results['C_hangs'] == 'skipped'
    assert results['S_fails'] == 'skipped' and results['D'] == 'ok' and results['FINAL'] == 'ok'
    last = rig.states[-1]
    assert last['state'] == 'DONE' and last['unique_ids'] == [3, 7] and last['final_reached']
    assert any(s['state'] == 'RUNNING' for s in rig.states)


def test_empty_route_goes_straight_to_goal(make_rig):
    rig = make_rig(None)
    rig.goal(4.0)
    assert rig.wait_state(('DONE',))
    assert [k for _, k in rig.mock.log] == [4.0]
    assert result_of(rig)['final_reached']


def test_final_goal_failure_is_reported_not_fatal(make_rig):
    rig = make_rig([], final_timeout_s=4.0, final_retry_delay_s=0.4)
    rig.goal(-1.0)
    assert rig.wait_state(('DONE',))
    n = len([k for _, k in rig.mock.log if k == -1.0])
    assert n >= 4                                    # kept trying until the time budget was used up
    res = result_of(rig)
    assert not res['final_reached'] and res['ids'] == [3, 7]
    assert res['final']['final_result'] == 'failed' and len(res['final']['final_attempts']) == n


def test_abort_service_cancels_and_stops(make_rig):
    rig = make_rig([])
    rig.goal(-2.0)                       # hangs forever
    assert rig.wait_state(('RUNNING',))
    time.sleep(0.5)
    assert rig.abort.wait_for_service(2.0)
    fut = rig.abort.call_async(Trigger.Request())
    t_end = time.time() + 3
    while not fut.done() and time.time() < t_end:
        time.sleep(0.05)
    assert fut.result().success
    assert rig.mm.state == 'ABORTED'
    time.sleep(1.0)
    assert rig.mock.cancelled >= 1
    assert result_of(rig)['state'] == 'ABORTED'
    n = len(rig.mock.log)
    rig.goal(1.0)                        # no re-arm: ignored
    time.sleep(0.6)
    assert len(rig.mock.log) == n


def test_rearm_after_done(make_rig):
    rig = make_rig([], rearm_after_done=True)
    rig.goal(1.0)
    assert rig.wait_state(('DONE',))
    assert rig.wait_state(('WAITING_GOAL',))
    rig.goal(2.0)
    time.sleep(2.0)
    assert [k for _, k in rig.mock.log] == [1.0, 2.0]


def test_final_abort_near_goal_via_tf_fixes_heading(make_rig):
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster
    rig = make_rig([], final_timeout_s=10.0, final_retry_delay_s=0.4)
    br = TransformBroadcaster(rig.h)
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'base_link'
    tf.transform.translation.x, tf.transform.translation.y = -1.1, 0.1   # 0.14 m from the goal (-1, 0)
    tf.transform.rotation.z, tf.transform.rotation.w = 0.7071, 0.7071     # yaw +90 deg, goal yaw 0
    rig.h.create_timer(0.05, lambda: (setattr(tf.header, 'stamp', rig.h.get_clock().now().to_msg()),
                                      br.sendTransform(tf)))
    time.sleep(0.5)
    rig.goal(-1.0)                          # mock aborts this goal immediately
    assert rig.wait_state(('DONE',))
    log = rig.mock.log
    assert log[0] == ('nav', -1.0) and log[1][0] == 'spin' and abs(log[1][1] + 1.57) < 0.02
    res = result_of(rig)
    assert res['final']['final_result'] == 'position_ok_heading_fixed' and res['final_reached']
    assert res['final']['final_attempts'][0]['dist_m'] == 0.14
    assert rig.states[-1]['final_result'] == 'position_ok_heading_fixed'
