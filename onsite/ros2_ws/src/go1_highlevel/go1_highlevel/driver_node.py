#!/usr/bin/env python3
"""ROS 2 driver of the stock Unitree Go1 gait: /cmd_vel -> HighCmd, HighState -> /odom, TF, /imu/data."""
import json
import math
import signal
import threading
import time

import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .odom import OdomEstimator
from .protocol import CmdEncoder, StateDecoder, UdpLink, yaw_from_quat_wxyz
from .shaping import (Frame, GAIT_IDLE, MODE_IDLE, Sequencer, SequencerConfig,
                      Shaper, ShaperConfig)

DEFAULTS = {
    # network
    'robot_ip': '192.168.123.161', 'robot_port': 8082,
    'local_ip': '', 'local_port': 8090,
    # safety / enabling
    'enable_motion': False, 'request_telemetry': False, 'telemetry_request_hz': 5.0,
    'cmd_timeout': 0.5,
    # sending
    'send_rate_hz': 250.0,
    # mode logic
    'start_stand_duration': 3.0, 'stand_up_duration': 3.0, 'idle_stand_delay': 2.0,
    'shutdown_time': 0.2,
    # limits / shaping
    'max_vx': 0.35, 'max_vy': 0.25, 'max_wz': 0.7,
    'max_accel_linear': 1.0, 'max_accel_angular': 2.0,
    'min_linear_speed': 0.15, 'min_angular_speed': 0.3,
    'cmd_scale_linear': 1.0, 'cmd_scale_angular': 1.0,
    # topics / frames
    'cmd_vel_topic': '/cmd_vel', 'odom_topic': '/odom', 'imu_topic': '/imu/data',
    'status_topic': '/highlevel/status',
    'odom_frame': 'odom', 'base_frame': 'base_link', 'imu_frame': 'base_link',
    'publish_tf': True,
    # telemetry
    'odom_source': 'position', 'velocity_frame': 'body', 'zero_odom_at_start': True,
    'publish_rate_hz': 50.0, 'status_rate_hz': 2.0, 'telemetry_timeout': 1.0,
    'state_parse_rate_hz': 100.0,
    'pose_cov_xy': 0.02, 'pose_cov_yaw': 0.02, 'twist_cov_lin': 0.01, 'twist_cov_ang': 0.02,
}
LIVE_SHAPER = {'max_vx', 'max_vy', 'max_wz', 'max_accel_linear', 'max_accel_angular',
               'min_linear_speed', 'min_angular_speed'}


class HighLevelDriver(Node):
    def __init__(self):
        super().__init__('go1_highlevel_driver')
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        P = lambda k: self.get_parameter(k).value  # noqa: E731
        self._P = P

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._cmd = None            # raw (vx, vy, wz)
        self._cmd_stamp = 0.0
        self._timed_out = True
        self._pending = []          # requests for the sender thread
        self._tx = 0
        self._rx = 0
        self._rx_bad = 0
        self._last_shaped = (0.0, 0.0, 0.0)
        self._last_parse = 0.0
        self._state = None          # latest decoded telemetry (dict) + 't'
        self._pose = None

        self._shaper = Shaper(self._shaper_cfg())
        self._seq = Sequencer(SequencerConfig(
            P('start_stand_duration'), P('stand_up_duration'), P('idle_stand_delay'),
            P('shutdown_time')))
        self._enc = CmdEncoder(P('cmd_scale_linear'), P('cmd_scale_angular'))
        self._dec = StateDecoder()
        self._odom = OdomEstimator(P('odom_source'), P('velocity_frame'), P('zero_odom_at_start'))
        self._link = UdpLink(P('robot_ip'), P('robot_port'), P('local_ip'), P('local_port'),
                             lambda m: self.get_logger().warn(m))

        self._odom_pub = self.create_publisher(Odometry, P('odom_topic'), 10)
        self._imu_pub = self.create_publisher(Imu, P('imu_topic'), 10)
        self._status_pub = self.create_publisher(String, P('status_topic'), 10)
        self._tf = TransformBroadcaster(self) if P('publish_tf') else None
        self.create_subscription(Twist, P('cmd_vel_topic'), self._on_cmd_vel, 10)
        self.create_service(Trigger, '~/enable', self._srv_enable)
        self.create_service(Trigger, '~/disable', self._srv_disable)
        self.create_service(Trigger, '~/stand_up', self._srv_stand_up)
        self.create_service(Trigger, '~/stand_down', self._srv_stand_down)
        self.add_on_set_parameters_callback(self._on_params)
        self.create_timer(1.0 / P('publish_rate_hz'), self._publish)
        self.create_timer(1.0 / P('status_rate_hz'), self._publish_status)

        self._enabled = False
        if P('enable_motion'):
            self._request('enable')
        else:
            self.get_logger().info('enable_motion=false: telemetry only, no motion commands are sent')
        self._threads = [threading.Thread(target=self._sender_loop, name='sender', daemon=True),
                         threading.Thread(target=self._recv_loop, name='receiver', daemon=True)]
        for t in self._threads:
            t.start()
        self.get_logger().info(
            f"Driver up: robot {P('robot_ip')}:{P('robot_port')}, send {P('send_rate_hz')} Hz, "
            f"odom_source={P('odom_source')}, tf={P('publish_tf')}")

    # ------------------------------------------------------------------ params
    def _shaper_cfg(self, over=None):
        g = (lambda k: over[k] if over and k in over else self._P(k))
        return ShaperConfig(g('max_vx'), g('max_vy'), g('max_wz'), g('max_accel_linear'),
                            g('max_accel_angular'), g('min_linear_speed'), g('min_angular_speed'))

    def _on_params(self, params):
        over = {p.name: p.value for p in params}
        try:
            for k in LIVE_SHAPER & over.keys():
                if float(over[k]) < 0.0:
                    return SetParametersResult(successful=False, reason=f'{k} must be >= 0')
            if LIVE_SHAPER & over.keys():
                self._shaper.cfg = self._shaper_cfg(over)
            if 'cmd_timeout' in over and float(over['cmd_timeout']) <= 0.0:
                return SetParametersResult(successful=False, reason='cmd_timeout must be > 0')
            if 'idle_stand_delay' in over:
                self._seq.cfg.idle_stand_delay = float(over['idle_stand_delay'])
            for k in ('cmd_scale_linear', 'cmd_scale_angular'):
                if k in over and float(over[k]) <= 0.0:
                    return SetParametersResult(successful=False, reason=f'{k} must be > 0')
            if 'cmd_scale_linear' in over:
                self._enc.scale_linear = float(over['cmd_scale_linear'])
            if 'cmd_scale_angular' in over:
                self._enc.scale_angular = float(over['cmd_scale_angular'])
            if 'enable_motion' in over:
                self._request('enable' if over['enable_motion'] else 'disable')
        except (TypeError, ValueError) as e:
            return SetParametersResult(successful=False, reason=str(e))
        return SetParametersResult(successful=True)

    def _request(self, what):
        with self._lock:
            self._pending.append(what)

    # ---------------------------------------------------------------- services
    def _set_enable(self, value: bool):
        self.set_parameters([Parameter('enable_motion', Parameter.Type.BOOL, value)])

    def _srv_enable(self, req, resp):
        self._set_enable(True)
        resp.success, resp.message = True, 'enabling: neutral frame, then FORCE_STAND'
        return resp

    def _srv_disable(self, req, resp):
        self._set_enable(False)
        resp.success, resp.message = True, 'disabling: zero velocity, FORCE_STAND, stop sending'
        return resp

    def _srv_motion(self, resp, what, text):
        if not self._P('enable_motion'):
            resp.success, resp.message = False, 'enable_motion is false'
        else:
            self._request(what)
            resp.success, resp.message = True, text
        return resp

    def _srv_stand_up(self, req, resp):
        return self._srv_motion(resp, 'stand_up', 'STAND_UP, then FORCE_STAND')

    def _srv_stand_down(self, req, resp):
        return self._srv_motion(resp, 'stand_down', 'STAND_DOWN (velocity commands ignored)')

    # ----------------------------------------------------------------- cmd_vel
    def _on_cmd_vel(self, msg: Twist):
        v = (msg.linear.x, msg.linear.y, msg.angular.z)
        with self._lock:
            self._cmd = v
            self._cmd_stamp = time.monotonic()

    # ------------------------------------------------------------ sender thread
    def _compute_frame(self, now, dt):
        with self._lock:
            pending, self._pending = self._pending, []
            cmd, stamp = self._cmd, self._cmd_stamp
        for r in pending:
            self.get_logger().info(f'request: {r}')
            if r == 'enable':
                self._seq.enable(now)
            elif r == 'disable':
                self._seq.disable(now)
            elif r == 'stand_up':
                self._seq.stand_up(now)
            elif r == 'stand_down':
                self._seq.stand_down(now)
        seq = self._seq
        raw = (0.0, 0.0, 0.0)
        if seq.accepts_motion:
            if cmd is not None and now - stamp <= self._P('cmd_timeout'):
                raw = cmd
                self._timed_out = False
            else:
                if not self._timed_out and cmd is not None:
                    self.get_logger().warn('cmd_vel timeout: stopping')
                self._timed_out = True
                self._shaper.reset()      # watchdog stop is immediate, no ramp
        else:
            self._shaper.reset()
        shaped = self._shaper.step(raw, dt)
        self._last_shaped = shaped
        before = seq.state
        frame = seq.update(now, shaped)
        if seq.state != before:
            self.get_logger().info(f'mode sequence: {before} -> {seq.state}')
        self._enabled = seq.state not in (Sequencer.DISABLED, Sequencer.STOPPING)
        return frame

    def _transmit(self, frame):
        if self._link.send(self._enc.encode(frame)):
            self._tx += 1

    def _sender_loop(self):
        period = 1.0 / float(self._P('send_rate_hz'))
        next_t = last = time.monotonic()
        last_req = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            frame = self._compute_frame(now, now - last)
            last = now
            if frame is not None:
                self._transmit(frame)
            elif self._P('request_telemetry') and now - last_req >= 1.0 / self._P('telemetry_request_hz'):
                last_req = now
                self._transmit(Frame(MODE_IDLE, GAIT_IDLE))   # neutral frame, asks for HighState
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.monotonic()

    # ---------------------------------------------------------- receiver thread
    def _recv_loop(self):
        parse_period = 1.0 / float(self._P('state_parse_rate_hz'))
        while not self._stop.is_set():
            self._link.ensure()
            pkt = self._link.recv()
            if pkt is None:
                continue
            self._rx += 1
            if not StateDecoder.valid(pkt):
                self._rx_bad += 1
                continue
            now = time.monotonic()
            if now - self._last_parse < parse_period:
                continue
            self._last_parse = now
            try:
                st = self._dec.decode(pkt)
                yaw = yaw_from_quat_wxyz(st['quat'])
                if yaw is None:
                    yaw = st['rpy'][2]
                if not all(math.isfinite(x) for x in (*st['position'], *st['velocity'], yaw)):
                    raise ValueError('non-finite telemetry')
                with self._lock:
                    self._odom.update(now, st['position'][:2], st['velocity'][:2], yaw,
                                      st['yaw_speed'])
                    o = self._odom
                    self._pose = (o.x, o.y, o.yaw, o.vx, o.vy, o.wz)
                    st['t'] = now
                    self._state = st
            except Exception as e:  # keep running on any decoding problem
                self._rx_bad += 1
                self.get_logger().warn(f'bad HighState frame: {e}', throttle_duration_sec=5.0)

    # --------------------------------------------------------------- publishers
    def _fresh_state(self):
        with self._lock:
            st, pose = self._state, self._pose
        if st is None:
            self.get_logger().warn('no HighState received yet (check network / robot state)',
                                   throttle_duration_sec=5.0)
            return None, None
        if time.monotonic() - st['t'] > self._P('telemetry_timeout'):
            self.get_logger().warn('HighState telemetry is stale', throttle_duration_sec=5.0)
            return None, None
        return st, pose

    def _publish(self):
        st, pose = self._fresh_state()
        if st is None:
            return
        P = self._P
        stamp = self.get_clock().now().to_msg()
        x, y, yaw, vx, vy, wz = pose
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = P('odom_frame')
        od.child_frame_id = P('base_frame')
        od.pose.pose.position.x, od.pose.pose.position.y = x, y
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.angular.z = vx, vy, wz
        pc, pw, tl, ta = P('pose_cov_xy'), P('pose_cov_yaw'), P('twist_cov_lin'), P('twist_cov_ang')
        big = 1e3
        od.pose.covariance[0::7] = [pc, pc, big, big, big, pw]
        od.twist.covariance[0::7] = [tl, tl, big, big, big, ta]
        self._odom_pub.publish(od)

        if self._tf is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = P('odom_frame')
            t.child_frame_id = P('base_frame')
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self._tf.sendTransform(t)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = P('imu_frame')
        w, qx, qy, qz_i = st['quat']
        if math.sqrt(w * w + qx * qx + qy * qy + qz_i * qz_i) > 0.5:
            imu.orientation.w, imu.orientation.x = w, qx
            imu.orientation.y, imu.orientation.z = qy, qz_i
            imu.orientation_covariance[0::4] = [0.01, 0.01, 0.02]
        else:
            imu.orientation.w = 1.0
            imu.orientation_covariance[0] = -1.0
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = st['gyro']
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = st['accel']
        imu.angular_velocity_covariance[0::4] = [0.005] * 3
        imu.linear_acceleration_covariance[0::4] = [0.1] * 3
        self._imu_pub.publish(imu)

    def _publish_status(self):
        with self._lock:
            st = self._state
        now = time.monotonic()
        s = {
            'driver_state': self._seq.state,
            'motion_enabled': self._enabled,
            'cmd_age_s': round(now - self._cmd_stamp, 2) if self._cmd is not None else None,
            'cmd_timed_out': self._timed_out,
            'sent_vel': [round(v, 3) for v in self._last_shaped],
            'tx_frames': self._tx, 'rx_frames': self._rx, 'rx_bad': self._rx_bad,
            'socket_errors': self._link.errors,
            'telemetry_age_s': round(now - st['t'], 2) if st else None,
        }
        if st:
            s.update({'mode': st['mode'], 'gait': st['gait'], 'foot_force': st['foot_force'],
                      'battery_soc': st['soc'], 'bms_current_ma': st['bms_current_ma'],
                      'bms_status': st['bms_status']})
        self._status_pub.publish(String(data=json.dumps(s)))

    # ----------------------------------------------------------------- shutdown
    def shutdown(self):
        """Stop motion safely: zero velocity frames, FORCE_STAND, then stop threads."""
        if self._stop.is_set():
            return
        self._request('disable')
        deadline = time.monotonic() + 4 * float(self._P('shutdown_time')) + 0.5
        time.sleep(0.05)
        while self._seq.state != Sequencer.DISABLED and time.monotonic() < deadline:
            time.sleep(0.01)
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)
        self._link.close()


def main(args=None):
    rclpy.init(args=args)
    node = HighLevelDriver()

    def _on_sigterm(*_):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _on_sigterm)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
