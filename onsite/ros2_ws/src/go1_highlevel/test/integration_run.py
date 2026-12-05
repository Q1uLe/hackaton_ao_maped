#!/usr/bin/env python3
"""End-to-end run: driver + fake robot + scripted /cmd_vel (needs ROS 2 and the installed package).

Usage (inside the dev container, after colcon build + source install/setup.bash):
    python3 integration_run.py [--out /runs] [--only s3,s7]
Prints PASS/FAIL per check, writes <out>/integration_results.json, exit code 1 on any FAIL.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

PORT, LPORT = 18082, 18090
RESULTS = []
METRICS = {}


def check(name, ok, detail=''):
    RESULTS.append({'check': name, 'ok': bool(ok), 'detail': str(detail)})
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)


class Probe(Node):
    def __init__(self):
        super().__init__('integration_probe')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom = None
        self.n_odom = 0
        self.imu = None
        self.status = None
        self.tf = None
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(Imu, '/imu/data', lambda m: setattr(self, 'imu', m), 10)
        self.create_subscription(String, '/highlevel/status', self._status, 10)
        self.create_subscription(TFMessage, '/tf', self._tf, 10)

    def _odom(self, m):
        self.odom = m
        self.n_odom += 1

    def _status(self, m):
        self.status = json.loads(m.data)

    def _tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_link':
                self.tf = t

    def spin(self, secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def drive(self, vx=0.0, vy=0.0, wz=0.0, secs=1.0, hz=20.0):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            m = Twist()
            m.linear.x, m.linear.y, m.angular.z = vx, vy, wz
            self.pub.publish(m)
            self.spin(1.0 / hz)

    def wait(self, cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(0.05)
            if cond():
                return True
        return False

    def pose(self):
        o = self.odom
        p = o.pose.pose
        return (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))


class Scenario:
    def __init__(self, name, out, probe, fake_args=(), driver_params=None):
        self.name, self.out, self.probe = name, out, probe
        self.truth_file = f'/tmp/hl_{name}_truth.json'   # local fs: /runs may be a slow NTFS mount
        self.fake_args = list(fake_args)
        self.params = {'robot_ip': '127.0.0.1', 'robot_port': PORT, 'local_ip': '127.0.0.1',
                       'local_port': LPORT, 'start_stand_duration': 1.0, 'idle_stand_delay': 1.0,
                       'cmd_timeout': 0.5}
        self.params.update(driver_params or {})

    def __enter__(self):
        print(f'--- scenario {self.name}', flush=True)
        for f in (self.truth_file,):
            if os.path.exists(f):
                os.remove(f)
        self.fake = subprocess.Popen(
            ['fake_legged_sport_exe', '--port', str(PORT), '--bind', '127.0.0.1',
             '--truth-file', self.truth_file] + self.fake_args,
            stdout=open(os.path.join(self.out, f'{self.name}_fake.log'), 'w'), stderr=subprocess.STDOUT)
        time.sleep(0.5)
        self.drv_log = open(os.path.join(self.out, f'{self.name}_driver.log'), 'w')
        args = ['go1_highlevel_driver_exe', '--ros-args']
        for k, v in self.params.items():
            if isinstance(v, bool):
                v = 'true' if v else 'false'
            args += ['-p', f'{k}:={v}']
        self.driver = subprocess.Popen(args, stdout=self.drv_log, stderr=subprocess.STDOUT)
        self.probe.odom = self.probe.status = self.probe.tf = None
        return self

    def truth(self):
        for _ in range(40):                  # wait for a fresh truth file (written at 10 Hz)
            time.sleep(0.05)
            try:
                with open(self.truth_file) as f:
                    t = json.load(f)
                if time.time() - t['time'] < 0.25:
                    return t
            except (OSError, ValueError):
                pass
        raise RuntimeError('fake robot truth file is stale')

    def cpu_seconds(self):
        with open(f'/proc/{self.driver.pid}/stat') as f:
            parts = f.read().rsplit(')', 1)[1].split()
        return (int(parts[11]) + int(parts[12])) / os.sysconf('SC_CLK_TCK')

    def __exit__(self, *a):
        for p in (self.driver, self.fake):
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in (self.driver, self.fake):
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()


def ang_diff(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def wait_stand(sc, p):
    return p.wait(lambda: p.status and p.status.get('driver_state') == 'stand'
                  and p.status.get('mode') == 1, 6.0)


def s1_disabled_passive(out, p):
    with Scenario('s1_disabled_passive', out, p, ['--stream-to', f'127.0.0.1:{LPORT}'],
                  {'enable_motion': False}) as sc:
        p.spin(1.0)
        p.drive(vx=0.3, secs=2.0)
        t = sc.truth()
        check('s1 no HighCmd frame sent with enable_motion=false', t['frames'] == 0, f"frames={t['frames']}")
        check('s1 odom is published from passive telemetry', p.n_odom > 20, f'n_odom={p.n_odom}')
        check('s1 robot did not move', abs(t['x']) < 1e-6)
        check('s1 status says disabled', p.status and not p.status['motion_enabled'], p.status)
        check('s1 imu published', p.imu is not None)


def s2_disabled_request(out, p):
    with Scenario('s2_disabled_request', out, p, [], {'enable_motion': False, 'request_telemetry': True}) as sc:
        p.spin(0.5)
        p.drive(vx=0.3, secs=2.0)
        t = sc.truth()
        check('s2 only neutral (mode 0) frames are sent', t['frames'] > 3 and set(t['mode_hist']) == {'0'},
              f"hist={t['mode_hist']}")
        check('s2 odom published', p.n_odom > 20)
        check('s2 robot did not move', abs(t['x']) < 1e-6)


def run_walk(sc, p, tag, tol_xy=0.06):
    check(f'{tag} start sequence reaches FORCE_STAND', wait_stand(sc, p), p.status)
    x0, y0, yaw0 = p.pose()
    check(f'{tag} odom starts at (0,0,0) although the robot frame is offset/rotated',
          abs(x0) < 0.01 and abs(y0) < 0.01 and abs(yaw0) < 0.01, (x0, y0, yaw0))
    t0 = sc.truth()
    check(f'{tag} neutral frame (mode 0) sent first', t0['mode_hist'].get('0', 0) >= 1, t0['mode_hist'])
    check(f'{tag} no VEL_WALK during start', t0['mode_hist'].get('2', 0) == 0, t0['mode_hist'])
    cpu0, w0, f0 = sc.cpu_seconds(), time.monotonic(), sc.truth()['frames']
    p.drive(vx=0.25, secs=3.0)
    cpu1, w1, f1 = sc.cpu_seconds(), time.monotonic(), sc.truth()['frames']
    METRICS[f'{tag}_cpu_percent_walking'] = round(100 * (cpu1 - cpu0) / (w1 - w0), 1)
    METRICS[f'{tag}_achieved_send_hz'] = round((f1 - f0) / (w1 - w0), 1)
    p.drive(vx=0.2, wz=0.4, secs=2.0)
    p.drive(secs=0.3)
    t = sc.truth()
    check(f'{tag} robot walked forward', t['x'] > 0.5, f"truth x={t['x']:.3f}")
    ox, oy, oyaw = p.pose()
    check(f'{tag} /odom matches ground truth', abs(ox - t['x']) < tol_xy and abs(oy - t['y']) < tol_xy
          and ang_diff(oyaw, t['yaw']) < 0.06,
          f"odom=({ox:.3f},{oy:.3f},{oyaw:.3f}) truth=({t['x']:.3f},{t['y']:.3f},{t['yaw']:.3f})")
    tf = p.tf
    check(f'{tag} TF odom->base_link published', tf is not None)
    if tf is not None:
        check(f'{tag} TF agrees with /odom', abs(tf.transform.translation.x - ox) < 0.1
              and abs(tf.transform.translation.y - oy) < 0.1)
    return t


def s3_walk_position(out, p):
    with Scenario('s3_walk_position', out, p, ['--pos0', '2', '1', '--yaw0', '0.5'],
                  {'enable_motion': True, 'odom_source': 'position'}) as sc:
        t = run_walk(sc, p, 's3')
        # first frame of odom: check zero start in a separate scenario (s4); here: stop on timeout
        p.drive(vx=0.25, wz=0.3, secs=1.0)
        p.spin(1.2)                          # publisher goes silent: watchdog (0.5 s) + model lag
        t = sc.truth()
        check('s3 stops after cmd_vel timeout', abs(t['vx']) < 0.02 and abs(t['wz']) < 0.02
              and p.status['cmd_timed_out'], f"v=({t['vx']:.3f},{t['wz']:.3f})")
        nz = [f for f in t['last_frames'] if f[0] == 2]
        check('s3 last VEL_WALK frames have zero velocity', nz and all(abs(x) < 1e-6 for x in nz[-1][2:]),
              nz[-1:] if nz else 'none')
        p.spin(1.0)
        t = sc.truth()
        check('s3 returns to FORCE_STAND after idle_stand_delay', t['mode'] == 1, f"mode={t['mode']}")
        check('s3 status mode/gait/battery/foot_force reported',
              p.status and p.status.get('battery_soc') == 80 and p.status.get('foot_force') == [25] * 4,
              p.status)
        # shutdown while walking
        p.drive(vx=0.25, secs=1.0)
        sc.driver.send_signal(signal.SIGINT)
        sc.driver.wait(timeout=5)
        time.sleep(0.3)
        t = sc.truth()
        check('s3 on SIGINT: zero velocity, then FORCE_STAND', t['mode'] == 1 and abs(t['vx']) < 0.15
              and t['last_frames'][-1][0] == 1, t['last_frames'][-3:])


def s4_integrate_world(out, p):
    with Scenario('s4_integrate_world', out, p, ['--velocity-frame', 'world', '--pos0', '-4', '3', '--yaw0', '1.2'],
                  {'enable_motion': True, 'odom_source': 'integrate', 'velocity_frame': 'world'}) as sc:
        # first odom sample must be the origin even with a rotated, offset robot frame
        wait_stand(sc, p)
        x, y, yaw = p.pose()
        check('s4 odom starts at (0,0,0) with offset/rotated robot frame',
              abs(x) < 0.01 and abs(y) < 0.01 and abs(yaw) < 0.01, (x, y, yaw))
        run_walk(sc, p, 's4', tol_xy=0.10)


def s5_min_speed(out, p):
    for lift, tag in ((0.0, 'off'), (0.15, 'on')):
        with Scenario(f's5_min_speed_{tag}', out, p, [],
                      {'enable_motion': True, 'min_linear_speed': lift}) as sc:
            wait_stand(sc, p)
            p.drive(vx=0.05, secs=2.0)       # fake needs >= 0.1 m/s to start
            t = sc.truth()
            if lift == 0.0:
                check('s5 minimum speed off: 0.05 m/s does not start the gait', abs(t['x']) < 0.01, f"x={t['x']:.3f}")
            else:
                check('s5 minimum speed on: 0.05 m/s is lifted and the robot walks',
                      t['x'] > 0.10 and abs(t['max_cmd'][0] - 0.15) < 0.01,
                      f"x={t['x']:.3f} max_cmd={t['max_cmd'][0]:.3f}")
            p.drive(wz=0.05, secs=1.5)
            if lift > 0:
                t2 = sc.truth()
                check('s5 in-place turn 0.05 rad/s lifted to min_angular_speed',
                      abs(t2['max_cmd'][2] - 0.3) < 0.01, f"max wz={t2['max_cmd'][2]:.3f}")


def s6_services(out, p):
    with Scenario('s6_services', out, p, ['--stream-to', f'127.0.0.1:{LPORT}'], {'enable_motion': False}) as sc:
        def call(name):
            return subprocess.run(['ros2', 'service', 'call', f'/go1_highlevel_driver/{name}',
                                   'std_srvs/srv/Trigger'], capture_output=True, text=True, timeout=20).stdout
        out_su = call('stand_up')
        check('s6 stand_up refused while disabled', 'success=False' in out_su, out_su[-120:])
        check('s6 enable service', 'success=True' in call('enable'))
        check('s6 reaches stand', wait_stand(sc, p), p.status)
        p.drive(vx=0.25, secs=1.5)
        check('s6 walks after service enable', sc.truth()['x'] > 0.1)
        check('s6 stand_down', 'success=True' in call('stand_down'))
        p.spin(0.6)
        x_before = sc.truth()['x']
        p.drive(vx=0.25, secs=1.0)
        t = sc.truth()
        check('s6 commands ignored while down', t['mode'] == 5 and abs(t['x'] - x_before) < 0.05, f"mode={t['mode']}")
        check('s6 stand_up', 'success=True' in call('stand_up'))
        p.spin(3.5)
        check('s6 stands again (FORCE_STAND)', sc.truth()['mode'] == 1 and sc.truth()['standing'])
        check('s6 disable service stops sending', 'success=True' in call('disable'))
        p.spin(1.0)
        f_a = sc.truth()['frames']
        p.spin(0.5)
        check('s6 no frames after disable', sc.truth()['frames'] == f_a)


def s7_cpu(out, p):
    for hz in (500, 250, 100):
        with Scenario(f's7_cpu_{hz}', out, p, [], {'enable_motion': True, 'send_rate_hz': float(hz)}) as sc:
            wait_stand(sc, p)
            p.drive(vx=0.2, secs=1.0)
            cpu0, w0, f0 = sc.cpu_seconds(), time.monotonic(), sc.truth()['frames']
            p.drive(vx=0.2, wz=0.1, secs=8.0)
            cpu1, w1, f1 = sc.cpu_seconds(), time.monotonic(), sc.truth()['frames']
            METRICS[f'send_{hz}hz_driver_cpu_percent'] = round(100 * (cpu1 - cpu0) / (w1 - w0), 1)
            METRICS[f'send_{hz}hz_achieved_hz'] = round((f1 - f0) / (w1 - w0), 1)
            print(f"    send_rate {hz}: cpu {METRICS[f'send_{hz}hz_driver_cpu_percent']}% of 1 core, "
                  f"achieved {METRICS[f'send_{hz}hz_achieved_hz']} Hz", flush=True)


SCENARIOS = {'s1': s1_disabled_passive, 's2': s2_disabled_request, 's3': s3_walk_position,
             's4': s4_integrate_world, 's5': s5_min_speed, 's6': s6_services, 's7': s7_cpu}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/runs')
    ap.add_argument('--only', default='')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    # resolve installed executables
    prefix = subprocess.check_output(['ros2', 'pkg', 'prefix', 'go1_highlevel'], text=True).strip()
    libdir = os.path.join(prefix, 'lib', 'go1_highlevel')
    os.environ['PATH'] = libdir + os.pathsep + os.environ['PATH']
    for n in ('fake_legged_sport', 'go1_highlevel_driver'):
        link = os.path.join('/tmp', n + '_exe')
        if os.path.lexists(link):
            os.remove(link)
        os.symlink(os.path.join(libdir, n), link)
    os.environ['PATH'] = '/tmp' + os.pathsep + os.environ['PATH']
    rclpy.init()
    p = Probe()
    names = a.only.split(',') if a.only else list(SCENARIOS)
    for n in names:
        SCENARIOS[n](a.out, p)
    with open(os.path.join(a.out, 'integration_results.json'), 'w') as f:
        json.dump({'results': RESULTS, 'metrics': METRICS}, f, indent=1)
    print('METRICS', json.dumps(METRICS))
    bad = [r for r in RESULTS if not r['ok']]
    print(f'{len(RESULTS) - len(bad)}/{len(RESULTS)} checks passed')
    p.destroy_node()
    rclpy.shutdown()
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
