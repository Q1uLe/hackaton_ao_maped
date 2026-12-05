"""Lightweight 2D Go1 simulator (tests only, never on the robot).

Replaces the stock-gait driver + lidar: /cmd_vel in; /odom, TF odom->base_link,
/scan_raw (frame laser), /clock, ground truth and collision metrics out.

Gait model: holonomic (vx, vy, wz), first-order lag + acceleration limits, and a
walking threshold: if the commanded linear speed is below `min_linear_speed` and
the yaw rate below `min_angular_speed`, the gait does not start (target = 0).
Collision: the contract footprint box is checked against all obstacle boundaries;
a step that would penetrate is rejected (robot stays), and every continuous
contact counts as one collision episode.
"""

import json
import math
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float32, Int32, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .world import World


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def stamp_of(t):
    ns = int(round(t * 1e9))
    msg = TimeMsg()
    msg.sec = ns // 1000000000
    msg.nanosec = ns % 1000000000
    return msg


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


class FakeSim(Node):

    def __init__(self):
        # The simulator owns time: it always runs on the wall clock itself.
        super().__init__('fake_sim', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, False)])
        p = self.declare_parameter
        world_file = p('world', '').value
        layout = p('layout', 'training').value
        self.seed = int(p('seed', 0).value)
        self.world = World.from_file(world_file, layout, self.seed)
        start = [float(p('start_x', 9999.0).value), float(p('start_y', 0.0).value),
                 float(p('start_yaw', 0.0).value)]
        if start[0] > 9000.0:
            start = [float(v) for v in self.world.data.get('start', [0.0, 0.0, 0.0])]
        self.physics_hz = float(p('physics_hz', 50.0).value)
        self.rtf = float(p('real_time_factor', 1.0).value)
        self.publish_clock = bool(p('publish_clock', True).value)
        self.footprint = list(p('footprint', [-0.33, 0.38, -0.17, 0.17]).value)
        # gait
        self.min_lin = float(p('min_linear_speed', 0.10).value)
        self.min_ang = float(p('min_angular_speed', 0.15).value)
        self.tau = float(p('gait_time_constant', 0.25).value)
        self.acc_lin = float(p('max_linear_accel', 0.8).value)
        self.acc_ang = float(p('max_angular_accel', 2.0).value)
        self.max_lin = float(p('max_linear_speed', 0.6).value)
        self.max_ang = float(p('max_angular_speed', 1.0).value)
        self.cmd_timeout = float(p('cmd_timeout', 0.5).value)
        # harder gait (sim.launch hard:=true): command latency and a periodic body sway
        # (yaw and lateral oscillation at the step frequency, like a trotting quadruped)
        self.cmd_delay = float(p('cmd_delay', 0.0).value)            # s
        self.sway_yaw = float(p('sway_yaw', 0.0).value)              # rad amplitude
        self.sway_y = float(p('sway_lateral', 0.0).value)            # m amplitude
        self.sway_hz = float(p('sway_hz', 1.8).value)
        self.cmd_queue = []
        # lidar
        self.laser = list(p('laser_pose', [0.10, 0.0, 0.0]).value)   # x, y, yaw in base_link
        self.laser_z = float(p('laser_z', 0.15).value)
        self.scan_hz = float(p('scan_hz', 10.0).value)
        self.beams = int(p('scan_beams', 450).value)
        self.range_min = float(p('range_min', 0.02).value)
        self.range_max = float(p('range_max', 12.0).value)
        self.range_noise = float(p('range_noise', 0.01).value)
        self.dropout = float(p('dropout', 0.01).value)
        # self-occlusion: flat list [a0, a1, a0, a1, ...] in degrees, laser frame
        occ = list(p('occlusion_sectors_deg', [150.0, 210.0]).value)
        self.occ = [(math.radians(occ[i]), math.radians(occ[i + 1]))
                    for i in range(0, len(occ) - 1, 2)]
        self.occ_range = float(p('occlusion_range', 0.12).value)
        # odometry drift
        self.odom_scale = [float(v) for v in p('odom_scale', [1.0, 1.0, 1.0]).value]
        self.yaw_bias = float(p('odom_yaw_bias', 0.0).value)       # rad/s
        self.lin_noise = float(p('odom_lin_noise', 0.0).value)     # m/s std
        self.yaw_noise = float(p('odom_yaw_noise', 0.0).value)     # rad/s std
        self.publish_laser_tf = bool(p('publish_laser_tf', True).value)
        # legged odometry output: odom_tf:=false + odom_topic:=odom_driver when another
        # odometry (go1_nav lidar_odom) owns /odom and odom->base_link (driver publish_tf:=false)
        self.publish_odom_tf = bool(p('publish_odom_tf', True).value)
        odom_topic = p('odom_topic', 'odom').value
        # IMU like the stock driver (/imu/data from HighState): GT attitude + slow yaw drift
        self.publish_imu = bool(p('publish_imu', True).value)
        self.imu_yaw_drift = float(p('imu_yaw_drift', 0.0003).value)   # rad/s (~1 deg/min)
        self.imu_noise = float(p('imu_yaw_noise', 0.002).value)        # rad std
        self.rng = np.random.default_rng(self.seed + 1000)

        # state
        self.t = 0.0
        self.x, self.y, self.yaw = [float(v) for v in start]
        self.v = np.zeros(3)          # body-frame actual velocity
        self.cmd = np.zeros(3)
        self.cmd_time = -1e9
        self.ox = self.oy = self.oyaw = 0.0   # odom pose
        self.collisions = 0
        self.in_contact = False
        self.contact_steps = 0
        self.min_clear = math.inf
        self.clear = self.world.clearance(self.x, self.y, self.yaw, self.footprint)
        self.distance = 0.0
        self.lock = threading.Lock()

        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.scan_pub = self.create_publisher(LaserScan, 'scan_raw', qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, odom_topic, 20)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 20)
        self.gt_pub = self.create_publisher(Odometry, 'sim/ground_truth', 20)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.count_pub = self.create_publisher(Int32, 'sim/collisions', latched)
        self.contact_pub = self.create_publisher(Bool, 'sim/in_collision', 10)
        self.clear_pub = self.create_publisher(Float32, 'sim/min_clearance', 10)
        self.status_pub = self.create_publisher(String, 'sim/status', 10)
        self.world_pub = self.create_publisher(String, 'sim/world', latched)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)

        world_desc = dict(file=world_file, layout=layout, seed=self.seed,
                          movable=self.world.movable, markers=self.world.markers)
        self.world_pub.publish(String(data=json.dumps(world_desc)))
        self.count_pub.publish(Int32(data=0))
        if self.publish_laser_tf:
            self.static_tf = StaticTransformBroadcaster(self)
            tfm = TransformStamped()
            tfm.header.stamp = stamp_of(0.0)
            tfm.header.frame_id = 'base_link'
            tfm.child_frame_id = 'laser'
            tfm.transform.translation.x = float(self.laser[0])
            tfm.transform.translation.y = float(self.laser[1])
            tfm.transform.translation.z = self.laser_z
            q = yaw_quat(self.laser[2])
            tfm.transform.rotation.z, tfm.transform.rotation.w = q[2], q[3]
            self.static_tf.sendTransform(tfm)
        self.get_logger().info(
            f'fake_sim: world={world_file} layout={layout} seed={self.seed} '
            f'start={start} movable={len(self.world.movable)} rtf={self.rtf}')
        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def on_cmd(self, msg):
        with self.lock:
            cmd = np.array([msg.linear.x, msg.linear.y, msg.angular.z], dtype=float)
            if self.cmd_delay > 0.0:
                self.cmd_queue.append((self.t + self.cmd_delay, cmd))
            else:
                self.cmd = cmd
                self.cmd_time = self.t

    # ------------------------------------------------------------------ physics
    def gait_target(self):
        while self.cmd_queue and self.cmd_queue[0][0] <= self.t:
            _, self.cmd = self.cmd_queue.pop(0)
            self.cmd_time = self.t
        cmd = self.cmd.copy() if self.t - self.cmd_time <= self.cmd_timeout else np.zeros(3)
        lin = math.hypot(cmd[0], cmd[1])
        if lin > self.max_lin:
            cmd[:2] *= self.max_lin / lin
            lin = self.max_lin
        cmd[2] = max(-self.max_ang, min(self.max_ang, cmd[2]))
        if lin < self.min_lin and abs(cmd[2]) < self.min_ang:
            return np.zeros(3)     # gait does not start
        return cmd

    def step(self, dt):
        with self.lock:
            target = self.gait_target()
        # first-order lag with acceleration limits
        dv = (target - self.v) * min(1.0, dt / max(self.tau, 1e-3))
        lim = np.array([self.acc_lin, self.acc_lin, self.acc_ang]) * dt
        self.v = self.v + np.clip(dv, -lim, lim)
        v = self.v.copy()
        if (self.sway_yaw > 0 or self.sway_y > 0) and np.abs(self.v).max() > 1e-3:
            w = 2 * math.pi * self.sway_hz
            v[1] += self.sway_y * w * math.cos(w * self.t)
            v[2] += self.sway_yaw * w * math.cos(w * self.t)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        nx = self.x + (v[0] * c - v[1] * s) * dt
        ny = self.y + (v[0] * s + v[1] * c) * dt
        nyaw = wrap(self.yaw + v[2] * dt)
        clear = self.world.clearance(nx, ny, nyaw, self.footprint)
        if clear < 0.0:
            # contact: the step is rejected, the robot is stopped by the obstacle
            if not self.in_contact:
                self.collisions += 1
                self.count_pub.publish(Int32(data=self.collisions))
                self.get_logger().warn(
                    f'COLLISION #{self.collisions} at t={self.t:.1f} '
                    f'pose=({self.x:.2f},{self.y:.2f},{math.degrees(self.yaw):.0f}deg)')
            self.in_contact = True
            self.contact_steps += 1
            self.v[:] = 0.0
            self.min_clear = min(self.min_clear, clear)
        else:
            if self.in_contact and clear > 0.01:
                self.in_contact = False
            self.distance += math.hypot(nx - self.x, ny - self.y)
            self.x, self.y, self.yaw = nx, ny, nyaw
            self.clear = clear
            self.min_clear = min(self.min_clear, clear)
        # odometry (drifting)
        vo = (v if clear >= 0.0 else np.zeros(3)) * np.array(self.odom_scale)   # incl. sway
        if self.lin_noise > 0:
            vo[:2] += self.rng.normal(0, self.lin_noise, 2)
        moving = np.any(np.abs(self.v) > 1e-3)
        vo[2] += (self.yaw_bias if moving else 0.0)
        if self.yaw_noise > 0 and moving:
            vo[2] += self.rng.normal(0, self.yaw_noise)
        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        self.ox += (vo[0] * c - vo[1] * s) * dt
        self.oy += (vo[0] * s + vo[1] * c) * dt
        self.oyaw = wrap(self.oyaw + vo[2] * dt)
        self.odom_v = vo
        self.t += dt

    # ------------------------------------------------------------------ outputs
    def publish_state(self):
        st = stamp_of(self.t)
        odom = Odometry()
        odom.header.stamp = st
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.ox, self.oy
        q = yaw_quat(self.oyaw)
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = q[2], q[3]
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = float(self.odom_v[0]), float(self.odom_v[1])
        odom.twist.twist.angular.z = float(self.odom_v[2])
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.02
        self.odom_pub.publish(odom)
        if self.publish_odom_tf:
            tfm = TransformStamped()
            tfm.header = odom.header
            tfm.child_frame_id = 'base_link'
            tfm.transform.translation.x, tfm.transform.translation.y = self.ox, self.oy
            tfm.transform.rotation.z, tfm.transform.rotation.w = q[2], q[3]
            self.tf.sendTransform(tfm)
        gt = Odometry()
        gt.header.stamp = st
        gt.header.frame_id = 'world'
        gt.child_frame_id = 'base_link_gt'
        gt.pose.pose.position.x, gt.pose.pose.position.y = self.x, self.y
        q = yaw_quat(self.yaw)
        gt.pose.pose.orientation.z, gt.pose.pose.orientation.w = q[2], q[3]
        gt.twist.twist.linear.x, gt.twist.twist.linear.y = float(self.v[0]), float(self.v[1])
        gt.twist.twist.angular.z = float(self.v[2])
        self.gt_pub.publish(gt)

    def publish_imu_msg(self):
        imu = Imu()
        imu.header.stamp = stamp_of(self.t)
        imu.header.frame_id = 'base_link'
        yaw = self.yaw + self.imu_yaw_drift * self.t + self.rng.normal(0, self.imu_noise)
        q = yaw_quat(yaw)
        imu.orientation.z, imu.orientation.w = q[2], q[3]
        imu.orientation_covariance[0::4] = [0.01, 0.01, 0.02]
        imu.angular_velocity.z = float(self.v[2])
        self.imu_pub.publish(imu)

    def publish_scan(self):
        lx, ly, lyaw = self.laser
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ox = self.x + lx * c - ly * s
        oy = self.y + lx * s + ly * c
        inc = 2 * math.pi / self.beams
        local = -math.pi + np.arange(self.beams) * inc
        ranges = self.world.raycast(ox, oy, local + self.yaw + lyaw, self.range_max)
        ranges = ranges + self.rng.normal(0, self.range_noise, self.beams)
        ranges[ranges < self.range_min] = self.range_min
        drop = self.rng.random(self.beams) < self.dropout
        ranges[drop] = np.inf
        for a0, a1 in self.occ:
            a = np.mod(local - a0, 2 * math.pi)
            ranges[a <= np.mod(a1 - a0, 2 * math.pi)] = self.occ_range
        msg = LaserScan()
        msg.header.stamp = stamp_of(self.t)
        msg.header.frame_id = 'laser'
        msg.angle_min = -math.pi
        msg.angle_increment = inc
        msg.angle_max = -math.pi + (self.beams - 1) * inc
        msg.scan_time = 1.0 / self.scan_hz
        msg.time_increment = 0.0      # the simulated scan is instantaneous
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = ranges.astype(np.float32).tolist()
        self.scan_pub.publish(msg)

    def publish_status(self):
        self.contact_pub.publish(Bool(data=self.in_contact))
        self.clear_pub.publish(Float32(data=float(self.clear)))
        ex = self.ox - self.x
        status = dict(t=round(self.t, 3), x=round(self.x, 3), y=round(self.y, 3),
                      yaw=round(self.yaw, 4), collisions=self.collisions,
                      in_contact=self.in_contact, contact_steps=self.contact_steps,
                      clearance=round(self.clear, 3), min_clearance=round(self.min_clear, 3),
                      distance=round(self.distance, 2),
                      odom=[round(self.ox, 3), round(self.oy, 3), round(self.oyaw, 4)],
                      odom_err_dbg=round(ex, 3))
        self.status_pub.publish(String(data=json.dumps(status)))

    def loop(self):
        dt = 1.0 / self.physics_hz
        scan_every = max(1, int(round(self.physics_hz / self.scan_hz)))
        status_every = max(1, int(round(self.physics_hz / 5.0)))
        k = 0
        self.odom_v = np.zeros(3)
        wall0 = time.monotonic()
        while self.running and rclpy.ok():
            self.step(dt)
            k += 1
            if self.publish_clock:
                self.clock_pub.publish(Clock(clock=stamp_of(self.t)))
            self.publish_state()
            if self.publish_imu and k % 2 == 0:
                self.publish_imu_msg()
            if k % scan_every == 0:
                self.publish_scan()
            if k % status_every == 0:
                self.publish_status()
            # pace: sim time = rtf * wall time (if the CPU is slow, sim just runs slower)
            ahead = self.t / self.rtf - (time.monotonic() - wall0)
            if ahead > 0:
                time.sleep(ahead)
            elif ahead < -1.0:
                wall0 -= ahead + 1.0     # do not try to catch up more than 1 s


def main(args=None):
    rclpy.init(args=args)
    node = FakeSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.try_shutdown()
