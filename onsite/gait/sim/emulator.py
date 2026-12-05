"""MuJoCo-backed emulator of the Go1 low-level UDP endpoint (MCU at 192.168.123.10:8007).

Receives FreeDog/Unitree LowCmd datagrams, applies the joint PD law with torque limits
(same as participant/t3/tools/plant.py: tau = tau_ff + kp (q* - q) + kd (dq* - dq),
clipped), and answers LowState datagrams that the SDK decoder accepts.

Modes:
  --tick-locked  every received LowCmd advances the physics by --dt (default 2 ms) and is
                 answered by one LowState. Results do not depend on wall-clock load.
  (default)      real time: physics advances with the wall clock using the latest command;
                 each LowCmd is answered with the current state (--reply echo) or the state
                 is streamed at --stream-hz (--reply stream).

Imperfections: --latency-ms, --loss, --payload-kg, --strength, --noise, --friction.
Ground truth: JSON lines (sim time, x, y, z, roll, pitch, yaw, fallen) at 50 Hz to --gt-log
and as UDP datagrams to --gt-target.
Fault injection: JSON datagrams to --control-port, e.g.
  {"inject": "pause", "seconds": 0.3}          stop answering (telemetry loss)
  {"inject": "tilt", "roll": 0.8, "seconds": 1} add an IMU roll/pitch offset
  {"inject": "power", "seconds": 0.1}           report dq=30, tauEst=-30 (PowerProtect trip)
  {"inject": "push", "force": [0, 60, 0], "seconds": 0.2}   external force on the trunk
  {"set": {"loss": 0.02, "latency_ms": 4}}
"""

import argparse
import collections
import json
import math
import select
import socket
import sys
from pathlib import Path
from time import monotonic, sleep

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from frames import decode_low_cmd, encode_low_state  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
MODEL_DIR = REPO / "participant" / "models"
JOINT_NAMES = tuple(f"{leg}_{joint}_joint" for leg in ("FR", "FL", "RR", "RL")
                    for joint in ("hip", "thigh", "calf"))
TORQUE_LIMIT = np.tile([23.7, 23.7, 35.55], 4)
LYING = np.tile([0.0, 1.15, -2.7], 4)
STANDING = np.tile([0.0, 0.9, -1.8], 4)


def quat_to_rpy(quat):
    w, x, y, z = quat
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def rpy_to_quat(roll, pitch, yaw):
    quat = np.zeros(4)
    mujoco.mju_euler2Quat(quat, np.array([roll, pitch, yaw]), "xyz")
    return quat


class Robot:
    def __init__(self, model_dir=MODEL_DIR, payload_kg=0.0, strength=1.0, friction=None,
                 dt=0.002, substeps=1, seed=0, noise=0.0, start="lying"):
        self.model = mujoco.MjModel.from_xml_path(str(Path(model_dir) / "scene.xml"))
        m = self.model
        m.opt.timestep = dt / substeps
        self.substeps = substeps
        self.dt = dt
        m.actuator_gainprm[:, 0] = 0.0
        m.actuator_biasprm[:, :] = 0.0
        trunk = m.body("trunk").id
        if payload_kg:
            ratio = (m.body_mass[trunk] + payload_kg) / m.body_mass[trunk]
            m.body_mass[trunk] *= ratio
            m.body_inertia[trunk] *= ratio
        if friction is not None:
            m.geom_friction[:, 0] = friction
        self.trunk = trunk
        self.data = mujoco.MjData(m)
        self.qadr = np.array([m.joint(n).qposadr.item() for n in JOINT_NAMES])
        self.vadr = np.array([m.joint(n).dofadr.item() for n in JOINT_NAMES])
        self.limit = TORQUE_LIMIT * strength
        self.foot_geoms = [m.geom(n).id for n in ("FR", "FL", "RR", "RL")]
        self.rng = np.random.default_rng(seed)
        self.noise = noise
        self.torque = np.zeros(12)
        self.command = None          # (modes, cmd)
        self.time = 0.0
        self.prev_vel = np.zeros(3)
        self.acc = np.array([0.0, 0.0, 9.81])
        self.external_force = np.zeros(3)
        self.reset(start)

    def reset(self, start):
        d = self.data
        mujoco.mj_resetDataKeyframe(self.model, d, self.model.key("home").id)
        if start == "lying":
            d.qpos[self.qadr] = LYING
            d.qpos[2] = 0.12
            mujoco.mj_forward(self.model, d)
            for _ in range(int(1.5 / self.model.opt.timestep)):   # settle passively
                d.qfrc_applied[self.vadr] = -0.5 * d.qvel[self.vadr]
                mujoco.mj_step(self.model, d)
        else:
            d.qpos[self.qadr] = STANDING
            mujoco.mj_forward(self.model, d)
            hold = np.zeros((12, 5))
            hold[:, 0], hold[:, 3], hold[:, 4] = STANDING, 40.0, 1.0
            self.command = (np.full(12, 10), hold)
            for _ in range(int(1.0 / self.dt)):
                self.step()
            self.command = None
        d.time = 0.0
        self.time = 0.0
        self.prev_vel = d.qvel[0:3].copy()

    def step(self):
        d = self.data
        for _ in range(self.substeps):
            q, dq = d.qpos[self.qadr], d.qvel[self.vadr]
            if self.command is None:
                torque = np.zeros(12)
            else:
                modes, cmd = self.command
                target, speed, tau, kp, kd = cmd.T
                torque = tau + kp * (target - q) + kd * (speed - dq)
                torque = np.where(modes == 10, torque, 0.0)
            self.torque = np.clip(torque, -self.limit, self.limit)
            d.qfrc_applied[self.vadr] = self.torque
            d.xfrc_applied[self.trunk, :3] = self.external_force
            mujoco.mj_step(self.model, d)
        self.time += self.dt
        vel = d.qvel[0:3].copy()
        a_world = (vel - self.prev_vel) / self.dt + np.array([0.0, 0.0, 9.81])
        self.prev_vel = vel
        rot = d.xmat[self.trunk].reshape(3, 3)
        self.acc = 0.8 * self.acc + 0.2 * (rot.T @ a_world)   # light filter of the finite difference

    def foot_forces(self):
        forces = np.zeros(4)
        d = self.data
        buf = np.zeros(6)
        for i in range(d.ncon):
            con = d.contact[i]
            for k, gid in enumerate(self.foot_geoms):
                if con.geom1 == gid or con.geom2 == gid:
                    mujoco.mj_contactForce(self.model, d, i, buf)
                    forces[k] += abs(buf[0])
        return forces

    def ground_truth(self):
        d = self.data
        roll, pitch, yaw = quat_to_rpy(d.qpos[3:7])
        fallen = d.qpos[2] < 0.15 or abs(roll) > math.radians(50) or abs(pitch) > math.radians(50)
        return {"t": round(self.time, 4), "x": round(float(d.qpos[0]), 4), "y": round(float(d.qpos[1]), 4),
                "z": round(float(d.qpos[2]), 4), "roll": round(roll, 5), "pitch": round(pitch, 5),
                "yaw": round(yaw, 5), "fallen": bool(fallen)}


class Emulator:
    def __init__(self, args):
        self.args = args
        self.robot = Robot(args.model_dir, args.payload_kg, args.strength, args.friction,
                           args.dt, args.substeps, args.seed, args.noise, args.start)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((args.host, args.port))
        self.control = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.control.bind((args.host, args.control_port))
        self.control.setblocking(False)
        self.gt_target = None
        if args.gt_target:
            host, port = args.gt_target.rsplit(":", 1)
            self.gt_target = (host, int(port))
        self.gt_log = open(args.gt_log, "w", encoding="utf-8") if args.gt_log else None
        self.rng = np.random.default_rng(args.seed + 1)
        self.loss = args.loss
        self.latency = args.latency_ms / 1000.0
        self.queue = collections.deque()      # (apply_time, command)
        self.tick = 0
        self.client = None
        self.pause_until = 0.0
        self.tilt = (0.0, 0.0)
        self.tilt_until = 0.0
        self.power_until = 0.0
        self.push_until = 0.0
        self.stats = collections.Counter()
        self.steps = 0

    # ---------------------------------------------------------------- packets
    def handle_control(self):
        while True:
            try:
                data, _ = self.control.recvfrom(4096)
            except BlockingIOError:
                return
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            now = monotonic()
            kind = msg.get("inject")
            seconds = float(msg.get("seconds", 0.2))
            if kind == "pause":
                self.pause_until = now + seconds
            elif kind == "tilt":
                self.tilt = (float(msg.get("roll", 0.0)), float(msg.get("pitch", 0.0)))
                self.tilt_until = now + seconds
            elif kind == "power":
                self.power_until = now + seconds
            elif kind == "push":
                self.robot.external_force = np.array(msg.get("force", [0, 0, 0]), dtype=float)
                self.push_until = self.robot.time + seconds
            for key, value in msg.get("set", {}).items():
                if key == "loss":
                    self.loss = float(value)
                elif key == "latency_ms":
                    self.latency = float(value) / 1000.0
            self.stats[f"inject_{kind or 'set'}"] += 1

    def receive_command(self, data, addr):
        """Returns True if a valid command arrived (and was not 'lost')."""
        frame = decode_low_cmd(data, check_crc=not self.args.no_crc)
        if frame is None:
            self.stats["bad_frames"] += 1
            return False
        if self.loss and self.rng.random() < self.loss:
            self.stats["lost_cmd"] += 1
            return False
        self.client = addr
        self.stats["commands"] += 1
        modes, cmd = frame
        if not np.all(modes == 10):
            self.stats["mode0_frames"] += 1
        self.queue.append((self.robot.time + self.latency, frame))
        return True

    def apply_due_commands(self):
        t = self.robot.time
        while self.queue and self.queue[0][0] <= t + 1e-9:
            self.robot.command = self.queue.popleft()[1]

    def state_packet(self):
        r, d, n = self.robot, self.robot.data, self.args.noise
        rng = self.rng
        q = d.qpos[r.qadr].copy()
        dq = d.qvel[r.vadr].copy()
        tau = r.torque.copy()
        quat = d.qpos[3:7].copy()
        gyro = d.qvel[3:6].copy()
        acc = r.acc.copy()
        if n > 0:
            q += rng.normal(0, 0.002 * n, 12)
            dq += rng.normal(0, 0.05 * n, 12)
            gyro += rng.normal(0, 0.01 * n, 3)
            acc += rng.normal(0, 0.05 * n, 3)
            quat = quat_mul(quat, rpy_to_quat(*rng.normal(0, 0.005 * n, 2), 0.0))
        now = monotonic()
        if now < self.tilt_until:
            quat = quat_mul(quat, rpy_to_quat(self.tilt[0], self.tilt[1], 0.0))
        if now < self.power_until:
            dq[:] = 30.0
            tau[:] = -30.0
        rpy = quat_to_rpy(quat)
        self.tick += 1
        return encode_low_state(tick=self.tick, quat=quat, gyro=gyro, acc=acc, rpy=rpy, q=q, dq=dq,
                                tau=tau, foot_force=r.foot_forces())

    def reply(self, addr):
        if addr is None:
            return
        if monotonic() < self.pause_until:
            self.stats["paused_replies"] += 1
            return
        if self.loss and self.rng.random() < self.loss:
            self.stats["lost_state"] += 1
            return
        self.sock.sendto(self.state_packet(), addr)
        self.stats["states"] += 1

    def physics_step(self):
        self.apply_due_commands()
        if self.robot.time >= self.push_until:
            self.robot.external_force = np.zeros(3)
        self.robot.step()
        self.steps += 1
        if self.steps % 10 == 0:
            gt = self.robot.ground_truth()
            line = json.dumps(gt)
            if self.gt_log:
                self.gt_log.write(line + "\n")
            if self.gt_target:
                try:
                    self.sock.sendto(line.encode(), self.gt_target)
                except OSError:
                    pass

    # ---------------------------------------------------------------- loops
    def run_tick_locked(self):
        self.sock.settimeout(0.2)
        while True:
            self.handle_control()
            try:
                data, addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            if self.receive_command(data, addr):
                self.physics_step()
                self.reply(addr)

    def run_real_time(self):
        self.sock.setblocking(False)
        dt = self.robot.dt
        next_step = monotonic()
        stream_period = 1.0 / self.args.stream_hz
        next_stream = monotonic()
        while True:
            timeout = max(0.0, min(next_step, next_stream if self.args.reply == "stream" else next_step)
                          - monotonic())
            readable, _, _ = select.select([self.sock, self.control], [], [], timeout)
            if self.control in readable:
                self.handle_control()
            if self.sock in readable:
                while True:
                    try:
                        data, addr = self.sock.recvfrom(2048)
                    except BlockingIOError:
                        break
                    if self.receive_command(data, addr) and self.args.reply == "echo":
                        self.reply(addr)
            now = monotonic()
            if now >= next_step:
                behind = int((now - next_step) / dt)
                if behind > 50:                  # far behind: drop wall time, keep stepping
                    self.stats["realtime_skips"] += 1
                    next_step = now
                self.physics_step()
                next_step += dt
            if self.args.reply == "stream" and now >= next_stream:
                self.reply(self.client)
                next_stream += stream_period

    def run(self):
        mode = "tick-locked" if self.args.tick_locked else f"real-time ({self.args.reply})"
        print(f"emulator: {self.args.host}:{self.args.port} {mode} start={self.args.start} "
              f"payload={self.args.payload_kg}kg strength={self.args.strength} loss={self.loss} "
              f"latency={self.latency * 1e3:.1f}ms noise={self.args.noise}", flush=True)
        try:
            self.run_tick_locked() if self.args.tick_locked else self.run_real_time()
        except KeyboardInterrupt:
            pass
        finally:
            if self.gt_log:
                self.gt_log.close()
            print("emulator stats:", json.dumps(dict(self.stats)), flush=True)


def quat_mul(a, b):
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, np.asarray(a, dtype=float), np.asarray(b, dtype=float))
    return out


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8007)
    p.add_argument("--control-port", type=int, default=8008)
    p.add_argument("--model-dir", default=str(MODEL_DIR))
    p.add_argument("--tick-locked", action="store_true")
    p.add_argument("--reply", choices=("echo", "stream"), default="echo")
    p.add_argument("--stream-hz", type=float, default=500.0)
    p.add_argument("--dt", type=float, default=0.002)
    p.add_argument("--substeps", type=int, default=1, help="physics substeps per --dt (PD law per substep)")
    p.add_argument("--start", choices=("lying", "standing"), default="lying")
    p.add_argument("--latency-ms", type=float, default=0.0)
    p.add_argument("--loss", type=float, default=0.0, help="drop probability per datagram and direction")
    p.add_argument("--payload-kg", type=float, default=0.0)
    p.add_argument("--strength", type=float, default=1.0, help="motor torque scale")
    p.add_argument("--friction", type=float)
    p.add_argument("--noise", type=float, default=0.0, help="sensor noise scale (1 = nominal)")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--no-crc", action="store_true", help="accept LowCmd with a wrong CRC")
    p.add_argument("--gt-log")
    p.add_argument("--gt-target", help="host:port for ground-truth datagrams")
    return p.parse_args(argv)


if __name__ == "__main__":
    Emulator(parse_args()).run()
