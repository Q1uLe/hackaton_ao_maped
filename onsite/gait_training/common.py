"""Shared simulation plumbing for the on-site Task 1 evaluation and fine-tuning.

Reuses the validated remote-stage pipeline from participant/t3 unchanged:
WalkingPolicy (WTW + optional residual), SafetyBlock (joint limits, 5 deg/tick
rate limit, 655-pair self-collision check) and the headless Plant (public
Lowlevel PD law at 1 kHz physics). On top of it this module adds domain
variations: PD gains, trunk payload with COM shift, friction, motor strength,
joint damping, command latency, sensor noise and pushes.
"""

import copy
import os
import sys
from collections import deque
from dataclasses import dataclass, field, asdict
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
T3_ROOT = Path(os.environ.get("T3_ROOT", HERE.parents[1] / "participant" / "t3"))
if str(T3_ROOT) not in sys.path:
    sys.path.insert(0, str(T3_ROOT))

from go1_t3.control import POLICY_PERIOD, SAFETY_PERIOD, STAND, TORQUE_LIMIT, position_command  # noqa: E402
from go1_t3.policy import (BASE_WEIGHTS, RESIDUAL_SCALE, RESIDUAL_WEIGHTS, WalkingPolicy,  # noqa: E402
                           elu_network, yaw_from_quat)
from go1_t3.safety import SafetyBlock, SelfCollision  # noqa: E402
from tools.plant import Plant  # noqa: E402

# The robot runtime (onsite/gait, owned by agent `gait`, used read-only): command shaping
# (slew limit, heading controller) and its STAND <-> WALK defaults.
GAIT_ROOT = Path(os.environ.get("GAIT_ROOT", HERE.parent / "gait"))
if str(GAIT_ROOT) not in sys.path:
    sys.path.insert(1, str(GAIT_ROOT))
from go1_gait.config import DEFAULTS as GAIT_DEFAULTS  # noqa: E402
from go1_gait.conventions import smoothstep  # noqa: E402
from go1_gait.shaping import CommandShaper  # noqa: E402

TICKS_PER_POLICY = round(POLICY_PERIOD / SAFETY_PERIOD)
ORIGINAL_RESIDUAL = RESIDUAL_WEIGHTS  # participant/t3/weights/residual.npz (8 h remote-stage fine-tune)


@dataclass
class Domain:
    """One physical/deployment condition. Defaults = the validated sim pipeline."""
    kp: float = 45.0
    kd: float = 1.0
    payload_kg: float = 0.0
    payload_pos: tuple = (0.10, 0.0, 0.08)  # trunk frame, m (head Jetson + lidar: high, towards the front)
    friction: float = 0.0                   # 0 = scene default (foot 0.8 / floor 1.0)
    motor: float = 1.0                      # torque scale (motor strength)
    damping: float = 1.0                    # joint damping scale
    latency_ms: float = 0.0                 # policy command -> safety block delay (multiple of 10 ms)
    q_noise: float = 0.0                    # rad, encoder noise std
    dq_noise: float = 0.0                   # rad/s, joint velocity noise std
    imu_noise_deg: float = 0.0              # roll/pitch/yaw noise std of the IMU quaternion
    pushes: tuple = ()                      # ((t_from_motion_start, duration, fx, fy), ...)
    residual_scale: float = RESIDUAL_SCALE
    heading_mode: str = "track"             # runtime heading controller: track | turns | hold | off
    heading_kp: float = 2.0

    def to_json(self):
        return asdict(self)


def quat_mul(a, b):
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, a, b)
    return out


def roll_pitch(quat):
    w, x, y, z = quat / np.linalg.norm(quat)
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    return roll, pitch


class DomainPlant(Plant):
    """The validated Plant plus motor strength, payload, friction and damping."""

    def __init__(self):
        super().__init__()
        m = self.model
        self.trunk = m.body("trunk").id
        self.nominal = {"mass": m.body_mass.copy(), "ipos": m.body_ipos.copy(),
                        "inertia": m.body_inertia.copy(), "friction": m.geom_friction.copy(),
                        "damping": m.dof_damping.copy()}
        self.motor = 1.0

    def apply_domain(self, dom: Domain):
        m, n, b = self.model, self.nominal, self.trunk
        m.body_mass[:] = n["mass"]
        m.body_ipos[:] = n["ipos"]
        m.body_inertia[:] = n["inertia"]
        m.geom_friction[:] = n["friction"]
        m.dof_damping[:] = n["damping"] * dom.damping
        if dom.friction > 0:
            m.geom_friction[:, 0] = dom.friction
        if dom.payload_kg > 0:
            m0, c0, p = n["mass"][b], n["ipos"][b], np.asarray(dom.payload_pos, float)
            mp = dom.payload_kg
            c = (m0 * c0 + mp * p) / (m0 + mp)
            rot = np.zeros(9)
            mujoco.mju_quat2Mat(rot, m.body_iquat[b])
            rot = rot.reshape(3, 3)
            inertia = rot @ np.diag(n["inertia"][b]) @ rot.T

            def shift(mass, r):
                return mass * (r @ r * np.eye(3) - np.outer(r, r))

            box = mp / 12 * np.diag([0.1**2 + 0.08**2, 0.15**2 + 0.08**2, 0.15**2 + 0.1**2])
            total = inertia + shift(m0, c0 - c) + box + shift(mp, p - c)
            m.body_mass[b] = m0 + mp
            m.body_ipos[b] = c
            m.body_inertia[b] = np.maximum(np.diag(rot.T @ total @ rot), 1e-4)
        self.motor = dom.motor
        mujoco.mj_setConst(m, self.data)

    def advance(self, command, period):
        d = self.data
        target, speed, torque, kp, kd = command.T
        limit = TORQUE_LIMIT * min(1.0, self.motor)
        for _ in range(round(period / self.dt)):
            q = d.qpos[self.q_addresses]
            dq = d.qvel[self.dq_addresses]
            effort = self.motor * (torque + kp * (target - q) + kd * (speed - dq))
            self.last_torque = np.clip(effort, -limit, limit)
            d.qfrc_applied[self.dq_addresses] = self.last_torque
            mujoco.mj_step(self.model, d)


def policy_step(policy, q, dq, quat, velocity, scale):
    """Same as WalkingPolicy.step, but with a configurable residual scale."""
    if np.max(np.abs(velocity)) < 0.01:
        if policy.heading is not None:
            policy.reset()
        return position_command(STAND, 40.0, 2.0)
    observation, action = policy.observe(q, dq, quat, velocity)
    if policy.residual is not None and scale > 0:
        action = action + scale * np.clip(elu_network(policy.residual, observation), -1.0, 1.0)
    return policy.command_from_action(action)


class Runner:
    """Policy at 50 Hz -> (latency) -> SafetyBlock at 100 Hz -> Plant, with noise and pushes."""

    def __init__(self, residual=None, collision=None, plant=None):
        self.plant = plant or DomainPlant()
        self.policy = WalkingPolicy(residual_weights=residual)
        self.safety = SafetyBlock(collision or SelfCollision())
        self.domain = Domain()
        self.trunk = self.plant.trunk

    def load_residual(self, residual):
        self.policy = WalkingPolicy(residual_weights=residual)

    def reset(self, domain: Domain, rng, settle=0.0):
        self.domain = domain
        self.rng = rng
        self.plant.apply_domain(domain)
        self.plant.reset(rng)
        self.policy.kp, self.policy.kd = domain.kp, domain.kd
        self.policy.reset()
        self.safety.reset()
        self.queue = deque()
        self.latency_ticks = int(round(domain.latency_ms / 1000 / SAFETY_PERIOD))
        self.motion_t0 = None
        self.plant.data.xfrc_applied[:] = 0
        if settle > 0:
            self.plant.settle(settle)
        self.tick = 0

    def sensed_state(self):
        q, dq, quat = self.plant.state()
        q, dq, quat = q.copy(), dq.copy(), quat.copy()
        dom, rng = self.domain, self.rng
        if dom.q_noise > 0:
            q += rng.normal(0, dom.q_noise, 12)
        if dom.dq_noise > 0:
            dq += rng.normal(0, dom.dq_noise, 12)
        if dom.imu_noise_deg > 0:
            noise = np.zeros(4)
            mujoco.mju_euler2Quat(noise, np.deg2rad(rng.normal(0, dom.imu_noise_deg, 3)), "xyz")
            quat = quat_mul(quat, noise)
        return q, dq, quat

    def start_motion_clock(self):
        if self.motion_t0 is None:
            self.motion_t0 = self.plant.data.time

    def control_step(self, command, on_tick=None):
        """Feed one 20 ms policy command through latency, safety and physics."""
        d = self.plant.data
        self.queue.append((self.tick + self.latency_ticks, command))
        for _ in range(TICKS_PER_POLICY):
            while self.queue and self.queue[0][0] <= self.tick:
                self.safety.receive(self.queue.popleft()[1], d.time)
            self.apply_pushes()
            self.plant.advance(self.safety.step(d.time), SAFETY_PERIOD)
            self.tick += 1
            if on_tick is not None:
                on_tick()

    def apply_pushes(self):
        xy = self.plant.data.xfrc_applied[self.trunk, :2]
        xy[:] = 0
        if self.motion_t0 is None or not self.domain.pushes:
            return
        t = self.plant.data.time - self.motion_t0
        for start, duration, fx, fy in self.domain.pushes:
            if start <= t < start + duration:
                xy[0] += fx
                xy[1] += fy

    def step(self, velocity, on_tick=None):
        """Evaluation path: full policy (WTW + residual) at the domain's residual scale."""
        command = policy_step(self.policy, *self.sensed_state(), np.asarray(velocity, float),
                              self.domain.residual_scale)
        self.control_step(command, on_tick)
        return command


class WalkContext:
    """What the policy sees at one 50 Hz WALK step (features for the residual, WTW action)."""

    def __init__(self, features, base_action, operator, command):
        self.features = features
        self.base_action = base_action
        self.operator = operator      # shaped operator command (vx, vy, wz)
        self.command = command        # what WTW sees (operator + heading correction)


class RuntimeController:
    """Policy-rate mirror of the onsite/gait runtime (go1_gait.controller) STAND <-> WALK logic.

    STAND: hold the stand pose (= policy nominal pose), Kp/Kd = stand gains; a non-zero command
    after blend + settle starts WALK. WALK: shaped command (ratio-preserving slew limit) + heading
    correction from the IMU yaw, WTW (+ residual) steps also at zero command; 0.3 s blend in;
    after 1 s of zero command (and settled heading correction, or 4 s) blend 0.5 s back to STAND.
    The residual's heading features integrate the operator's wz (not the correction).
    """

    def __init__(self, runner):
        self.r = runner
        self.cmd_cfg = copy.deepcopy(GAIT_DEFAULTS["command"])
        self.pose = GAIT_DEFAULTS["pose"]
        self.stand_pose = np.array(self.pose["stand"], dtype=float)
        self.stand_gains = (float(self.pose["stand_kp"]), float(self.pose["stand_kd"]))
        self.shaper = CommandShaper(self.cmd_cfg)

    def reset(self):
        dom = self.r.domain
        self.shaper = CommandShaper({**self.cmd_cfg, "heading_mode": dom.heading_mode, "heading_kp": dom.heading_kp})
        self.walk_gains = (dom.kp, dom.kd)
        self.state = "STAND"
        self.t_state = 0.0
        self.blend_from_q = self.stand_pose.copy()
        self.blend_from_gains = self.stand_gains
        self.blend_time = 0.0
        self.settle_time = 0.0
        self.gains = self.stand_gains
        self.q = self.stand_pose.copy()
        self.zero_time = 0.0
        self.ctx = None

    @property
    def walking(self):
        return self.state == "WALK"

    def begin(self, target, sensed=None):
        """Advance the state machine; returns a WalkContext if the policy must act this step."""
        target = np.asarray(target, dtype=float)
        if self.state == "STAND":
            settled = self.t_state >= self.blend_time + self.settle_time
            if settled and np.any(target):
                self.state, self.t_state, self.zero_time = "WALK", 0.0, 0.0
                self.r.policy.reset()
                self.policy_q = self.stand_pose.copy()
            else:
                self.ctx = None
                return None
        dt = POLICY_PERIOD
        q, dq, quat = sensed if sensed is not None else self.r.sensed_state()
        operator = self.shaper.step(target, dt).copy()
        self.shaper.residual_active = self.r.policy.residual is not None
        command = self.shaper.policy_command(operator, yaw_from_quat(quat), dt)
        features, base = self.r.policy.observe(q, dq, quat, command)
        # t3 WalkingPolicy integrates command[2]; the runtime integrates the operator's wz.
        self.r.policy.heading -= (command[2] - operator[2]) * dt
        features[-2:] = 0.0
        err = yaw_from_quat(quat) - self.r.policy.heading
        features[-2:] = (np.sin(err), np.cos(err) - 1)
        self.zero_time = self.zero_time + dt if self.shaper.is_zero() else 0.0
        self.ctx = WalkContext(features, base, operator, command)
        self.target = target
        return self.ctx

    def end(self, action=None):
        """Turn the (WTW + residual) action into a 12x5 command; handles blends and auto-stand."""
        dt = POLICY_PERIOD
        if self.state == "STAND":
            a = 1.0 if self.blend_time <= 0 else smoothstep(self.t_state / self.blend_time)
            self.q = self.blend_from_q + (self.stand_pose - self.blend_from_q) * a
            (kp0, kd0), (kp1, kd1) = self.blend_from_gains, self.stand_gains
            self.gains = (kp0 + (kp1 - kp0) * a, kd0 + (kd1 - kd0) * a)
            self.t_state += dt
            return position_command(self.q, *self.gains)
        policy_q = self.r.policy.command_from_action(action)[:, 0]
        a = smoothstep(self.t_state / float(self.pose["walk_blend_s"]))
        self.q = self.stand_pose + (policy_q - self.stand_pose) * a
        (kps, kds), (kpw, kdw) = self.stand_gains, self.walk_gains
        self.gains = (kps + (kpw - kps) * a, kds + (kdw - kds) * a)
        self.t_state += dt
        cfg = self.cmd_cfg
        settled = abs(self.shaper.correction) <= cfg["heading_settle_wz"] or self.zero_time >= cfg["auto_stand_max_s"]
        out = position_command(self.q, *self.gains)
        if self.zero_time >= cfg["auto_stand_after_s"] and settled and not np.any(self.target):
            self.state, self.t_state = "STAND", 0.0
            self.blend_from_q, self.blend_from_gains = self.q.copy(), self.gains
            self.blend_time = float(self.pose["stop_blend_s"])
            self.settle_time = float(self.pose["stand_settle_s"])
            self.shaper.reset()
        return out


def runtime_reset(runner, domain, rng, stand_s=1.0):
    """Reset plant + controller and hold the runtime stand pose for stand_s."""
    runner.reset(domain, rng)
    ctrl = runner.ctrl = RuntimeController(runner)
    ctrl.reset()
    for _ in range(int(round(stand_s / POLICY_PERIOD))):
        runner.control_step(ctrl.end(None))
    return ctrl


def runtime_step(runner, target, on_tick=None):
    """Evaluation path through the runtime mirror: WTW + residual at the domain's scale."""
    ctrl = runner.ctrl
    ctx = ctrl.begin(target, runner.sensed_state())
    action = None
    if ctx is not None:
        action = ctx.base_action
        pol = runner.policy
        if pol.residual is not None and runner.domain.residual_scale > 0:
            action = action + runner.domain.residual_scale * np.clip(elu_network(pol.residual, ctx.features), -1, 1)
    runner.control_step(ctrl.end(action), on_tick)
    return ctx
