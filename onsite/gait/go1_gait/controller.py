"""State machine, safety monitors and joint-target post-processing (no I/O here).

PASSIVE -> STAND_UP -> STAND <-> WALK ; STAND -> SIT_DOWN -> PASSIVE ; any -> ESTOP (latched).

update() is called once per fresh LowState (nominally every 2 ms) and returns a (12, 5)
array of joint commands [q, dq, tau, kp, kd] in wire order, or None to send nothing.
Trajectory timing counts control ticks, so it does not depend on wall-clock jitter;
the operator command timeout uses the wall clock.
"""

import numpy as np

from .conventions import JOINT_MAX, JOINT_MIN, quat_to_rpy, smoothstep
from .shaping import CommandShaper

PASSIVE, STAND_UP, STAND, WALK, SIT_DOWN, ESTOP = (
    "PASSIVE", "STAND_UP", "STAND", "WALK", "SIT_DOWN", "ESTOP")
ACTIVE = (STAND_UP, STAND, WALK, SIT_DOWN)


class Snapshot:
    """Decoded robot state in wire order."""
    __slots__ = ("q", "dq", "tau", "quat", "gyro", "acc", "foot", "tick")

    def __init__(self, q, dq, quat, gyro=None, tau=None, acc=None, foot=None, tick=0):
        self.q = np.asarray(q, dtype=float)
        self.dq = np.asarray(dq, dtype=float)
        self.quat = np.asarray(quat, dtype=float)
        self.gyro = np.zeros(3) if gyro is None else np.asarray(gyro, dtype=float)
        self.tau = np.zeros(12) if tau is None else np.asarray(tau, dtype=float)
        self.acc = np.zeros(3) if acc is None else np.asarray(acc, dtype=float)
        self.foot = np.zeros(4) if foot is None else np.asarray(foot, dtype=float)
        self.tick = tick

    @classmethod
    def from_low_state(cls, state):
        motors = state.motorState[:12]
        imu = state.imu
        return cls([m.q for m in motors], [m.dq for m in motors], imu.quaternion, imu.gyroscope,
                   [m.tauEst for m in motors], imu.accelerometer, state.footForce, state.tick)


class Controller:
    def __init__(self, cfg, policy, motion_enabled=False):
        self.cfg = cfg
        self.policy = policy
        self.motion_enabled = motion_enabled
        self.dt = float(cfg["loop"]["period_s"])
        self.decimation = int(cfg["loop"]["policy_decimation"])
        pose, lim, cmd = cfg["pose"], cfg["limits"], cfg["command"]
        self.stand_pose = np.array(pose["stand"], dtype=float)
        self.sit_pose = np.array(pose["sit"], dtype=float)
        margin = float(lim["joint_margin"])
        self.q_min, self.q_max = JOINT_MIN + margin, JOINT_MAX - margin
        self.max_step = float(lim["max_target_rate"]) * self.dt
        self.shaper = CommandShaper(cmd)
        self.walk_kp = float(cfg["policy"]["kp"])
        self.walk_kd = float(cfg["policy"]["kd"])
        self.state = PASSIVE
        self.faults = []          # latched fault names, in order
        self.fault_detail = ""
        self.power_tripped = False
        self.command_target = np.zeros(3)
        self.last_command_at = None
        self.command_timed_out = False
        self.tick = 0
        self.policy_runs = 0
        self.rpy = (0.0, 0.0, 0.0)
        self.output = None
        self.last_q = None        # rate limiter memory (last sent target)
        self.tilt_time = 0.0
        self.pending_sit = False
        self.walk_requested = False
        self._enter(PASSIVE)

    # ------------------------------------------------------------------ inputs
    def handle_message(self, msg, now):
        """msg: dict from the UDP command port. Returns an optional error string."""
        if any(k in msg for k in ("vx", "vy", "wz")):
            try:
                v = np.array([float(msg.get("vx", 0.0)), float(msg.get("vy", 0.0)),
                              float(msg.get("wz", 0.0))])
            except (TypeError, ValueError):
                return "bad velocity"
            self.command_target = self.shaper.clamp(v)
            self.last_command_at = now
            self.command_timed_out = False
        elif msg.get("heartbeat"):
            self.last_command_at = now
        mode = msg.get("mode")
        if mode:
            error = self.request(mode)
            if error:
                return error
        if "params" in msg:
            return self.set_params(msg["params"])
        return None

    def request(self, mode):
        s = self.state
        if mode == "estop":
            self.fault("operator_estop")
        elif mode == "reset":
            if s != ESTOP:
                return "reset only from ESTOP"
            if self.power_tripped:
                return "power protection latched: restart the runtime"
            self.faults.clear()
            self.fault_detail = ""
            self._enter(PASSIVE)
        elif mode == "stand_up":
            if s != PASSIVE:
                return f"stand_up only from PASSIVE (now {s})"
            if not self.motion_enabled:
                return "motion disabled (start with --enable-motion)"
            if self.snapshot is None:
                return "no telemetry"
            roll, pitch, _ = self.rpy
            if max(abs(roll), abs(pitch)) > self.cfg["pose"]["max_upright_tilt"]:
                return "robot is not upright"
            self._enter(STAND_UP)
        elif mode == "walk":
            if s == STAND:
                self.walk_requested = True
            elif s != WALK:
                return f"walk only from STAND (now {s})"
        elif mode == "stand":
            if s == WALK:
                self._enter(STAND)
        elif mode == "sit":
            if s == WALK:
                self._enter(STAND)
                self.pending_sit = True
            elif s == STAND:
                self.pending_sit = True
            elif s != SIT_DOWN:
                return f"sit only from STAND/WALK (now {s})"
        else:
            return f"unknown mode {mode!r}"
        return None

    def set_params(self, params):
        if self.state == WALK:
            return "params can not change while walking"
        for key, value in params.items():
            if key == "kp":
                self.walk_kp = float(np.clip(value, 0.0, 80.0))
            elif key == "kd":
                self.walk_kd = float(np.clip(value, 0.0, 5.0))
            elif key == "residual_scale":
                self.policy.residual_scale = float(np.clip(value, 0.0, 1.0))
            elif key == "heading_mode" and value in ("auto", "track", "turns", "hold", "off"):
                self.shaper.heading_mode = value
            elif key == "turn_vx_bias":
                self.shaper.turn_vx_bias = float(np.clip(value, -0.2, 0.2))
            else:
                return f"unknown param {key!r}"
        return None

    def fault(self, name, detail=""):
        if name not in self.faults:
            self.faults.append(name)
        if detail:
            self.fault_detail = detail
        if name == "power_tripped":
            self.power_tripped = True
        if self.state != ESTOP:
            self._enter(ESTOP)

    # ------------------------------------------------------------------ helpers
    def _enter(self, state):
        previous = getattr(self, "state", None)
        self.state = state
        self.t_state = 0.0
        if state in (PASSIVE, ESTOP):
            self.pending_sit = False
            self.walk_requested = False
            self.shaper.reset()
            self.command_target = np.zeros(3)
            self.last_q = None
        elif state == STAND_UP:
            self.q_start = self.snapshot.q.copy()
            self.last_q = self.snapshot.q.copy()
        elif state == STAND:
            # Blend from what was commanded last (policy target / stand-up end pose).
            self.blend_from_q = self.last_q.copy() if self.last_q is not None else self.stand_pose.copy()
            self.blend_from_gains = self.gains if previous == WALK else self._stand_gains()
            self.blend_time = self.cfg["pose"]["stop_blend_s"] if previous == WALK else 0.0
            self.settle_time = self.cfg["pose"]["stand_settle_s"] if previous == WALK else 0.0
            self.walk_requested = False
            self.shaper.reset()
        elif state == WALK:
            self.walk_requested = False
            self.policy.reset()
            self.policy_target = self.stand_pose.copy()
            self.walk_ticks = 0
            self.zero_time = 0.0
        elif state == SIT_DOWN:
            self.pending_sit = False
            self.sit_from = self.last_q.copy() if self.last_q is not None else self.snapshot.q.copy()

    def _stand_gains(self):
        return float(self.cfg["pose"]["stand_kp"]), float(self.cfg["pose"]["stand_kd"])

    def _command(self, q, kp, kd):
        out = np.zeros((12, 5))
        out[:, 0] = q
        out[:, 3] = kp
        out[:, 4] = kd
        return out

    def _damping(self):
        out = np.zeros((12, 5))
        out[:, 0] = self.snapshot.q
        out[:, 4] = self.cfg["pose"]["damping_kd"]
        return out

    def _postprocess(self, q):
        q = np.clip(q, self.q_min, self.q_max)
        if self.last_q is not None:
            q = self.last_q + np.clip(q - self.last_q, -self.max_step, self.max_step)
        self.last_q = q
        return q

    # ------------------------------------------------------------------ main step
    snapshot = None
    gains = (0.0, 0.0)

    def update(self, snap, now):
        self.snapshot = snap
        self.tick += 1
        self.t_state += self.dt
        self.rpy = quat_to_rpy(snap.quat)
        self._monitor(snap, now)
        s = self.state

        if s in (PASSIVE, ESTOP):
            self.gains = (0.0, float(self.cfg["pose"]["damping_kd"]))
            self.output = self._damping() if self.motion_enabled else None
            return self.output

        pose = self.cfg["pose"]
        if s == STAND_UP:
            duration = float(pose["stand_up_s"])
            a = smoothstep(self.t_state / duration)
            q = self.q_start + (self.stand_pose - self.q_start) * a
            kp_stand, kd_stand = self._stand_gains()
            g = min(1.0, self.t_state / duration)
            self.gains = (pose["stand_up_kp_start"] + (kp_stand - pose["stand_up_kp_start"]) * g, kd_stand)
            if self.t_state >= duration + pose["stand_settle_s"]:
                self._enter(STAND)
        elif s == STAND:
            q, self.gains = self._stand_target()
            settled = self.t_state >= self.blend_time + self.settle_time
            if self.pending_sit and settled:
                self._enter(SIT_DOWN)
            elif settled and (self.walk_requested or (
                    self.cfg["command"]["auto_walk"] and np.any(self.command_target)
                    and not self.command_timed_out)):
                self._enter(WALK)
        elif s == WALK:
            q = self._walk(snap)
        else:  # SIT_DOWN
            q = self._sit()

        self.output = self._command(self._postprocess(q), *self.gains)
        return self.output

    def _stand_target(self):
        a = 1.0 if self.blend_time <= 0 else smoothstep(self.t_state / self.blend_time)
        q = self.blend_from_q + (self.stand_pose - self.blend_from_q) * a
        kp0, kd0 = self.blend_from_gains
        kp1, kd1 = self._stand_gains()
        return q, (kp0 + (kp1 - kp0) * a, kd0 + (kd1 - kd0) * a)

    def _walk(self, snap):
        cmd_cfg = self.cfg["command"]
        if self.walk_ticks % self.decimation == 0:
            period = self.dt * self.decimation
            operator = self.shaper.step(self.command_target, period)
            self.shaper.residual_active = self.policy.residual_active
            command = self.shaper.policy_command(operator, self.rpy[2], period)
            self.policy_target = self.policy.step(snap.q, snap.dq, snap.quat, command,
                                                  heading_rate=operator[2], reference=operator)
            self.policy_runs += 1
            self.zero_time = self.zero_time + period if self.shaper.is_zero() else 0.0
        self.walk_ticks += 1
        blend = float(self.cfg["pose"]["walk_blend_s"])
        a = 1.0 if blend <= 0 else smoothstep(self.t_state / blend)
        q = self.stand_pose + (self.policy_target - self.stand_pose) * a
        kp_s, kd_s = self._stand_gains()
        self.gains = (kp_s + (self.walk_kp - kp_s) * a, kd_s + (self.walk_kd - kd_s) * a)
        auto = float(cmd_cfg["auto_stand_after_s"])
        settled = (abs(self.shaper.correction) <= cmd_cfg["heading_settle_wz"]
                   or self.zero_time >= cmd_cfg["auto_stand_max_s"])
        if self.pending_sit or (auto > 0 and self.zero_time >= auto and settled
                                and not np.any(self.command_target)):
            self._enter(STAND)
            self.blend_from_q = q.copy()
        return q

    def _sit(self):
        pose = self.cfg["pose"]
        down, release = float(pose["sit_down_s"]), float(pose["sit_release_s"])
        kp_s, kd_s = self._stand_gains()
        a = smoothstep(self.t_state / down)
        q = self.sit_from + (self.sit_pose - self.sit_from) * a
        r = min(1.0, max(0.0, (self.t_state - down) / release))
        self.gains = (kp_s * (1 - r), kd_s + (pose["damping_kd"] - kd_s) * r)
        if self.t_state >= down + release:
            self._enter(PASSIVE)
        return q

    def _monitor(self, snap, now):
        lim = self.cfg["limits"]
        # Operator command timeout -> zero velocity (shaped ramp down, then auto stand).
        timeout = float(self.cfg["command"]["timeout_s"])
        if self.last_command_at is not None and now - self.last_command_at > timeout:
            if np.any(self.command_target):
                self.command_target = np.zeros(3)
            self.command_timed_out = True
        if self.state not in ACTIVE:
            self.tilt_time = 0.0
            return
        roll, pitch, _ = self.rpy
        if max(abs(roll), abs(pitch)) > lim["max_tilt"]:
            self.tilt_time += self.dt
            if self.tilt_time >= lim["tilt_hold_s"]:
                self.fault("tilt", f"roll={roll:.2f} pitch={pitch:.2f}")
        else:
            self.tilt_time = 0.0
        peak = float(np.max(np.abs(snap.dq)))
        if not np.isfinite(peak) or peak > lim["max_joint_velocity"]:
            self.fault("joint_velocity", f"max |dq|={peak:.1f}")

    # ------------------------------------------------------------------ status
    def status(self):
        return {
            "state": self.state,
            "faults": list(self.faults),
            "fault_detail": self.fault_detail,
            "motion_enabled": self.motion_enabled,
            "cmd_target": [round(float(x), 4) for x in self.command_target],
            "cmd_shaped": [round(float(x), 4) for x in self.shaper.output],
            "heading_correction": round(self.shaper.correction, 4),
            "heading_mode": self.shaper.heading_mode,
            "heading_effective": self.shaper.effective_mode(),
            "command_timed_out": self.command_timed_out,
            "kp": round(float(self.gains[0]), 3), "kd": round(float(self.gains[1]), 3),
            "walk_kp": self.walk_kp, "walk_kd": self.walk_kd,
            "residual": self.policy.residual_active,
            "residual_scale": self.policy.residual_scale,
            "turn_trim_active": bool(getattr(self.policy, "last_trimmed", False)),
            "turn_residual_active": bool(getattr(self.policy, "last_turn_residual", False)),
            "rpy": [round(x, 4) for x in self.rpy],
        }
