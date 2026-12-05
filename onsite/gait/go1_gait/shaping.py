"""Operator velocity command: clamp, deadband, ratio-preserving slew limit, heading control."""

import math

import numpy as np

from .conventions import wrap_angle


class CommandShaper:
    def __init__(self, cfg):
        self.low = np.array([cfg["vx"][0], cfg["vy"][0], cfg["wz"][0]], dtype=float)
        self.high = np.array([cfg["vx"][1], cfg["vy"][1], cfg["wz"][1]], dtype=float)
        self.deadband = float(cfg["deadband"])
        self.accel = np.array(cfg["accel"], dtype=float)
        self.heading_mode = str(cfg["heading_mode"])
        self.heading_kp = float(cfg["heading_kp"])
        self.heading_max = float(cfg["heading_max_wz"])
        self.heading_max_error = float(cfg["heading_max_error"])
        self.policy_wz_max = float(cfg["policy_wz_max"])
        self.turn_vx_bias = float(cfg["turn_vx_bias"])
        self.reset()

    def reset(self):
        self.output = np.zeros(3)
        self.heading_ref = None
        self.correction = 0.0
        self.turn_seen = False

    def clamp(self, command):
        command = np.asarray(command, dtype=float)
        if command.shape != (3,) or not np.isfinite(command).all():
            return np.zeros(3)
        command = np.clip(command, self.low, self.high)
        command[np.abs(command) < self.deadband] = 0.0
        return command

    def step(self, target, dt):
        """Move the output toward the clamped target. All axes reach it at the same time,
        so a constant v/w ratio (arc radius) is kept during ramps."""
        target = self.clamp(target)
        delta = target - self.output
        duration = np.max(np.abs(delta) / self.accel)
        if duration <= dt:
            self.output = target
        else:
            self.output = self.output + delta * (dt / duration)
        return self.output

    def heading_correction(self, operator, yaw, dt):
        """Yaw-rate correction added to the policy command (called at the policy rate).

        mode "auto":  "turns" if the residual is active, else "track" (default).
        mode "off":   none.
        mode "turns": like "track", but only after a non-zero wz was commanded in this WALK
                      (straight segments are left to the policy; meant for the residual,
                      which has its own heading-error inputs).
        mode "hold":  hold the IMU yaw while the operator's wz is zero and vx/vy are not.
        mode "track": a heading reference integrates the operator's wz; the correction is
                      heading_kp * (reference - yaw). The robot then turns by the commanded
                      angle (turn in place) and with the commanded yaw rate (arc), even if
                      the policy alone under-turns. The reference is kept within
                      heading_max_error of the measured yaw (no wind-up).
        operator is the shaped command, yaw the IMU yaw (rad).
        """
        moving = abs(operator[0]) > 1e-3 or abs(operator[1]) > 1e-3
        mode = self.effective_mode()
        self.turn_seen = self.turn_seen or operator[2] != 0.0
        if mode == "track" or (mode == "turns" and self.turn_seen):
            if self.heading_ref is None:
                self.heading_ref = yaw
            self.heading_ref += operator[2] * dt
            error = wrap_angle(self.heading_ref - yaw)
            error = float(np.clip(error, -self.heading_max_error, self.heading_max_error))
            self.heading_ref = yaw + error
        elif mode == "hold" and operator[2] == 0.0 and moving:
            if self.heading_ref is None:
                self.heading_ref = yaw
            error = wrap_angle(self.heading_ref - yaw)
        else:
            self.heading_ref = None
            self.correction = 0.0
            return 0.0
        self.correction = float(np.clip(self.heading_kp * error, -self.heading_max, self.heading_max))
        return self.correction

    def effective_mode(self):
        """'auto' = 'turns' with the residual (it holds heading itself; an external heading
        loop made it crab sideways in MuJoCo), 'track' for the pretrained policy."""
        if self.heading_mode == "auto":
            return "turns" if self.residual_active else "track"
        return self.heading_mode

    residual_active = False

    def policy_command(self, operator, yaw, dt):
        """Command passed to the policy: shaped operator command + heading correction
        + optional forward bias while turning in place."""
        command = operator.copy()
        command[2] = float(np.clip(command[2] + self.heading_correction(operator, yaw, dt),
                                   -self.policy_wz_max, self.policy_wz_max))
        if command[0] == 0.0 and command[1] == 0.0 and operator[2] != 0.0:
            command[0] = self.turn_vx_bias
        return command

    def is_zero(self):
        return not np.any(self.output)


def arc_radius(vx, wz):
    return math.inf if abs(wz) < 1e-9 else abs(vx) / abs(wz)
