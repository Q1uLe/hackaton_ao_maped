"""Walk These Ways actor + adaptation module (numpy) with the team's optional residual.

Ported from participant/t3/go1_t3/policy.py. Weight files and the observation layout are
unchanged, so any residual npz trained for that code loads here. Differences:
  * no hidden switch to a static stand pose at |cmd| < 0.01 (the controller owns transitions,
    the policy keeps stepping in place with a zero command);
  * gains are not part of the policy output (the controller ramps them);
  * residual scale is a constructor argument (0 disables the residual network);
  * the heading reference used by the residual features can be integrated from a rate that
    differs from the commanded yaw rate (heading hold adds a correction to the command only).
"""

from pathlib import Path

import numpy as np

from .conventions import (DEFAULT_Q_POLICY, MOTOR_ORDER, POLICY_PERIOD, rotation_gravity)

WEIGHTS_DIR = Path(__file__).resolve().parent / "weights"
BASE_WEIGHTS = WEIGHTS_DIR / "walk_these_ways.npz"
RESIDUAL_WEIGHTS = WEIGHTS_DIR / "residual.npz"
ACTION_SCALE = np.tile([0.125, 0.25, 0.25], 4)
COMMAND_SCALE = np.array([2.0, 2.0, 0.25, 2.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.15, 0.3, 0.3, 1.0, 1.0, 1.0])
# vx, vy, wz, body height, gait freq, phase, offset, bound, duration, foot swing height,
# pitch, roll, stance width, stance length, aux reward
TROT = np.array([0, 0, 0, 0, 3.0, 0.5, 0, 0, 0.5, 0.08, 0, 0, 0.25, 0.4, 0])
RESIDUAL_SCALE = 0.35
HISTORY = 30
OBS = 70


def yaw_from_quat(quat):
    w, x, y, z = quat / np.linalg.norm(quat)
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def load_layers(archive, prefix, count):
    return tuple((np.ascontiguousarray(archive[f"{prefix}_{i}_w"], dtype=np.float32),
                  np.ascontiguousarray(archive[f"{prefix}_{i}_b"], dtype=np.float32))
                 for i in range(count))


def elu_network(layers, vector):
    for weights, biases in layers[:-1]:
        vector = weights @ vector + biases
        negative = vector < 0
        vector[negative] = np.expm1(vector[negative])
    weights, biases = layers[-1]
    return weights @ vector + biases


class WalkingPolicy:
    def __init__(self, base_weights=BASE_WEIGHTS, residual_weights=None,
                 residual_scale=RESIDUAL_SCALE, gait_frequency=3.0):
        with np.load(base_weights, allow_pickle=False) as archive:
            self.adaptation = load_layers(archive, "adaptation", 3)
            self.actor = load_layers(archive, "actor", 4)
        self.residual = None
        if residual_weights is not None:
            with np.load(residual_weights, allow_pickle=False) as archive:
                self.residual = load_layers(archive, "residual", 3)
        self.residual_scale = float(residual_scale)
        self.gait = TROT.copy()
        self.gait[4] = gait_frequency
        self.reset()

    @property
    def residual_active(self):
        return self.residual is not None and self.residual_scale > 0

    def reset(self):
        self.history = np.zeros((HISTORY, OBS), dtype=np.float32)
        self.previous = np.zeros(12)
        self.previous2 = np.zeros(12)
        self.clock = np.zeros(4)
        self.phase = 0.0
        self.heading = None
        self.last_target = DEFAULT_Q_POLICY[MOTOR_ORDER].copy()

    def observe(self, q, dq, quat, command, heading_rate):
        gait = self.gait.copy()
        gait[:3] = command
        obs = np.concatenate((rotation_gravity(quat), gait * COMMAND_SCALE,
                              q[MOTOR_ORDER] - DEFAULT_Q_POLICY, dq[MOTOR_ORDER] * 0.05,
                              self.previous, self.previous2, self.clock)).astype(np.float32)
        self.history[:-1] = self.history[1:]
        self.history[-1] = obs
        history = self.history.ravel()
        latent = elu_network(self.adaptation, history)
        action = elu_network(self.actor, np.concatenate((history, latent)))
        yaw = yaw_from_quat(quat)
        if self.heading is None:
            self.heading = yaw
        self.heading += heading_rate * POLICY_PERIOD
        error = yaw - self.heading
        features = np.concatenate((obs, action, [np.sin(error), np.cos(error) - 1])).astype(np.float32)
        return features, action

    def step(self, q, dq, quat, command, heading_rate=None):
        """One 50 Hz step. q, dq in wire order, quat wxyz, command (vx, vy, wz).

        Returns 12 joint position targets in wire order.
        """
        command = np.asarray(command, dtype=float)
        if heading_rate is None:
            heading_rate = command[2]
        features, action = self.observe(q, dq, quat, command, heading_rate)
        if self.residual_active:
            action = action + self.residual_scale * np.clip(elu_network(self.residual, features), -1.0, 1.0)
        self.previous2 = self.previous
        self.previous = np.clip(action, -10, 10)
        self.phase = (self.phase + POLICY_PERIOD * self.gait[4]) % 1.0
        phase, offset, bound = self.gait[5:8]
        foot_phase = self.phase + np.array([phase + offset + bound, offset, bound, phase])
        self.clock = np.sin(2 * np.pi * foot_phase)
        target = DEFAULT_Q_POLICY + ACTION_SCALE * self.previous
        self.last_target = target[MOTOR_ORDER]
        return self.last_target
