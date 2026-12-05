"""Walk These Ways actor + adaptation module (numpy) with the team's optional residual.

Ported from participant/t3/go1_t3/policy.py. Weight files and the observation layout are
unchanged, so any residual npz trained for that code loads here. Differences:
  * no hidden switch to a static stand pose at |cmd| < 0.01 (the controller owns transitions,
    the policy keeps stepping in place with a zero command);
  * gains are not part of the policy output (the controller ramps them);
  * residual scale is a constructor argument (0 disables the residual network);
  * the heading reference used by the residual features can be integrated from a rate that
    differs from the commanded yaw rate (heading hold adds a correction to the command only).

On-site variant (participant/t3/go1_t3/onsite_policy.py, OnsiteWalkingPolicy): a second
residual used while turning in place and a "turn trim" that replaces vx/vy of an in-place
turn at exactly +-trim rate with a fixed table (drift compensation learned on site). Both are
optional constructor arguments here; the selection is done on the operator command
(`reference`), so an added heading correction does not change which residual/trim is used.
"""

from pathlib import Path

import numpy as np

from .conventions import (DEFAULT_Q_POLICY, MOTOR_ORDER, POLICY_PERIOD, rotation_gravity)

WEIGHTS_DIR = Path(__file__).resolve().parent / "weights"
BASE_WEIGHTS = WEIGHTS_DIR / "walk_these_ways.npz"
RESIDUAL_WEIGHTS = WEIGHTS_DIR / "residual.npz"
ONSITE_RESIDUAL_WEIGHTS = WEIGHTS_DIR / "onsite_robust_residual.npz"
# Team values (go1_t3/onsite_policy.py): (vx, vy) for wz < 0 and for wz > 0.
TURN_TRIM = {"rate": 0.55, "tolerance": 0.01, "negative": [-0.28, 0.05], "positive": [-0.32, 0.08]}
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
                 residual_scale=RESIDUAL_SCALE, gait_frequency=3.0, turn_residual_weights=None,
                 turn_trim=None):
        with np.load(base_weights, allow_pickle=False) as archive:
            self.adaptation = load_layers(archive, "adaptation", 3)
            self.actor = load_layers(archive, "actor", 4)
        self.residual = None
        if residual_weights is not None:
            with np.load(residual_weights, allow_pickle=False) as archive:
                self.residual = load_layers(archive, "residual", 3)
        self.turn_residual = None
        if turn_residual_weights is not None:
            with np.load(turn_residual_weights, allow_pickle=False) as archive:
                self.turn_residual = load_layers(archive, "residual", 3)
        self.turn_trim = None
        if turn_trim:
            self.turn_trim = (float(turn_trim["rate"]), float(turn_trim.get("tolerance", 0.01)),
                              np.array(turn_trim["negative"], dtype=float),
                              np.array(turn_trim["positive"], dtype=float))
        self.residual_scale = float(residual_scale)
        self.last_trimmed = False
        self.last_turn_residual = False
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

    def select(self, command, reference):
        """Team semantics of OnsiteWalkingPolicy.step: an in-place turn (|vx|,|vy| < 0.01 <=
        |wz| of the reference command) uses the turn residual; at |wz| == rate +- tolerance
        vx, vy are replaced by the trim table. Returns (command, residual)."""
        vx, vy, wz = reference
        turning = max(abs(vx), abs(vy)) < 0.01 <= abs(wz)
        residual = self.residual
        self.last_turn_residual = turning and self.turn_residual is not None
        if self.last_turn_residual:
            residual = self.turn_residual
        self.last_trimmed = False
        if turning and self.turn_trim is not None:
            rate, tolerance, negative, positive = self.turn_trim
            if abs(abs(wz) - rate) <= tolerance:
                command = command.copy()
                command[:2] = positive if wz > 0 else negative
                self.last_trimmed = True
        return command, residual

    def step(self, q, dq, quat, command, heading_rate=None, reference=None):
        """One 50 Hz step. q, dq in wire order, quat wxyz, command (vx, vy, wz) passed to the
        policy, reference = operator command for residual/trim selection (default command).

        Returns 12 joint position targets in wire order.
        """
        command = np.asarray(command, dtype=float)
        reference = command if reference is None else np.asarray(reference, dtype=float)
        if heading_rate is None:
            heading_rate = command[2]
        command, residual = self.select(command, reference)
        features, action = self.observe(q, dq, quat, command, heading_rate)
        if residual is not None and self.residual_scale > 0:
            action = action + self.residual_scale * np.clip(elu_network(residual, features), -1.0, 1.0)
        self.previous2 = self.previous
        self.previous = np.clip(action, -10, 10)
        self.phase = (self.phase + POLICY_PERIOD * self.gait[4]) % 1.0
        phase, offset, bound = self.gait[5:8]
        foot_phase = self.phase + np.array([phase + offset + bound, offset, bound, phase])
        self.clock = np.sin(2 * np.pi * foot_phase)
        target = DEFAULT_Q_POLICY + ACTION_SCALE * self.previous
        self.last_target = target[MOTOR_ORDER]
        return self.last_target
