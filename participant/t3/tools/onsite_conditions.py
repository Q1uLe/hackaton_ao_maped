"""Reproduce the same simulated hardware variation in training and evaluation."""

from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass(frozen=True)
class Conditions:
    friction: float = 1.0
    damping: float = 1.0
    payload_kg: float = 0.0
    payload_x_m: float = 0.0
    payload_y_m: float = 0.0
    gain: float = 1.0
    delay: bool = False
    push_n: float = 0.0
    push_at_s: float = 2.0

    @classmethod
    def sample(cls, rng, level):
        return cls(
            friction=rng.uniform(1 - 0.45 * level, 1 + 0.25 * level),
            damping=rng.uniform(1 - 0.25 * level, 1 + 0.30 * level),
            payload_kg=rng.uniform(0.10, 0.75) * level,
            payload_x_m=rng.uniform(-0.02, 0.16),
            payload_y_m=rng.uniform(-0.07, 0.07),
            gain=rng.uniform(1 - 0.20 * level, 1 + 0.12 * level),
            delay=bool(rng.random() < 0.5 * level),
            push_n=rng.choice((-1, 1)) * rng.uniform(8, 29) * level,
            push_at_s=rng.uniform(1.7, 3.2),
        )


class Perturbation:
    def __init__(self, plant):
        self.trunk = plant.model.body("trunk").id
        model = plant.model
        self.mass = float(model.body_mass[self.trunk])
        self.center = model.body_ipos[self.trunk].copy()
        self.inertia = model.body_inertia[self.trunk].copy()
        self.previous = None

    def prepare(self, plant, conditions):
        self.conditions = conditions
        self.previous = None
        model = plant.model
        mass = self.mass + conditions.payload_kg
        model.body_mass[self.trunk] = mass
        offset = np.array([conditions.payload_x_m, conditions.payload_y_m, 0.14])
        displaced = offset - self.center
        model.body_ipos[self.trunk] = self.center + (conditions.payload_kg / mass) * displaced
        # Approximate added principal inertia of a point mass for small payloads.
        principal_offset = np.empty(3)
        mujoco.mju_rotVecQuat(principal_offset, displaced, model.body_iquat[self.trunk] * [1, -1, -1, -1])
        model.body_inertia[self.trunk] = self.inertia + (self.mass * conditions.payload_kg / mass) * (
            principal_offset @ principal_offset - principal_offset**2)
        mujoco.mj_setConst(model, plant.data)
        plant.data.xfrc_applied[self.trunk] = 0

    def target(self, command):
        conditions = self.conditions
        delayed = self.previous if conditions.delay and self.previous is not None else command
        self.previous = command
        if conditions.gain == 1:
            return delayed
        adjusted = delayed.copy()
        adjusted[:, 3:5] *= conditions.gain
        return adjusted

    def push(self, plant, elapsed, heading):
        force = self.conditions.push_n if 0 <= elapsed - self.conditions.push_at_s < 0.14 else 0
        plant.data.xfrc_applied[self.trunk, :2] = (-heading[1] * force, heading[0] * force)
