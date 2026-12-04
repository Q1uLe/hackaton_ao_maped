"""Use the Go1 trot for the onsite course with an optional turn-in-place trim."""

import numpy as np

from .policy import BASE_WEIGHTS, RESIDUAL_WEIGHTS, WalkingPolicy


TURN_RAD_S = 0.55
TURN_TRIM_MPS = ((-0.28, 0.05), (-0.32, 0.08))


def trim_turn(velocity):
    """Compensate translation at the selected turn rate in either direction."""
    vx, vy, yaw = velocity
    if abs(vx) >= 0.01 or abs(vy) >= 0.01 or abs(abs(yaw) - TURN_RAD_S) > 0.01:
        return velocity
    dx, dy = TURN_TRIM_MPS[int(yaw > 0)]
    return np.array([dx, dy, yaw])


class OnsiteWalkingPolicy(WalkingPolicy):
    def __init__(self, base_weights=BASE_WEIGHTS, residual_weights=RESIDUAL_WEIGHTS):
        super().__init__(base_weights=base_weights, residual_weights=residual_weights)

    def step(self, q, dq, quat, velocity):
        return super().step(q, dq, quat, trim_turn(velocity))
