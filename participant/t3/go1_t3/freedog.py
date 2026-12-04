"""Adapt Go1 observations and joint targets to FreeDog Safety Beta 3."""

import numpy as np

from .control import JOINT_NAMES, SERVO_MODE
from .safety import SelfCollision


class CollisionChecker:
    """Provide the SDK with the Go1 collision model used by our MuJoCo trials."""

    def __init__(self):
        self.geometry = SelfCollision()
        self.available = True

    def check_path(self, start, target):
        start = np.asarray(start, dtype=float)
        target = np.asarray(target, dtype=float)
        shape = (len(JOINT_NAMES),)
        if start.shape != shape or target.shape != shape:
            return False
        if not np.isfinite(start).all() or not np.isfinite(target).all():
            return False
        return not self.geometry.collides(start) and self.geometry.transition_is_safe(start, target)


def policy_state(state):
    motors = list(state.motorState[:len(JOINT_NAMES)])
    if len(motors) != len(JOINT_NAMES):
        raise ValueError("Go1 telemetry must contain 12 motors")
    q, dq = np.asarray([(motor.q, motor.dq) for motor in motors], dtype=float).T
    quat = np.asarray(state.imu.quaternion, dtype=float)
    if not np.isfinite(q).all() or not np.isfinite(dq).all():
        raise ValueError("nonfinite joint telemetry")
    if quat.shape != (4,) or not np.isfinite(quat).all() or np.linalg.norm(quat) <= 1e-6:
        raise ValueError("invalid WXYZ orientation")
    return q, dq, quat


def motor_targets(command):
    from ucl.complex import motorCmd

    if command.shape != (len(JOINT_NAMES), 5) or not np.isfinite(command).all():
        raise ValueError("expected 12 finite [q, dq, tau, kp, kd] commands")
    return [motorCmd(mode=SERVO_MODE, q=float(q), dq=float(dq), tau=float(tau),
                     Kp=float(kp), Kd=float(kd)) for q, dq, tau, kp, kd in command]


def make_client(*, local, peer, state_timeout, command_timeout, power_factor=9):
    from ucl.go1 import Go1Client

    return Go1Client(local=tuple(local), peer=tuple(peer), state_timeout=state_timeout,
                     command_timeout=command_timeout, power_factor=power_factor,
                     collision=CollisionChecker())
