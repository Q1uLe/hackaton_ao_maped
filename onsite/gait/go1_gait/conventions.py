"""Joint order, limits and small math helpers shared by the runtime and the emulator.

Wire order (SDK, LowCmd/LowState): FR, FL, RR, RL x (hip, thigh, calf).
Policy order (Walk These Ways):     FL, FR, RL, RR x (hip, thigh, calf).
"""

import math

import numpy as np

JOINT_NAMES = tuple(f"{leg}_{joint}_joint" for leg in ("FR", "FL", "RR", "RL")
                    for joint in ("hip", "thigh", "calf"))
# wire <-> policy permutation; it is its own inverse.
MOTOR_ORDER = np.array([3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8])

# Joint ranges of the organizers' Go1 MJCF (same numbers as the team's SafetyBlock).
JOINT_MIN = np.tile([-0.863, -0.686, -2.818], 4)
JOINT_MAX = np.tile([0.863, 4.501, -0.888], 4)
TORQUE_LIMIT = np.tile([23.7, 23.7, 35.55], 4)

# Policy nominal pose (policy order) and the same pose in wire order.
DEFAULT_Q_POLICY = np.array([0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 1.0, -1.5, -0.1, 1.0, -1.5])
DEFAULT_Q_WIRE = DEFAULT_Q_POLICY[MOTOR_ORDER]

SERVO_MODE = 10
CONTROL_PERIOD = 0.002   # 500 Hz send loop
POLICY_DECIMATION = 10   # policy at 50 Hz
POLICY_PERIOD = CONTROL_PERIOD * POLICY_DECIMATION


def rotation_gravity(quat):
    """World unit gravity in the body frame, quaternion wxyz."""
    w, x, y, z = quat / np.linalg.norm(quat)
    return np.array([2 * (w * y - x * z), -2 * (y * z + w * x), 2 * (x * x + y * y) - 1])


def quat_to_rpy(quat):
    w, x, y, z = quat
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def wrap_angle(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def smoothstep(s):
    s = min(1.0, max(0.0, s))
    return s * s * (3 - 2 * s)
