"""Odometry from HighState: use the robot's position, or integrate its velocity."""
import math
from typing import Optional, Tuple


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class OdomEstimator:
    """Planar odometry in the `odom` frame, starting at (0, 0, 0) (if zero_at_start).

    source:         'position'  - HighState.position (x, y), yaw from the IMU
                    'integrate' - integrate HighState.velocity with the IMU yaw
    velocity_frame: 'body'  - HighState.velocity is in the body frame
                    'world' - it is in the robot's inertial frame (same as position)
    Both are hypotheses to check on the robot (see README).
    """

    def __init__(self, source='position', velocity_frame='body', zero_at_start=True):
        if source not in ('position', 'integrate'):
            raise ValueError(f'odom_source must be position|integrate, got {source}')
        if velocity_frame not in ('body', 'world'):
            raise ValueError(f'velocity_frame must be body|world, got {velocity_frame}')
        self.source = source
        self.velocity_frame = velocity_frame
        self.zero_at_start = zero_at_start
        self.reset()

    def reset(self):
        self.x = self.y = self.yaw = 0.0
        self.vx = self.vy = self.wz = 0.0   # body-frame twist
        self._yaw0 = 0.0
        self._p0 = (0.0, 0.0)
        self._t_last: Optional[float] = None
        self._started = False

    def update(self, t: float, pos_xy: Tuple[float, float], vel_xy: Tuple[float, float],
               yaw_imu: float, yaw_rate: float):
        if not self._started:
            self._started = True
            if self.zero_at_start:
                self._yaw0 = yaw_imu
                self._p0 = (pos_xy[0], pos_xy[1])
        yaw = wrap(yaw_imu - self._yaw0)
        if self.velocity_frame == 'body':
            vbx, vby = vel_xy
        else:
            c, s = math.cos(yaw_imu), math.sin(yaw_imu)
            vbx = c * vel_xy[0] + s * vel_xy[1]
            vby = -s * vel_xy[0] + c * vel_xy[1]
        if self.source == 'position':
            dx, dy = pos_xy[0] - self._p0[0], pos_xy[1] - self._p0[1]
            c, s = math.cos(-self._yaw0), math.sin(-self._yaw0)
            self.x = c * dx - s * dy
            self.y = s * dx + c * dy
        else:
            if self._t_last is not None:
                dt = max(0.0, min(t - self._t_last, 0.5))
                c, s = math.cos(yaw), math.sin(yaw)
                self.x += (c * vbx - s * vby) * dt
                self.y += (s * vbx + c * vby) * dt
        self._t_last = t
        self.yaw = yaw
        self.vx, self.vy, self.wz = vbx, vby, yaw_rate
