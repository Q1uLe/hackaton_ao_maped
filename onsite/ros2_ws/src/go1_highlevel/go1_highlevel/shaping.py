"""Pure logic (no ROS, no sockets): command shaping and mode sequencing."""
import math
from dataclasses import dataclass
from typing import Optional, Tuple

# HighCmd mode / gait values (ucl.enums.MotorModeHigh / GaitType)
MODE_IDLE = 0
MODE_FORCE_STAND = 1
MODE_VEL_WALK = 2
MODE_STAND_DOWN = 5
MODE_STAND_UP = 6
GAIT_IDLE = 0
GAIT_TROT = 1

Vel = Tuple[float, float, float]


def _clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


@dataclass
class ShaperConfig:
    max_vx: float = 0.35
    max_vy: float = 0.25
    max_wz: float = 0.7
    acc_lin: float = 1.0          # m/s^2, 0 disables the ramp
    acc_ang: float = 2.0          # rad/s^2, 0 disables the ramp
    min_linear_speed: float = 0.15   # 0 disables the lift
    min_angular_speed: float = 0.3   # 0 disables the lift
    zero_eps: float = 1e-3


class Shaper:
    """Clamp, lift to the minimum step speed, limit acceleration."""

    def __init__(self, cfg: ShaperConfig):
        self.cfg = cfg
        self.out: Vel = (0.0, 0.0, 0.0)

    def reset(self):
        self.out = (0.0, 0.0, 0.0)

    def _clamp3(self, vx, vy, wz) -> Vel:
        c = self.cfg
        return (_clamp(vx, c.max_vx), _clamp(vy, c.max_vy), _clamp(wz, c.max_wz))

    def limit(self, vx: float, vy: float, wz: float) -> Vel:
        """Static part: sanitise, clamp, minimum-speed lift (no ramp)."""
        c = self.cfg
        if not all(math.isfinite(v) for v in (vx, vy, wz)):
            return (0.0, 0.0, 0.0)
        vx, vy, wz = self._clamp3(vx, vy, wz)
        lin = math.hypot(vx, vy)
        if lin < c.zero_eps:
            vx = vy = lin = 0.0
        if abs(wz) < c.zero_eps:
            wz = 0.0
        if lin > 0.0:
            if c.min_linear_speed > 0.0 and lin < c.min_linear_speed:
                k = c.min_linear_speed / lin
                vx, vy = vx * k, vy * k
        elif wz != 0.0 and c.min_angular_speed > 0.0 and abs(wz) < c.min_angular_speed:
            wz = math.copysign(c.min_angular_speed, wz)
        vx, vy, wz = self._clamp3(vx, vy, wz)
        return (vx, vy, wz)

    def step(self, raw: Vel, dt: float) -> Vel:
        """Full shaping with the acceleration limit; returns the command to send."""
        c = self.cfg
        target = self.limit(*raw)
        tx, ty, tw = target
        ox, oy, ow = self.out
        dt = max(0.0, min(dt, 0.1))
        if c.acc_lin > 0.0:
            dx, dy = tx - ox, ty - oy
            d = math.hypot(dx, dy)
            lim = c.acc_lin * dt
            if d > lim:
                ox, oy = ox + dx * lim / d, oy + dy * lim / d
            else:
                ox, oy = tx, ty
        else:
            ox, oy = tx, ty
        if c.acc_ang > 0.0:
            ow += _clamp(tw - ow, c.acc_ang * dt)
        else:
            ow = tw
        # Keep the ramp from sitting in the dead zone below the step threshold.
        lin = math.hypot(ox, oy)
        t_lin = math.hypot(tx, ty)
        if c.min_linear_speed > 0.0 and 0.0 < lin < c.min_linear_speed:
            if t_lin > 0.0:
                ox, oy = ox * c.min_linear_speed / lin, oy * c.min_linear_speed / lin
            else:
                ox = oy = 0.0
        if c.min_angular_speed > 0.0 and math.hypot(ox, oy) == 0.0 and 0.0 < abs(ow) < c.min_angular_speed:
            ow = math.copysign(c.min_angular_speed, ow) if tw != 0.0 else 0.0
        if abs(ow) < c.zero_eps:
            ow = 0.0
        self.out = (ox, oy, ow)
        return self.out


@dataclass
class Frame:
    mode: int
    gait: int
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


@dataclass
class SequencerConfig:
    start_stand_duration: float = 3.0
    stand_up_duration: float = 3.0
    idle_stand_delay: float = 2.0
    shutdown_time: float = 0.2      # zero velocity, then the same time of FORCE_STAND


class Sequencer:
    """Mode state machine. update() returns the frame to send, or None (send nothing)."""
    DISABLED = 'disabled'
    STARTING = 'starting'
    STAND = 'stand'
    WALK = 'walk'
    STANDING_UP = 'standing_up'
    DOWN = 'down'
    STOPPING = 'stopping'

    def __init__(self, cfg: SequencerConfig):
        self.cfg = cfg
        self.state = self.DISABLED
        self._t0 = 0.0
        self._neutral_pending = False
        self._zero_since: Optional[float] = None
        self._prev_walk = False

    @property
    def accepts_motion(self) -> bool:
        return self.state in (self.STAND, self.WALK)

    def enable(self, now: float):
        if self.state in (self.DISABLED, self.STOPPING):
            self.state = self.STARTING
            self._t0 = now
            self._neutral_pending = True

    def disable(self, now: float):
        if self.state in (self.DISABLED, self.STOPPING):
            return
        self._prev_walk = self.state == self.WALK
        self.state = self.STOPPING
        self._t0 = now

    def stand_up(self, now: float):
        if self.state not in (self.DISABLED, self.STOPPING):
            self.state = self.STANDING_UP
            self._t0 = now

    def stand_down(self, now: float):
        if self.state not in (self.DISABLED, self.STOPPING):
            self.state = self.DOWN

    def update(self, now: float, v: Vel) -> Optional[Frame]:
        c = self.cfg
        moving = any(abs(x) > 0.0 for x in v)
        if self.state == self.DISABLED:
            return None
        if self.state == self.STARTING:
            if self._neutral_pending:
                self._neutral_pending = False
                return Frame(MODE_IDLE, GAIT_IDLE)
            if now - self._t0 < c.start_stand_duration:
                return Frame(MODE_FORCE_STAND, GAIT_IDLE)
            self.state = self.STAND
        if self.state == self.STANDING_UP:
            if now - self._t0 < c.stand_up_duration:
                return Frame(MODE_STAND_UP, GAIT_IDLE)
            self.state = self.STAND
        if self.state == self.DOWN:
            return Frame(MODE_STAND_DOWN, GAIT_IDLE)
        if self.state == self.STOPPING:
            dt = now - self._t0
            if dt < c.shutdown_time and self._prev_walk:
                return Frame(MODE_VEL_WALK, GAIT_TROT)
            if dt < 2 * c.shutdown_time:
                return Frame(MODE_FORCE_STAND, GAIT_IDLE)
            self.state = self.DISABLED
            return None
        if self.state == self.STAND:
            if not moving:
                return Frame(MODE_FORCE_STAND, GAIT_IDLE)
            self.state = self.WALK
            self._zero_since = None
        if self.state == self.WALK:
            if moving:
                self._zero_since = None
                return Frame(MODE_VEL_WALK, GAIT_TROT, *v)
            if self._zero_since is None:
                self._zero_since = now
            if now - self._zero_since >= c.idle_stand_delay:
                self.state = self.STAND
                return Frame(MODE_FORCE_STAND, GAIT_IDLE)
            return Frame(MODE_VEL_WALK, GAIT_TROT)
        return None
