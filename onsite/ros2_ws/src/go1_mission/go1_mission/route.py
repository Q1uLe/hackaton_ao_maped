"""Route file parsing. ROS-free.

YAML format (top-level list or a dict with key `route`):

  defaults: {timeout_s: 90, retries: 1}      # optional
  route:
    - {type: goto, x: 1.0, y: 2.0, yaw: 1.57, timeout_s: 90, retries: 1, name: room_a}
    - {type: spin, angle: 6.283, step: 1.571, pause_s: 1.0, timeout_s: 40}
    - {type: wait, seconds: 3}

`yaw_deg` / `angle_deg` are accepted instead of radians. A spin with `step` is expanded into
several spins of `step` radians separated by waits of `pause_s` (stop-and-look sweep without
motion blur); if one sub-spin fails the rest of that spin item is skipped (same `group`).
"""
import math
from dataclasses import dataclass

import yaml


class RouteError(ValueError):
    pass


@dataclass
class Item:
    type: str                 # goto | spin | wait
    name: str = ''
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    angle: float = 0.0
    seconds: float = 0.0
    timeout_s: float = 90.0
    retries: int = 1
    group: int = -1           # sub-items of one expanded spin share a group
    final: bool = False
    qz: float = None          # optional explicit quaternion (final goal from RViz2)
    qw: float = None

    def describe(self):
        if self.type == 'goto':
            return '%s goto(%.2f, %.2f, yaw=%.2f)' % (self.name or 'item', self.x, self.y, self.yaw)
        if self.type == 'spin':
            return '%s spin(%.2f rad)' % (self.name or 'item', self.angle)
        return '%s wait(%.1f s)' % (self.name or 'item', self.seconds)


def _num(d, key, i, default=None):
    if key not in d:
        if default is None:
            raise RouteError('item %d (%s): missing "%s"' % (i, d.get('type'), key))
        return default
    try:
        v = float(d[key])
    except (TypeError, ValueError):
        raise RouteError('item %d: "%s" must be a number, got %r' % (i, key, d[key]))
    if not math.isfinite(v):
        raise RouteError('item %d: "%s" is not finite' % (i, key))
    return v


def parse_route(data, default_timeout=90.0, default_retries=1):
    """Turn loaded YAML data into a flat list of Items."""
    if data is None:
        return []
    defaults = {}
    if isinstance(data, dict):
        defaults = data.get('defaults') or {}
        data = data.get('route')
        if data is None:
            return []
    if not isinstance(data, list):
        raise RouteError('route must be a list')
    timeout0 = float(defaults.get('timeout_s', default_timeout))
    retries0 = int(defaults.get('retries', default_retries))
    items = []
    for i, d in enumerate(data):
        if not isinstance(d, dict) or 'type' not in d:
            raise RouteError('item %d: must be a mapping with "type"' % i)
        t = str(d['type']).lower()
        name = str(d.get('name', 'item%d' % i))
        timeout = _num(d, 'timeout_s', i, timeout0)
        retries = int(_num(d, 'retries', i, retries0))
        if timeout <= 0 or retries < 0:
            raise RouteError('item %d: timeout_s must be > 0 and retries >= 0' % i)
        if t == 'goto':
            yaw = math.radians(_num(d, 'yaw_deg', i)) if 'yaw_deg' in d else _num(d, 'yaw', i, 0.0)
            items.append(Item('goto', name, x=_num(d, 'x', i), y=_num(d, 'y', i), yaw=yaw,
                              timeout_s=timeout, retries=retries))
        elif t == 'spin':
            angle = math.radians(_num(d, 'angle_deg', i)) if 'angle_deg' in d else _num(d, 'angle', i)
            if angle == 0.0:
                raise RouteError('item %d: spin angle is 0' % i)
            step = abs(_num(d, 'step', i, 0.0))
            pause = _num(d, 'pause_s', i, 1.0)
            if step <= 0.0 or step >= abs(angle):
                items.append(Item('spin', name, angle=angle, timeout_s=timeout, retries=retries,
                                  group=i))
            else:
                n = int(math.ceil(abs(angle) / step - 1e-9))
                sign = 1.0 if angle > 0 else -1.0
                for k in range(n):
                    part = min(step, abs(angle) - k * step)
                    items.append(Item('spin', '%s.%d' % (name, k), angle=sign * part,
                                      timeout_s=timeout, retries=retries, group=i))
                    if pause > 0:
                        items.append(Item('wait', '%s.p%d' % (name, k), seconds=pause, group=i))
        elif t == 'wait':
            items.append(Item('wait', name, seconds=_num(d, 'seconds', i), group=-1))
        else:
            raise RouteError('item %d: unknown type %r' % (i, t))
    return items


def load_route(path, **kw):
    if not path:
        return []
    with open(path) as f:
        data = yaml.safe_load(f)
    return parse_route(data, **kw)


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(qz, qw, qx=0.0, qy=0.0):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
