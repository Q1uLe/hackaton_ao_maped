"""HighCmd / HighState encoding via the FreeDog SDK (ucl) and the UDP link."""
import errno
import math
import socket
import threading
import time
from typing import Optional

try:
    from ucl.enums import GaitType, MotorModeHigh
    from ucl.highCmd import highCmd
    from ucl.highState import highState
    from ucl.unitreeConnection import unitreeConnection
except ImportError as exc:  # pragma: no cover
    raise ImportError(
        "FreeDog SDK ('ucl') not found. Install the free_dog_unitree_safety wheel "
        "(pip3 install --user <wheel>)") from exc

from .shaping import Frame

HIGHSTATE_LEN = 1087
HIGHCMD_LEN = 129
HEAD = b'\xfe\xef'


class CmdEncoder:
    """Frame -> wire bytes. The result is cached while the frame does not change."""

    def __init__(self, scale_linear: float = 1.0, scale_angular: float = 1.0):
        # Wire value = physical value / scale. The organizers' example treats the wire
        # value as m/s (scale 1.0). Unitree's own docs describe -1..1: check on the robot.
        self.scale_linear = scale_linear
        self.scale_angular = scale_angular
        self._cmd = highCmd()
        self._key = None
        self._wire = None

    def encode(self, f: Frame) -> bytes:
        key = (f.mode, f.gait, f.vx, f.vy, f.wz, self.scale_linear, self.scale_angular)
        if key != self._key:
            c = self._cmd
            c.mode = f.mode
            c.gaitType = f.gait
            c.velocity = [f.vx / self.scale_linear, f.vy / self.scale_linear]
            c.yawSpeed = f.wz / self.scale_angular
            self._wire = bytes(c.buildCmd())
            self._key = key
        return self._wire


class StateDecoder:
    """Validates and decodes a 1087-byte HighState frame with the SDK parser."""

    def __init__(self):
        self._st = highState()

    @staticmethod
    def valid(pkt: bytes) -> bool:
        return len(pkt) == HIGHSTATE_LEN and pkt[:2] == HEAD

    def decode(self, pkt: bytes) -> dict:
        st = self._st
        st.parseData(pkt)
        imu = st.imu
        return {
            'quat': tuple(imu.quaternion),      # w, x, y, z
            'gyro': tuple(imu.gyroscope),
            'accel': tuple(imu.accelerometer),
            'rpy': tuple(imu.rpy),
            'position': tuple(st.position),
            'velocity': tuple(st.velocity),
            'yaw_speed': float(st.yawSpeed),
            'mode': int(st.mode),
            'gait': int(st.gaitType),
            'foot_force': [int(x) for x in st.footForce],
            'soc': int(st.bms.SOC),
            'bms_status': int(st.bms.bms_status),
            'bms_current_ma': int(st.bms.current),
        }


class UdpLink:
    """UDP socket to Legged_sport. Never raises; counts errors and reconnects."""

    def __init__(self, robot_ip, robot_port, local_ip, local_port, log):
        self.robot_ip, self.robot_port = robot_ip, robot_port
        self.local_ip, self.local_port = local_ip, local_port
        self.log = log
        self.errors = 0
        self._conn = None
        self._next_retry = 0.0
        self._lock = threading.Lock()
        self._last_log = 0.0
        self.ensure()

    def _warn(self, msg):
        now = time.monotonic()
        if now - self._last_log > 5.0:
            self._last_log = now
            self.log(msg)

    def ensure(self):
        if self._conn is not None or time.monotonic() < self._next_retry:
            return
        with self._lock:
            if self._conn is not None:
                return
            try:
                conn = unitreeConnection(
                    (self.local_port, self.robot_ip, self.robot_port, self.local_ip))
                conn.sock.bind((self.local_ip, self.local_port))
                conn.sock.settimeout(0.2)
                self._conn = conn
            except OSError as e:
                self.errors += 1
                self._next_retry = time.monotonic() + 1.0
                self._warn(f'UDP open/bind failed ({self.local_ip!r}:{self.local_port}): {e}')

    def _drop(self):
        with self._lock:
            if self._conn is not None:
                try:
                    self._conn.sock.close()
                except OSError:
                    pass
                self._conn = None
            self._next_retry = time.monotonic() + 1.0

    def send(self, wire: bytes) -> bool:
        conn = self._conn
        if conn is None:
            self.ensure()
            return False
        try:
            conn.sock.sendto(wire, (self.robot_ip, self.robot_port))
            return True
        except OSError as e:
            self.errors += 1
            self._warn(f'UDP send failed: {e}')
            if e.errno in (errno.EBADF, errno.ENOTSOCK):
                self._drop()
            return False

    def recv(self) -> Optional[bytes]:
        conn = self._conn
        if conn is None:
            time.sleep(0.1)
            self.ensure()
            return None
        try:
            data, addr = conn.sock.recvfrom(2048)
        except socket.timeout:
            return None
        except OSError as e:
            self.errors += 1
            self._warn(f'UDP recv failed: {e}')
            if e.errno in (errno.EBADF, errno.ENOTSOCK):
                self._drop()
            time.sleep(0.05)
            return None
        if addr[0] != self.robot_ip:
            return None
        return data

    def close(self):
        self._drop()


def yaw_from_quat_wxyz(q) -> Optional[float]:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(n) or n < 0.5:
        return None
    w, x, y, z = w / n, x / n, y / n, z / n
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
