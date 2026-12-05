#!/usr/bin/env python3
"""Fake Legged_sport: UDP server that speaks the HighCmd/HighState protocol of the Go1.

It parses HighCmd frames by raw offsets (checking head, length and CRC with the SDK's genCrc),
integrates a simple holonomic model with first-order lag, does not start walking below a
threshold (default 0.1 m/s, as observed by the organizers) and answers with 1087-byte
HighState frames that ucl.highState.parseData decodes. For tests only, never for the robot.
"""
import argparse
import json
import math
import os
import signal
import socket
import struct
import threading
import time

from ucl.common import genCrc

CMD_LEN = 129
STATE_LEN = 1087
MODE_IDLE, MODE_FORCE_STAND, MODE_VEL_WALK, MODE_STAND_DOWN, MODE_STAND_UP, MODE_DAMPING = 0, 1, 2, 5, 6, 7


def _f(buf, off):
    return struct.unpack_from('<f', buf, off)[0]


def parse_cmd(data: bytes):
    """Returns dict or None if the frame is not a valid HighCmd."""
    if len(data) != CMD_LEN or data[:2] != b'\xfe\xef':
        return None
    if bytes(genCrc(data[:-5])) != bytes(data[-4:]):
        return None
    return {
        'level': data[2], 'mode': data[22], 'gait': data[23], 'speed_level': data[24],
        'foot_raise': _f(data, 25), 'body_height': _f(data, 29),
        'position': (_f(data, 33), _f(data, 37)),
        'euler': (_f(data, 41), _f(data, 45), _f(data, 49)),
        'velocity': (_f(data, 53), _f(data, 57)), 'yaw_speed': _f(data, 61),
    }


def build_state(*, mode, gait, quat, gyro, accel, rpy, position, velocity, yaw_speed,
                foot_force, soc=80, current_ma=-2500) -> bytes:
    """Builds a 1087-byte HighState frame with the offsets of ucl.highState.parseData."""
    b = bytearray(STATE_LEN)
    b[0:2] = b'\xfe\xef'
    b[2] = 0x00

    def put(off, *vals):
        struct.pack_into('<%df' % len(vals), b, off, *vals)

    put(22, *quat)
    put(38, *gyro)
    put(50, *accel)
    put(62, *rpy)
    b[74] = 35                                # imu temperature
    b[835:837] = bytes([1, 0])                # bms version
    b[837] = 0                                # bms status
    b[838] = soc
    struct.pack_into('<i', b, 839, current_ma)
    for i, ff in enumerate(foot_force):
        struct.pack_into('<H', b, 869 + 2 * i, ff)
        struct.pack_into('<H', b, 877 + 2 * i, ff)
    b[885] = mode
    b[890] = gait
    put(895, *position)
    put(911, *velocity)
    put(923, yaw_speed)
    # The robot's CRC covers a multiple of 4 bytes; the SDK does not check it on HighState.
    b[1083:1087] = genCrc(bytes(b[:1080]))
    return bytes(b)


class FakeLeggedSport:
    def __init__(self, bind_ip='0.0.0.0', port=8082, walk_threshold=0.1,
                 walk_threshold_ang=0.1, tau=0.2, velocity_frame='body', cmd_scale=1.0,
                 cmd_timeout=0.5, stand_time=1.0, stand_up_time=2.0, start_standing=False,
                 stream_to=None, stream_hz=50.0, yaw0=0.0, pos0=(0.0, 0.0),
                 sim_hz=200.0, truth_file=None, quiet=True):
        self.bind_ip, self.port = bind_ip, port
        self.thr_lin, self.thr_ang, self.tau = walk_threshold, walk_threshold_ang, tau
        self.velocity_frame = velocity_frame
        self.cmd_scale = cmd_scale
        self.cmd_timeout = cmd_timeout
        self.stand_time, self.stand_up_time = stand_time, stand_up_time
        self.stream_to, self.stream_hz = stream_to, stream_hz
        self.sim_hz = sim_hz
        self.truth_file = truth_file
        self.quiet = quiet
        # robot state (inertial frame starts at pos0 / yaw0)
        self.x, self.y, self.yaw = pos0[0], pos0[1], yaw0
        self.pose0 = (pos0[0], pos0[1], yaw0)
        self.vb = [0.0, 0.0, 0.0]            # body velocity vx, vy, wz
        self.standing = start_standing
        self.mode, self.gait = MODE_IDLE, 0
        self.cmd = {'mode': 0, 'gait': 0, 'velocity': (0.0, 0.0), 'yaw_speed': 0.0}
        self.last_cmd_t = None
        self.mode_since = time.monotonic()
        # statistics
        self.frames = 0
        self.bad_frames = 0
        self.mode_hist = {}
        self.max_cmd = [0.0, 0.0, 0.0]
        self.last_frames = []
        self.last_peer = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._sock = None
        self._threads = []

    # ------------------------------------------------------------------ model
    def _step(self, dt):
        c = self.cmd
        timed_out = self.last_cmd_t is None or time.monotonic() - self.last_cmd_t > self.cmd_timeout
        mode, gait = c['mode'], c['gait']
        if mode != self.mode:
            self.mode, self.mode_since = mode, time.monotonic()
        self.gait = gait
        held = time.monotonic() - self.mode_since
        if mode in (MODE_STAND_DOWN, MODE_DAMPING):
            self.standing = False
        elif mode == MODE_FORCE_STAND and held >= self.stand_time and not timed_out:
            self.standing = True
        elif mode == MODE_STAND_UP and held >= self.stand_up_time and not timed_out:
            self.standing = True
        tgt = [0.0, 0.0, 0.0]
        if mode == MODE_VEL_WALK and gait == 1 and self.standing and not timed_out:
            vx, vy = c['velocity'][0] * self.cmd_scale, c['velocity'][1] * self.cmd_scale
            wz = c['yaw_speed'] * self.cmd_scale
            if math.hypot(vx, vy) >= self.thr_lin:
                tgt[0], tgt[1] = vx, vy
            if abs(wz) >= self.thr_ang:
                tgt[2] = wz
        a = 1.0 - math.exp(-dt / self.tau) if self.tau > 0 else 1.0
        for i in range(3):
            self.vb[i] += (tgt[i] - self.vb[i]) * a
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (cy * self.vb[0] - sy * self.vb[1]) * dt
        self.y += (sy * self.vb[0] + cy * self.vb[1]) * dt
        self.yaw += self.vb[2] * dt

    def _state_frame(self):
        with self._lock:
            yaw = self.yaw
            vb = list(self.vb)
            cy, sy = math.cos(yaw), math.sin(yaw)
            if self.velocity_frame == 'body':
                vel = (vb[0], vb[1], 0.0)
            else:
                vel = (cy * vb[0] - sy * vb[1], sy * vb[0] + cy * vb[1], 0.0)
            ff = (25, 25, 25, 25) if self.standing else (0, 0, 0, 0)
            return build_state(
                mode=self.mode, gait=self.gait,
                quat=(math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)),
                gyro=(0.0, 0.0, vb[2]), accel=(0.0, 0.0, 9.81), rpy=(0.0, 0.0, yaw),
                position=(self.x, self.y, 0.0), velocity=vel, yaw_speed=vb[2], foot_force=ff)

    def truth(self):
        """Ground truth: robot pose relative to its start pose, plus statistics."""
        with self._lock:
            x0, y0, yaw0 = self.pose0
            dx, dy = self.x - x0, self.y - y0
            c, s = math.cos(-yaw0), math.sin(-yaw0)
            return {
                'x': c * dx - s * dy, 'y': s * dx + c * dy,
                'yaw': math.atan2(math.sin(self.yaw - yaw0), math.cos(self.yaw - yaw0)),
                'vx': self.vb[0], 'vy': self.vb[1], 'wz': self.vb[2],
                'mode': self.mode, 'gait': self.gait, 'standing': self.standing,
                'frames': self.frames, 'bad_frames': self.bad_frames,
                'mode_hist': dict(self.mode_hist), 'max_cmd': list(self.max_cmd),
                'last_frames': list(self.last_frames), 'time': time.time(),
            }

    # ---------------------------------------------------------------- threads
    def _drain(self, first):
        """Returns [(data, addr), ...]: `first` plus whatever else is already queued."""
        batch = [first]
        self._sock.setblocking(False)
        try:
            while len(batch) < 500:
                batch.append(self._sock.recvfrom(2048))
        except (BlockingIOError, OSError):
            pass
        finally:
            self._sock.settimeout(0.2)
        return batch

    def _rx_loop(self):
        # A CPU-starved fake must not fall behind: handle everything that is queued per wake-up,
        # check the CRC of the last frame of each batch only, answer once per batch.
        while not self._stop.is_set():
            try:
                first = self._sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            batch = self._drain(first)
            addr = batch[-1][1]
            for k, (data, a) in enumerate(batch):
                last = k == len(batch) - 1
                cmd = parse_cmd(data) if (last or k == 0) else self._parse_fast(data)
                with self._lock:
                    if cmd is None or cmd['level'] != 0x00:
                        self.bad_frames += 1
                        continue
                    self.frames += 1
                    self.last_peer = a
                    self.cmd = cmd
                    self.last_cmd_t = time.monotonic()
                    m = str(cmd['mode'])
                    self.mode_hist[m] = self.mode_hist.get(m, 0) + 1
                    v = (cmd['velocity'][0], cmd['velocity'][1], cmd['yaw_speed'])
                    for i in range(3):
                        self.max_cmd[i] = max(self.max_cmd[i], abs(v[i]))
                    self.last_frames.append((cmd['mode'], cmd['gait'], *[round(x, 4) for x in v]))
                    del self.last_frames[:-20]
            try:
                self._sock.sendto(self._state_frame(), addr)
            except OSError:
                pass

    @staticmethod
    def _parse_fast(data):
        """Same fields as parse_cmd, without the CRC (CPU saving inside a burst)."""
        if len(data) != CMD_LEN or data[:2] != b'\xfe\xef':
            return None
        return {'level': data[2], 'mode': data[22], 'gait': data[23],
                'velocity': (_f(data, 53), _f(data, 57)), 'yaw_speed': _f(data, 61)}

    def _sim_loop(self):
        dt = 1.0 / self.sim_hz
        t_prev = next_t = time.monotonic()
        last_truth = last_stream = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            with self._lock:
                self._step(now - t_prev)
            t_prev = now
            if self.stream_to and now - last_stream >= 1.0 / self.stream_hz:
                last_stream = now
                try:
                    self._sock.sendto(self._state_frame(), self.stream_to)
                except OSError:
                    pass
            if self.truth_file and now - last_truth >= 0.1:
                last_truth = now
                self._write_truth()
            next_t += dt
            time.sleep(max(0.0, next_t - time.monotonic()))
            if time.monotonic() - next_t > 0.1:
                next_t = time.monotonic()

    def _write_truth(self):
        tmp = self.truth_file + '.tmp'
        try:
            with open(tmp, 'w') as f:
                json.dump(self.truth(), f)
            os.replace(tmp, self.truth_file)
        except OSError:
            pass

    def start(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.settimeout(0.2)
        self._sock.bind((self.bind_ip, self.port))
        self.port = self._sock.getsockname()[1]
        self._threads = [threading.Thread(target=self._rx_loop, daemon=True),
                         threading.Thread(target=self._sim_loop, daemon=True)]
        for t in self._threads:
            t.start()
        return self

    def stop(self):
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)
        if self._sock:
            self._sock.close()
        if self.truth_file:
            self._write_truth()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--bind', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8082)
    ap.add_argument('--walk-threshold', type=float, default=0.1, help='min linear speed that starts the gait, m/s')
    ap.add_argument('--walk-threshold-ang', type=float, default=0.1, help='min yaw speed that starts a turn, rad/s')
    ap.add_argument('--tau', type=float, default=0.2, help='velocity lag time constant, s')
    ap.add_argument('--velocity-frame', choices=['body', 'world'], default='body',
                    help='frame of HighState.velocity')
    ap.add_argument('--cmd-scale', type=float, default=1.0, help='m/s per unit of the wire velocity')
    ap.add_argument('--start-standing', action='store_true')
    ap.add_argument('--stand-time', type=float, default=1.0)
    ap.add_argument('--yaw0', type=float, default=0.0, help='initial heading in the robot inertial frame')
    ap.add_argument('--pos0', type=float, nargs=2, default=(0.0, 0.0))
    ap.add_argument('--stream-to', default='', help='host:port, also push HighState without commands')
    ap.add_argument('--truth-file', default='')
    a, _ros_args = ap.parse_known_args(argv)   # tolerate --ros-args from `ros2 run/launch`
    stream = None
    if a.stream_to:
        h, p = a.stream_to.rsplit(':', 1)
        stream = (h, int(p))
    fake = FakeLeggedSport(a.bind, a.port, a.walk_threshold, a.walk_threshold_ang, a.tau,
                           a.velocity_frame, a.cmd_scale, stand_time=a.stand_time,
                           start_standing=a.start_standing, stream_to=stream, yaw0=a.yaw0,
                           pos0=tuple(a.pos0), truth_file=a.truth_file or None)
    fake.start()
    print(f'fake_legged_sport listening on {a.bind}:{fake.port}', flush=True)
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    stop.wait()
    fake.stop()


if __name__ == '__main__':
    main()
