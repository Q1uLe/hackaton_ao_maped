"""Localhost UDP JSON interface for front-ends (teleop, ROS bridge, scripted operator).

In  (default 127.0.0.1:9870), one JSON object per datagram, all keys optional:
    {"vx": 0.4, "vy": 0.0, "wz": 0.0}      velocity command, refreshes the command timeout
    {"heartbeat": true}                    refreshes the command timeout only
    {"subscribe": true}                    only registers the sender for telemetry
    {"mode": "stand_up"|"walk"|"stand"|"sit"|"estop"|"reset"}
    {"params": {"kp": 20, "kd": 0.5, "residual_scale": 0.35, "heading_mode": "track", "turn_vx_bias": 0}}  (not in WALK)
Out (~50 Hz) to the configured targets and to every address that sent a command in the
last subscriber_ttl_s: one JSON object with state, faults, rpy, q, dq, tau, timing ...
"""

import json
import socket
from time import monotonic


class CommandIO:
    def __init__(self, cfg):
        io = cfg["io"]
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(tuple(io["command_bind"]))
        self.sock.setblocking(False)
        self.targets = [tuple(t) for t in io["telemetry_targets"]]
        self.ttl = float(io["subscriber_ttl_s"])
        self.subscribers = {}
        self.bad_messages = 0

    def poll(self, limit=16):
        messages = []
        for _ in range(limit):
            try:
                data, addr = self.sock.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError:
                continue
            try:
                msg = json.loads(data)
                if not isinstance(msg, dict):
                    raise ValueError
            except ValueError:
                self.bad_messages += 1
                continue
            self.subscribers[addr] = monotonic()
            messages.append((msg, addr))
        return messages

    def publish(self, payload):
        data = json.dumps(payload, separators=(",", ":")).encode()
        now = monotonic()
        for addr in [a for a, t in self.subscribers.items() if now - t > self.ttl]:
            del self.subscribers[addr]
        for addr in set(self.targets) | set(self.subscribers):
            try:
                self.sock.sendto(data, addr)
            except OSError:
                pass

    def close(self):
        self.sock.close()


class RuntimeClient:
    """Small client used by teleop, the ROS bridge and the tests."""

    def __init__(self, runtime=("127.0.0.1", 9870), bind=("127.0.0.1", 0)):
        self.runtime = tuple(runtime)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(tuple(bind))
        self.sock.setblocking(False)
        self.latest = None

    def send(self, **msg):
        try:
            self.sock.sendto(json.dumps(msg).encode(), self.runtime)
        except OSError:
            pass

    def velocity(self, vx=0.0, vy=0.0, wz=0.0):
        self.send(vx=float(vx), vy=float(vy), wz=float(wz))

    def mode(self, name):
        self.send(mode=name)

    def poll(self):
        """Drain telemetry; returns the list of new messages (latest kept in .latest)."""
        out = []
        while True:
            try:
                data, _ = self.sock.recvfrom(65536)
            except BlockingIOError:
                break
            except OSError:
                continue
            try:
                self.latest = json.loads(data)
                out.append(self.latest)
            except ValueError:
                pass
        return out

    def close(self):
        self.sock.close()
