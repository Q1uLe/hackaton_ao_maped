"""Process harness for end-to-end tests: emulator + runtime subprocesses + a scripted operator.

The operator talks to the runtime ONLY through the UDP command interface (like teleop).
It also "looks at the robot": it reads the emulator's ground-truth pose, the way a human
operator watches the floor markings to decide when to stop.
"""

import json
import math
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

GAIT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(GAIT_DIR))
from go1_gait.udp_io import RuntimeClient  # noqa: E402


class Chain:
    """Starts the emulator and the runtime; stops both on exit."""

    def __init__(self, out_dir, name, runtime_args=(), emulator_args=(), tick_locked=True,
                 base_port=0):
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.name = name
        p = 18000 + base_port
        self.ports = {"robot": p + 7, "control": p + 8, "local": p + 90, "cmd": p + 70, "gt": p + 72}
        self.runtime_args = list(runtime_args)
        self.emulator_args = list(emulator_args)
        self.tick_locked = tick_locked
        self.procs = []

    def __enter__(self):
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1",
                   OMP_NUM_THREADS="1", PYTHONUNBUFFERED="1")
        ports = self.ports
        self.gt = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.gt.bind(("127.0.0.1", ports["gt"]))
        self.gt.setblocking(False)
        emu = [sys.executable, str(GAIT_DIR / "sim" / "emulator.py"), "--port", str(ports["robot"]),
               "--control-port", str(ports["control"]), "--gt-target", f"127.0.0.1:{ports['gt']}",
               "--gt-log", str(self.out_dir / f"{self.name}.gt.jsonl")]
        if self.tick_locked:
            emu.append("--tick-locked")
        emu += self.emulator_args
        self.emu_log = open(self.out_dir / f"{self.name}.emulator.log", "w")
        self.procs.append(subprocess.Popen(emu, stdout=self.emu_log, stderr=subprocess.STDOUT, env=env))
        time.sleep(1.5)   # model load + passive settling
        run = [sys.executable, "-m", "go1_gait.run", "--config", str(GAIT_DIR / "config" / "emulator.json"),
               "--enable-motion",
               "--set", f"sdk.peer=[\"127.0.0.1\", {ports['robot']}]",
               "--set", f"sdk.local=[\"127.0.0.1\", {ports['local']}]",
               "--set", f"io.command_bind=[\"127.0.0.1\", {ports['cmd']}]",
               "--set", "io.telemetry_targets=[]",
               "--log", str(self.out_dir / f"{self.name}.runtime.jsonl")] + self.runtime_args
        self.run_log = open(self.out_dir / f"{self.name}.runtime.log", "w")
        self.procs.append(subprocess.Popen(run, cwd=str(GAIT_DIR), stdout=self.run_log,
                                           stderr=subprocess.STDOUT, env=env))
        self.client = RuntimeClient(("127.0.0.1", ports["cmd"]))
        self.control = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        return self

    def inject(self, **msg):
        self.control.sendto(json.dumps(msg).encode(), ("127.0.0.1", self.ports["control"]))

    def __exit__(self, *exc):
        for proc in reversed(self.procs):
            if proc.poll() is None:
                proc.send_signal(2)
        for proc in reversed(self.procs):
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
        self.client.close()
        self.gt.close()
        self.control.close()
        self.emu_log.close()
        self.run_log.close()


class Operator:
    def __init__(self, chain):
        self.chain = chain
        self.client = chain.client
        self.stage = "init"
        self.samples = []      # ground truth with stage labels
        self.telemetry = []    # runtime telemetry
        self.cmd = (0.0, 0.0)
        self.last_send = 0.0

    @property
    def state(self):
        latest = self.client.latest
        return latest.get("state") if latest else None

    @property
    def gt(self):
        return self.samples[-1] if self.samples else None

    def pump(self, seconds=0.02):
        end = time.monotonic() + seconds
        while True:
            now = time.monotonic()
            if now - self.last_send >= 0.05:          # 20 Hz command stream
                if self.cmd is False:                 # operator stopped commanding;
                    self.client.send(subscribe=True)  # keep receiving telemetry only
                elif self.cmd is None:
                    self.client.send(heartbeat=True)
                else:
                    self.client.velocity(self.cmd[0], 0.0, self.cmd[1])
                self.last_send = now
            for msg in self.client.poll():
                msg["stage"] = self.stage
                self.telemetry.append(msg)
            while True:
                try:
                    data, _ = self.chain.gt.recvfrom(4096)
                except BlockingIOError:
                    break
                sample = json.loads(data)
                sample["stage"] = self.stage
                self.samples.append(sample)
            if now >= end:
                return
            time.sleep(0.005)

    def wait(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.pump()
            if predicate():
                return True
        return False

    def wait_state(self, state, timeout):
        return self.wait(lambda: self.state == state, timeout)

    def mode(self, name):
        self.client.mode(name)
        self.pump(0.05)


def unwrap_delta(a, b):
    return (b - a + math.pi) % (2 * math.pi) - math.pi
