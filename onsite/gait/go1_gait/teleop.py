"""Keyboard teleop for go1_gait.run (UDP JSON, no ROS).

    python3 -m go1_gait.teleop [--host 127.0.0.1 --port 9870] [--v 0.4 --w-turn 0.5 --w-arc 0.105]

Keys
  u  stand up              n  sit down              x  E-STOP (latched)     r  reset E-STOP
  1  stage 1: straight v   2  stage 2: turn in place w_turn   t  timed 180 deg turn
  3  stage 3: arc v, w_arc (R = v/|w| shown)        f  flip turn/arc direction
  space or 0  stop (zero velocity)
  w/s  v +/-0.05           a/d  w +/-0.05 (left/right)       [ ]  w_arc -/+0.005
  q  quit (sends zero; the runtime stands after its timeout)
The current command is re-sent at 20 Hz; if teleop dies the runtime stops the robot.
"""

import argparse
import math
import os
import select
import sys
import termios
import time
import tty

from .udp_io import RuntimeClient

V_RANGE = (0.1, 0.6)
W_RANGE = (0.1, 0.6)


def clip(x, lo, hi):
    return max(lo, min(hi, x))


class Teleop:
    def __init__(self, args):
        self.client = RuntimeClient((args.host, args.port))
        self.v_preset = args.v
        self.w_turn = args.w_turn
        self.w_arc = args.w_arc
        self.sign = 1.0             # +1 = left (CCW)
        self.vx = 0.0
        self.wz = 0.0
        self.label = "stop"
        self.timed_until = None
        self.note = ""

    def set(self, vx, wz, label):
        self.vx, self.wz, self.label = vx, wz, label
        self.timed_until = None

    def key(self, ch):
        c = self.client
        if ch in (" ", "0"):
            self.set(0.0, 0.0, "stop")
        elif ch == "u":
            self.set(0.0, 0.0, "stop")
            c.mode("stand_up")
        elif ch == "n":
            self.set(0.0, 0.0, "stop")
            c.mode("sit")
        elif ch == "x":
            self.set(0.0, 0.0, "stop")
            c.mode("estop")
        elif ch == "r":
            c.mode("reset")
        elif ch == "1":
            self.set(self.v_preset, 0.0, "1 straight")
        elif ch == "2":
            self.set(0.0, self.sign * self.w_turn, "2 turn")
        elif ch == "t":
            self.set(0.0, self.sign * self.w_turn, "2 timed 180")
            self.timed_until = time.monotonic() + math.pi / self.w_turn
        elif ch == "3":
            self.set(self.v_preset, self.sign * self.w_arc, "3 arc")
        elif ch == "f":
            self.sign = -self.sign
            if self.wz:
                self.wz = -self.wz
        elif ch == "w":
            self.v_preset = clip(self.v_preset + 0.05, *V_RANGE)
            if self.vx:
                self.vx = self.v_preset
        elif ch == "s":
            self.v_preset = clip(self.v_preset - 0.05, *V_RANGE)
            if self.vx:
                self.vx = self.v_preset
        elif ch in ("a", "d"):
            step = 0.05 if ch == "a" else -0.05
            wz = self.wz + step
            self.wz = 0.0 if abs(wz) < 0.05 else math.copysign(clip(abs(wz), *W_RANGE), wz)
            self.label = "manual"
        elif ch in ("[", "]"):
            self.w_arc = clip(self.w_arc + (0.005 if ch == "]" else -0.005), *W_RANGE)
            if self.label == "3 arc":
                self.wz = self.sign * self.w_arc
        return ch != "q"

    def screen(self):
        t = self.client.latest or {}
        r = "inf" if not self.wz else f"{abs(self.vx) / abs(self.wz):.2f}"
        r_arc = self.v_preset / self.w_arc
        timing = t.get("timing") or {}
        period = timing.get("period_ms") or {}
        cnt = t.get("counters") or {}
        rpy = t.get("rpy") or [0, 0, 0]
        left = "" if self.timed_until is None else f" ({self.timed_until - time.monotonic():.1f}s left)"
        lines = [
            "go1_gait teleop  [u]stand [n]sit [x]ESTOP [r]reset [1]straight [2]turn [t]180 [3]arc "
            "[f]flip [space]stop [w/s]v [a/d]w [ [ ] ]w_arc [q]quit",
            f"STATE {t.get('state', '?'):9s} faults={t.get('faults')} {t.get('fault_detail', '')} "
            f"{'POWER TRIPPED' if t.get('power_tripped') else ''} telemetry_ok={t.get('telemetry_ok')}",
            f"SEND  vx={self.vx:+.3f} wz={self.wz:+.3f}  R={r} m  [{self.label}]{left}",
            f"PRESETS v={self.v_preset:.2f} w_turn={self.sign * self.w_turn:+.2f} "
            f"w_arc={self.sign * self.w_arc:+.3f} -> R_arc={r_arc:.2f} m "
            f"{'OK (3..4)' if 3.0 <= r_arc <= 4.0 else 'OUT OF 3..4!'}",
            f"ROBOT shaped={t.get('cmd_shaped')} heading_corr={t.get('heading_correction')} "
            f"roll={math.degrees(rpy[0]):+.1f} pitch={math.degrees(rpy[1]):+.1f} yaw={math.degrees(rpy[2]):+.1f}",
            f"GAINS kp={t.get('kp')} kd={t.get('kd')} walk={t.get('walk_kp')}/{t.get('walk_kd')} "
            f"residual={t.get('residual')} x{t.get('residual_scale')}",
            f"LOOP period mean={period.get('mean')} p99={period.get('p99')} max={period.get('max')} ms  "
            f"sent={cnt.get('sent')} rejected={cnt.get('rejected')} resync={cnt.get('resync')} "
            f"overruns={cnt.get('overruns')}  last_error={t.get('last_error', '')}",
        ]
        sys.stdout.write("\x1b[H\x1b[J" + "\r\n".join(lines) + "\r\n")
        sys.stdout.flush()

    def run(self):
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        last_send = last_draw = 0.0
        try:
            while True:
                ready, _, _ = select.select([sys.stdin], [], [], 0.02)
                if ready:
                    ch = os.read(fd, 1).decode(errors="ignore").lower()
                    if not self.key(ch):
                        break
                now = time.monotonic()
                if self.timed_until is not None and now >= self.timed_until:
                    self.set(0.0, 0.0, "stop (180 done)")
                if now - last_send >= 0.05:
                    self.client.velocity(self.vx, 0.0, self.wz)
                    last_send = now
                self.client.poll()
                if now - last_draw >= 0.1:
                    self.screen()
                    last_draw = now
        finally:
            self.client.velocity(0.0, 0.0, 0.0)
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            print()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=9870)
    p.add_argument("--v", type=float, default=0.4)
    p.add_argument("--w-turn", type=float, default=0.5)
    p.add_argument("--w-arc", type=float, default=0.105)
    Teleop(p.parse_args()).run()


if __name__ == "__main__":
    main()
