"""Real-robot runtime: 500 Hz send loop through Go1Client.send_safe, policy at 50 Hz.

    python3 -m go1_gait.run --config config/robot.json [--config config/jetson_100hz.json] [--enable-motion]

Without --enable-motion nothing is ever sent to the robot (telemetry is only read
passively, the state machine stays in PASSIVE).
"""

import argparse
import json
import signal
import sys
from pathlib import Path
from time import monotonic, perf_counter, sleep

import numpy as np

from .config import load_config, resolve_path
from .controller import ACTIVE, ESTOP, Controller, Snapshot
from .conventions import SERVO_MODE
from .policy import WalkingPolicy
from .shaping import arc_radius
from .udp_io import CommandIO


class Stats:
    """Loop timing over a window (reset at each report) plus totals."""

    def __init__(self):
        self.totals = {"loops": 0, "frames": 0, "sent": 0, "rejected": 0, "no_new_frame": 0,
                       "resync": 0, "overruns": 0, "policy_runs": 0}
        self.reject_reasons = {}
        self.window()

    def window(self):
        self.periods = []
        self.work = []
        self.policy = []

    def report(self):
        def summary(values):
            if not values:
                return None
            arr = np.asarray(values) * 1e3
            return {"mean": round(float(arr.mean()), 3), "p99": round(float(np.percentile(arr, 99)), 3),
                    "max": round(float(arr.max()), 3), "n": len(values)}
        out = {"period_ms": summary(self.periods), "work_ms": summary(self.work),
               "policy_ms": summary(self.policy)}
        self.window()
        return out


def build_policy(cfg):
    pcfg = cfg["policy"]
    residual = resolve_path(pcfg["residual_weights"]) if pcfg["use_residual"] else None
    turn = resolve_path(pcfg.get("turn_residual_weights")) if pcfg["use_residual"] else None
    return WalkingPolicy(resolve_path(pcfg["base_weights"]), residual,
                         residual_scale=pcfg["residual_scale"], gait_frequency=pcfg["gait_frequency"],
                         turn_residual_weights=turn, turn_trim=pcfg.get("turn_trim"))


class Runtime:
    def __init__(self, cfg, go1, controller, io, log=None, duration=None):
        from ucl.complex import motorCmd
        from ucl.go1 import SendResult
        from ucl.unitree_safety import Rejected
        self.SendResult, self.Rejected = SendResult, Rejected
        self.cfg, self.go1, self.ctrl, self.io = cfg, go1, controller, io
        self.motors = [motorCmd(mode=SERVO_MODE) for _ in range(12)]
        self.stats = Stats()
        self.log = log
        self.duration = duration
        self.running = True
        self.shutdown_at = None
        self.last_error = ""
        self.last_tick = None
        self.last_frame_at = None
        self.last_resync = -1e9
        self.consecutive_rejects = 0
        self.timing = {}

    def stop(self, *_):
        if self.shutdown_at is not None:
            self.running = False          # second signal: leave now
            return
        self.shutdown_at = monotonic()
        if self.ctrl.state in ACTIVE:
            self.ctrl.fault("shutdown")   # damping while we still have the link

    # -------------------------------------------------------------- sending
    def send(self, out, command_at):
        for motor, row in zip(self.motors, out):
            motor.q, motor.dq, motor.tau, motor.Kp, motor.Kd = (
                float(row[0]), float(row[1]), float(row[2]), float(row[3]), float(row[4]))
        try:
            result = self.go1.send_safe(self.motors, command_at=command_at)
        except self.Rejected as error:
            reason = str(error)
            self.stats.totals["rejected"] += 1
            self.stats.reject_reasons[reason] = self.stats.reject_reasons.get(reason, 0) + 1
            self.consecutive_rejects += 1
            if "latched" in reason:
                self.ctrl.fault("power_tripped", reason)
            elif self.consecutive_rejects >= self.cfg["limits"]["max_consecutive_rejects"]:
                self.ctrl.fault("rejected", reason)
            return
        except OSError as error:
            self.ctrl.fault("send_error", str(error))
            return
        self.consecutive_rejects = 0
        self.stats.totals["sent"] += 1
        if result is self.SendResult.POWER_TRIPPED:
            self.ctrl.fault("power_tripped", "Unitree PowerProtect tripped")

    def maybe_resync(self, now):
        sdk = self.cfg["sdk"]
        if (not self.ctrl.motion_enabled or self.go1.tripped or sdk["resync_after_s"] <= 0
                or self.shutdown_at is not None):
            return
        since = now - (self.last_frame_at if self.last_frame_at is not None else -1e9)
        if since >= sdk["resync_after_s"] and now - self.last_resync >= sdk["resync_min_interval_s"]:
            try:
                self.go1.request_telemetry()
                self.stats.totals["resync"] += 1
            except (self.Rejected, OSError):
                pass
            self.last_resync = now

    # -------------------------------------------------------------- loop
    def tick(self, now):
        for msg, _addr in self.io.poll():
            error = self.ctrl.handle_message(msg, now)
            if error:
                self.last_error = error
        state = self.go1.read_telemetry()
        if state is None or state.tick == self.last_tick:
            self.stats.totals["no_new_frame"] += 1
            stale_for = now - (self.last_frame_at if self.last_frame_at is not None else now)
            if self.ctrl.state in ACTIVE and stale_for > self.cfg["limits"]["telemetry_timeout_s"]:
                self.ctrl.fault("telemetry_lost", f"no new LowState for {stale_for * 1e3:.0f} ms")
            self.maybe_resync(now)
            return
        self.last_tick = state.tick
        self.last_frame_at = now
        self.stats.totals["frames"] += 1
        snap = Snapshot.from_low_state(state)
        self.snapshot = snap
        runs = self.ctrl.policy_runs
        t0 = perf_counter()
        out = self.ctrl.update(snap, now)
        if self.ctrl.policy_runs != runs:
            self.stats.policy.append(perf_counter() - t0)
            self.stats.totals["policy_runs"] += 1
        if out is not None and self.ctrl.motion_enabled and not self.go1.tripped:
            self.send(out, now)

    def telemetry(self, now):
        ctrl = self.ctrl
        payload = ctrl.status()
        snap = getattr(self, "snapshot", None)
        if snap is not None:
            payload.update({
                "tick": int(snap.tick),
                "q": np.round(snap.q, 4).tolist(), "dq": np.round(snap.dq, 3).tolist(),
                "tau": np.round(snap.tau, 2).tolist(), "quat": np.round(snap.quat, 5).tolist(),
                "gyro": np.round(snap.gyro, 4).tolist(), "acc": np.round(snap.acc, 3).tolist(),
                "foot_force": [int(x) for x in snap.foot],
            })
        if ctrl.output is not None:
            payload["q_target"] = np.round(ctrl.output[:, 0], 4).tolist()
        target = ctrl.command_target
        radius = arc_radius(target[0], target[2])
        payload.update({
            "t": round(now, 4), "R": None if radius == float("inf") else round(radius, 3),
            "telemetry_ok": self.last_frame_at is not None and now - self.last_frame_at < 0.05,
            "power_tripped": bool(self.go1.tripped), "last_error": self.last_error,
            "counters": dict(self.stats.totals), "rejects": dict(self.stats.reject_reasons),
            "timing": self.timing,
        })
        self.io.publish(payload)
        if self.log is not None:
            self.log.write(json.dumps(payload, separators=(",", ":")) + "\n")

    def startup(self):
        sdk = self.cfg["sdk"]
        deadline = monotonic() + float(sdk["startup_wait_s"])
        requested = False
        while monotonic() < deadline and self.running:
            if self.go1.read_telemetry() is not None:
                print("LowState stream OK", flush=True)
                return True
            if not requested and self.ctrl.motion_enabled and sdk["request_telemetry_on_start"]:
                print("No LowState yet: sending one SDK startup packet (request_telemetry)", flush=True)
                self.go1.request_telemetry()
                requested = True
            sleep(0.002)
        print("WARNING: no fresh LowState. Check cable, IPs/ports, low-level mode.", flush=True)
        return False

    def run(self):
        loop = self.cfg["loop"]
        period, spin = float(loop["period_s"]), float(loop["spin_s"])
        every = int(self.cfg["io"]["telemetry_every"])
        self.startup()
        started = monotonic()
        next_at = monotonic()
        previous = None
        count = 0
        last_report = started
        while self.running:
            now = monotonic()
            if previous is not None:
                self.stats.periods.append(now - previous)
            previous = now
            t0 = perf_counter()
            self.tick(now)
            count += 1
            self.stats.totals["loops"] = count
            if count % every == 0:
                if now - last_report >= 1.0:
                    self.timing = self.stats.report()
                    last_report = now
                self.telemetry(now)
            self.stats.work.append(perf_counter() - t0)
            if self.shutdown_at is not None and (now - self.shutdown_at > 1.0
                                                 or self.ctrl.state not in (ESTOP,) + ACTIVE
                                                 or self.go1.tripped):
                break
            if self.duration is not None and now - started > self.duration:
                self.stop()
            next_at += period
            remaining = next_at - monotonic()
            if remaining < -period:
                self.stats.totals["overruns"] += 1
                next_at = monotonic()
                continue
            if remaining > spin:
                sleep(remaining - spin)
            while monotonic() < next_at:
                pass
        self.timing = self.stats.report()
        self.telemetry(monotonic())


POLICY_PRESETS = ("pretrained", "t3", "onsite")
CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"


def policy_preset(name):
    return str(CONFIG_DIR / f"policy_{name}.json")


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", action="append", default=[],
                   help="JSON config overlay (see config/*.json); repeat to stack overlays")
    p.add_argument("--enable-motion", action="store_true", help="allow sending commands to the robot")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                   help="override a config value, e.g. --set policy.kp=20")
    p.add_argument("--policy", choices=POLICY_PRESETS,
                   help="policy variant: pretrained (WTW only), t3 (WTW + T3 residual), onsite "
                        "(WTW + onsite_robust residual, T3 residual on in-place turns, turn trim); "
                        "applied after --config, before --set")
    p.add_argument("--kp", type=float)
    p.add_argument("--kd", type=float)
    p.add_argument("--no-residual", action="store_true")
    p.add_argument("--residual", help="residual npz path")
    p.add_argument("--residual-scale", type=float)
    p.add_argument("--log", help="write every telemetry message as JSON lines here")
    p.add_argument("--duration", type=float, help="exit after this many seconds (tests)")
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    overrides = list(args.set)
    if args.kp is not None:
        overrides.append(f"policy.kp={args.kp}")
    if args.kd is not None:
        overrides.append(f"policy.kd={args.kd}")
    if args.no_residual:
        overrides.append("policy.use_residual=false")
    if args.residual:
        overrides.append(f"policy.residual_weights={json.dumps(args.residual)}")
    if args.residual_scale is not None:
        overrides.append(f"policy.residual_scale={args.residual_scale}")
    configs = list(args.config) + ([policy_preset(args.policy)] if args.policy else [])
    cfg = load_config(configs, overrides)

    from ucl.go1 import Go1Client  # FreeDog wheel; imported late so --help works without it

    policy = build_policy(cfg)
    ctrl = Controller(cfg, policy, motion_enabled=args.enable_motion)
    io = CommandIO(cfg)
    sdk = cfg["sdk"]
    print(f"go1_gait: peer={sdk['peer']} local={sdk['local']} motion={'ENABLED' if args.enable_motion else 'disabled'} "
          f"kp={cfg['policy']['kp']} kd={cfg['policy']['kd']} residual={policy.residual_active} "
          f"scale={policy.residual_scale} turn_residual={policy.turn_residual is not None} "
          f"turn_trim={cfg['policy'].get('turn_trim')}", flush=True)
    log = open(args.log, "w", encoding="utf-8") if args.log else None
    try:
        with Go1Client(local=tuple(sdk["local"]), peer=tuple(sdk["peer"]),
                       state_timeout=float(sdk["state_timeout"]),
                       command_timeout=float(sdk["command_timeout"]),
                       power_factor=int(sdk["power_factor"])) as go1:
            runtime = Runtime(cfg, go1, ctrl, io, log=log, duration=args.duration)
            signal.signal(signal.SIGINT, runtime.stop)
            signal.signal(signal.SIGTERM, runtime.stop)
            runtime.run()
            print("go1_gait stopped:", json.dumps({"state": ctrl.state, "faults": ctrl.faults,
                                                   "counters": runtime.stats.totals,
                                                   "rejects": runtime.stats.reject_reasons,
                                                   "timing": runtime.timing}), flush=True)
    finally:
        io.close()
        if log is not None:
            log.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
