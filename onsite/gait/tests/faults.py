"""End-to-end fault-injection tests through runtime <-> UDP <-> emulator.

    python3 tests/faults.py --out /runs/faults [--only tilt]
Each case prints PASS/FAIL and the evidence; all results go to <out>/faults.json.
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from harness import Chain, Operator  # noqa: E402

KP = ["--kp", "45", "--kd", "1.0", "--no-residual"]


def start_walking(op, vx=0.3, seconds=2.0):
    if not op.wait(lambda: op.state == "PASSIVE", 10):
        raise RuntimeError("no telemetry")
    op.mode("stand_up")
    if not op.wait_state("STAND", 10):
        raise RuntimeError(f"stand up failed: {op.state}")
    op.stage = "active"           # ground truth before this is the robot lying (not a fall)
    op.cmd = (vx, 0.0)
    op.wait_state("WALK", 3)
    op.pump(seconds)


def latest(op):
    return op.client.latest or {}


def case_telemetry_loss(chain, op):
    start_walking(op)
    chain.inject(inject="pause", seconds=0.4)
    ok = op.wait(lambda: "telemetry_lost" in (latest(op).get("faults") or []), 3)
    sent_before = latest(op).get("counters", {}).get("sent", 0)
    op.pump(1.0)
    t = latest(op)
    return ok and t.get("state") == "ESTOP" and t["counters"]["sent"] > sent_before, {
        "state": t.get("state"), "faults": t.get("faults"), "detail": t.get("fault_detail"),
        "damping_frames_after_recovery": t["counters"]["sent"] - sent_before,
        "resync": t["counters"]["resync"]}


def case_tilt(chain, op):
    start_walking(op)
    chain.inject(inject="tilt", roll=1.2, seconds=1.0)
    ok = op.wait(lambda: "tilt" in (latest(op).get("faults") or []), 3)
    op.pump(0.3)
    t = latest(op)
    return ok and t.get("state") == "ESTOP" and t.get("kp") == 0.0, {
        "state": t.get("state"), "faults": t.get("faults"), "detail": t.get("fault_detail"),
        "kp": t.get("kp"), "kd": t.get("kd")}


def case_command_timeout(chain, op):
    start_walking(op, vx=0.4)
    op.cmd = False                      # operator goes silent
    t0 = time.monotonic()
    timed_out = op.wait(lambda: latest(op).get("command_timed_out"), 3)
    dt = time.monotonic() - t0
    stood = op.wait_state("STAND", 25)
    t = latest(op)
    fell = any(s["fallen"] for s in op.samples if s["stage"] == "active")
    return timed_out and stood and not t.get("faults") and not fell, {
        "timeout_detected_after_s": round(dt, 2), "state": t.get("state"),
        "faults": t.get("faults"), "fell": fell}


def case_power_trip(chain, op):
    start_walking(op, seconds=1.0)
    chain.inject(inject="power", seconds=0.2)
    ok = op.wait(lambda: latest(op).get("power_tripped"), 3)
    op.pump(0.5)
    sent = latest(op)["counters"]["sent"]
    op.client.mode("reset")
    op.pump(0.5)
    t = latest(op)
    return ok and t.get("state") == "ESTOP" and t["counters"]["sent"] == sent, {
        "state": t.get("state"), "faults": t.get("faults"), "power_tripped": t.get("power_tripped"),
        "reset_refused": t.get("last_error"), "sent_after_trip": t["counters"]["sent"] - sent}


def case_loss_latency(chain, op):
    """1 % datagram loss per direction + 4 ms command latency: straight 3 m must still work."""
    start_walking(op, vx=0.4, seconds=0.1)
    start = None
    while start is None:
        op.pump(0.05)
        start = op.gt
    ok = op.wait(lambda: math.hypot(op.gt["x"] - start["x"], op.gt["y"] - start["y"]) >= 3.0, 40)
    op.cmd = (0.0, 0.0)
    op.wait_state("STAND", 6)
    t = latest(op)
    fell = any(s["fallen"] for s in op.samples if s["stage"] == "active")
    c, s_ = math.cos(start["yaw"]), math.sin(start["yaw"])
    lateral = max(abs(-s_ * (s["x"] - start["x"]) + c * (s["y"] - start["y"]))
                  for s in op.samples if s["t"] >= start["t"])
    return ok and not fell and not t.get("faults"), {
        "walked_3m": ok, "fell": fell, "max_lateral_m": round(lateral, 3), "faults": t.get("faults"),
        "counters": t.get("counters"), "rejects": t.get("rejects")}


CASES = {
    "telemetry_loss": (case_telemetry_loss, []),
    "tilt": (case_tilt, []),
    "command_timeout": (case_command_timeout, []),
    "power_trip": (case_power_trip, []),
    "baseline_straight": (case_loss_latency, []),
    "loss_latency": (case_loss_latency, ["--loss", "0.01", "--latency-ms", "4"]),
    "loss_only": (case_loss_latency, ["--loss", "0.01"]),
    "latency_only": (case_loss_latency, ["--latency-ms", "4"]),
}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", default="/runs/faults")
    p.add_argument("--only", action="append")
    args = p.parse_args()
    results = {}
    for i, (name, (fn, emu)) in enumerate(CASES.items()):
        if args.only and name not in args.only:
            continue
        with Chain(args.out, name, KP, emu, base_port=10 * (i + 1)) as chain:
            op = Operator(chain)
            try:
                passed, evidence = fn(chain, op)
            except RuntimeError as error:
                passed, evidence = False, {"error": str(error)}
        results[name] = {"pass": bool(passed), **evidence}
        print(("PASS " if passed else "FAIL ") + name, json.dumps(evidence), flush=True)
    Path(args.out, "faults.json").write_text(json.dumps(results, indent=2) + "\n")
    return 0 if all(r["pass"] for r in results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
