"""End-to-end Task 1 scenario: runtime <-> UDP <-> MuJoCo emulator, scripted operator.

stand up -> straight 3 m (wz = 0) -> stop -> 180 deg turn in place (v = 0) -> stop
-> arc with constant v, w (R = v/|w|) until the start-line level -> stop -> sit.

    python3 tests/scenario.py --name wtw_kp20 --no-residual --kp 20 --kd 0.5 --out /runs/scenario
Writes <out>/<name>.json with the metrics (plus ground-truth and runtime logs).
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from harness import Chain, Operator, unwrap_delta  # noqa: E402

CORRIDOR_HALF_WIDTH = 0.4
BODY_HALF_WIDTH = 0.15     # Go1 trunk + legs, approx.


def frame(sample, origin):
    """Position of sample in the frame (x0, y0, yaw0): along, lateral."""
    dx, dy = sample["x"] - origin["x"], sample["y"] - origin["y"]
    c, s = math.cos(origin["yaw"]), math.sin(origin["yaw"])
    return c * dx + s * dy, -s * dx + c * dy


def fit_circle(points):
    """Algebraic (Kasa) circle fit; returns radius, center."""
    pts = np.asarray(points)
    if len(pts) < 5:
        return None, None
    x, y = pts[:, 0], pts[:, 1]
    a = np.column_stack((x, y, np.ones_like(x)))
    b = x * x + y * y
    (cx2, cy2, c), *_ = np.linalg.lstsq(a, b, rcond=None)
    cx, cy = cx2 / 2, cy2 / 2
    return float(math.sqrt(max(0.0, c + cx * cx + cy * cy))), (float(cx), float(cy))


def stats(values):
    arr = np.asarray(values, dtype=float)
    if arr.size == 0:
        return None
    return {"rms_deg": round(float(np.degrees(np.sqrt(np.mean(arr ** 2)))), 3),
            "peak_deg": round(float(np.degrees(np.max(np.abs(arr)))), 3)}


def drive(op, vx, wz, until, timeout):
    op.cmd = (vx, wz)
    ok = op.wait(lambda: op.gt is not None and until(op.gt), timeout)
    op.cmd = (0.0, 0.0)
    return ok


def settle(op, timeout=6.0):
    """Zero command until the runtime is back in STAND (auto stand) and the body is still."""
    op.cmd = (0.0, 0.0)
    ok = op.wait_state("STAND", timeout)
    op.pump(0.8)
    return ok


def run_scenario(op, args):
    result = {"stages": {}}
    # -- stand up
    op.stage = "stand_up"
    if not op.wait(lambda: op.state == "PASSIVE", 10):
        raise RuntimeError("runtime did not report PASSIVE")
    op.mode("stand_up")
    if not op.wait_state("STAND", 40):
        raise RuntimeError(f"stand up failed, state={op.state}")
    op.pump(0.5)
    start = dict(op.gt)

    # -- stage 1: straight 3 m, wz = 0
    op.stage = "straight"
    t0 = time.monotonic()
    ok = drive(op, args.v, 0.0, lambda g: frame(g, start)[0] >= 3.0, 120)
    result["stages"]["straight_reached"] = ok
    result["stages"]["straight_wall_s"] = round(time.monotonic() - t0, 2)
    op.stage = "stop1"
    settle(op)
    straight = [s for s in op.samples if s["stage"] in ("straight", "stop1")]
    lateral = [frame(s, start)[1] for s in straight]
    along = [frame(s, start)[0] for s in straight]
    max_lat = float(np.max(np.abs(lateral))) if lateral else None
    result["straight"] = {
        "distance_m": round(along[-1], 3),
        "max_lateral_m": round(max_lat, 3),
        "final_lateral_m": round(lateral[-1], 3),
        "final_heading_deg": round(math.degrees(unwrap_delta(start["yaw"], straight[-1]["yaw"])), 2),
        "in_corridor": bool(max_lat + BODY_HALF_WIDTH <= CORRIDOR_HALF_WIDTH),
    }

    # -- stage 2: turn in place by 180 deg, v = 0
    op.stage = "turn"
    turn_start = dict(op.gt)
    turned = [0.0]
    last = [turn_start["yaw"]]

    def turned_enough(g):
        turned[0] += unwrap_delta(last[0], g["yaw"])
        last[0] = g["yaw"]
        rate = abs(args.w_turn)
        return abs(turned[0]) >= math.pi - rate * args.turn_lead_s
    if args.turn_mode == "timed":
        # Operator holds w for pi/|w| seconds of robot time (teleop key "t" does the same).
        t_turn = turn_start["t"]
        ok = drive(op, 0.0, args.w_turn, lambda g: g["t"] - t_turn >= math.pi / abs(args.w_turn), 60)
    else:
        ok = drive(op, 0.0, args.w_turn, turned_enough, 60)
    op.stage = "stop2"
    settle(op)
    end = op.gt
    turn_samples = [s for s in op.samples if s["stage"] in ("turn", "stop2")]
    drift = [math.hypot(s["x"] - turn_start["x"], s["y"] - turn_start["y"]) for s in turn_samples]
    total = 0.0
    prev = turn_start["yaw"]
    for s in turn_samples:
        total += unwrap_delta(prev, s["yaw"])
        prev = s["yaw"]
    result["turn"] = {
        "reached": ok,
        "angle_deg": round(math.degrees(total), 2),
        "error_deg": round(math.degrees(abs(total) - math.pi), 2),
        "final_drift_m": round(math.hypot(end["x"] - turn_start["x"], end["y"] - turn_start["y"]), 3),
        "max_drift_m": round(max(drift), 3),
    }

    # -- stage 3: arc until the start-line level, constant v and w
    op.stage = "arc"
    arc_start = dict(op.gt)
    ok = drive(op, args.v_arc, args.w_arc, lambda g: frame(g, start)[0] <= 0.0, 150)
    op.stage = "stop3"
    settle(op)
    arc = [s for s in op.samples if s["stage"] == "arc"]
    # Fit on the constant-command part (skip the first 1.5 s ramp/transient).
    t_first = arc[0]["t"] if arc else 0
    steady = [(s["x"], s["y"]) for s in arc if s["t"] - t_first > 1.5]
    radius, _ = fit_circle(steady)
    final = op.gt
    # Team metric (tools/onsite_course.py): mean |distance to the commanded circle - R|, the
    # circle being tangent to the heading at the arc start.
    r_cmd = args.v_arc / abs(args.w_arc)
    side = math.copysign(1.0, args.w_arc)
    cx = arc_start["x"] - side * r_cmd * math.sin(arc_start["yaw"])
    cy = arc_start["y"] + side * r_cmd * math.cos(arc_start["yaw"])
    radial = [abs(math.hypot(s["x"] - cx, s["y"] - cy) - r_cmd) for s in arc]
    result["arc"] = {
        "reached_start_line": ok,
        "commanded_R_m": round(args.v_arc / abs(args.w_arc), 3),
        "fitted_R_m": None if radius is None else round(radius, 3),
        "R_in_3_4": None if radius is None else bool(3.0 <= radius <= 4.0),
        "heading_change_deg": round(math.degrees(unwrap_delta(arc_start["yaw"], final["yaw"])), 2),
        "final_along_m": round(frame(final, start)[0], 3),
        "final_lateral_m": round(frame(final, start)[1], 3),
        "mean_radial_error_m": round(float(np.mean(radial)), 3) if radial else None,
    }
    turn = result["turn"]
    result["team_criteria"] = {
        "straight": bool(result["straight"]["in_corridor"] and result["stages"]["straight_reached"]),
        "turn": bool(abs(turn["error_deg"]) <= 10 and turn["max_drift_m"] <= 0.25),
        "arc": bool(ok and result["arc"]["mean_radial_error_m"] is not None
                    and result["arc"]["mean_radial_error_m"] <= 0.45),
    }

    # -- sit
    op.stage = "sit"
    op.cmd = None
    op.mode("sit")
    sat = op.wait_state("PASSIVE", 10)
    op.pump(0.5)
    result["stages"]["sat_down"] = sat
    return result


def summarize(op, result, chain):
    moving = [s for s in op.samples if s["stage"] in ("straight", "stop1", "turn", "stop2", "arc", "stop3")]
    result["stability"] = {"roll": stats([s["roll"] for s in moving]),
                           "pitch": stats([s["pitch"] for s in moving])}
    # lying before stand-up and after sit-down is not a fall
    result["falls"] = int(any(s["fallen"] for s in moving))
    final = op.telemetry[-1] if op.telemetry else {}
    result["runtime"] = {
        "final_state": final.get("state"), "faults": final.get("faults"),
        "counters": final.get("counters"), "rejects": final.get("rejects"),
    }
    timing = [m["timing"] for m in op.telemetry if m.get("timing")]

    def agg(key):
        rows = [t[key] for t in timing if t.get(key)]
        if not rows:
            return None
        return {"mean": round(float(np.mean([r["mean"] for r in rows])), 3),
                "p99_max": round(float(np.max([r["p99"] for r in rows])), 3),
                "max": round(float(np.max([r["max"] for r in rows])), 3)}
    result["timing_ms"] = {k: agg(k) for k in ("period_ms", "work_ms", "policy_ms")}
    result["sim_time_s"] = op.samples[-1]["t"] if op.samples else None
    return result


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--name", default="scenario")
    p.add_argument("--out", default="/runs/scenario")
    p.add_argument("--kp", type=float, default=20.0)
    p.add_argument("--kd", type=float, default=0.5)
    p.add_argument("--no-residual", action="store_true")
    p.add_argument("--residual-scale", type=float)
    p.add_argument("--policy", choices=("pretrained", "t3", "onsite"),
                   help="runtime --policy preset (overrides --no-residual/--residual-scale)")
    p.add_argument("--config", action="append", default=[], help="extra runtime config overlay")
    p.add_argument("--v", type=float, default=0.4)
    p.add_argument("--w-turn", type=float, default=0.5)
    p.add_argument("--w-arc", type=float, default=0.105)
    p.add_argument("--v-arc", type=float, help="arc speed (default --v)")
    p.add_argument("--turn-lead-s", type=float, default=0.3)
    p.add_argument("--turn-mode", choices=("timed", "visual"), default="timed")
    p.add_argument("--real-time", action="store_true")
    p.add_argument("--set", action="append", default=[], help="runtime config override")
    p.add_argument("--emu", action="append", default=[], help="extra emulator arg, e.g. --emu=--loss=0.01")
    p.add_argument("--port-offset", type=int, default=0)
    args = p.parse_args(argv)
    if args.v_arc is None:
        args.v_arc = args.v

    runtime_args = ["--kp", str(args.kp), "--kd", str(args.kd)]
    for item in args.config:
        runtime_args += ["--config", item]
    if args.policy:
        runtime_args += ["--policy", args.policy]
        args.no_residual = args.policy == "pretrained"
    elif args.no_residual:
        runtime_args.append("--no-residual")
    else:
        runtime_args += ["--residual-scale", str(0.35 if args.residual_scale is None else args.residual_scale)]
    for item in args.set:
        runtime_args += ["--set", item]
    result = {"name": args.name, "kp": args.kp, "kd": args.kd, "residual": not args.no_residual,
              "policy": args.policy, "config": args.config,
              "v": args.v, "v_arc": args.v_arc, "w_turn": args.w_turn, "turn_mode": args.turn_mode, "set": args.set, "w_arc": args.w_arc,
              "emulator": "real-time" if args.real_time else "tick-locked", "emulator_args": args.emu}
    with Chain(args.out, args.name, runtime_args, args.emu, tick_locked=not args.real_time,
               base_port=args.port_offset) as chain:
        op = Operator(chain)
        try:
            result.update(run_scenario(op, args))
            result["error"] = None
        except RuntimeError as error:
            result["error"] = str(error)
        summarize(op, result, chain)
    path = Path(args.out) / f"{args.name}.json"
    path.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    return 0 if result["error"] is None and not result["falls"] else 1


if __name__ == "__main__":
    sys.exit(main())
