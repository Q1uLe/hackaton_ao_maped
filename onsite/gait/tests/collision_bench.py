"""Cost of the team's SDK self-collision checker (go1_t3.freedog.CollisionChecker) per frame.

Runs Controller + emulator physics in-process (stand up, walk, turn, arc, stop, sit) and calls
check_path(measured q, commanded q) exactly as FreeDog's Go1Safety.build does for every sent
frame. Prints timing percentiles, number of interpolation samples and rejections.

    PYTHONPATH=/repo/participant/t3 python3 tests/collision_bench.py --config config/jetson_100hz.json
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

GAIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(GAIT))
sys.path.insert(0, str(GAIT / "sim"))
from emulator import Robot  # noqa: E402
from go1_gait.config import load_config  # noqa: E402
from go1_gait.controller import Controller, Snapshot  # noqa: E402
from go1_gait.run import build_policy  # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--config", action="append", default=[])
    p.add_argument("--set", action="append", default=[])
    p.add_argument("--out")
    args = p.parse_args()
    from go1_t3.freedog import CollisionChecker
    from go1_t3.safety import TRANSITION_STEP

    t0 = time.perf_counter()
    checker = CollisionChecker()
    init_s = time.perf_counter() - t0
    cfg = load_config(args.config, args.set)
    robot = Robot(dt=cfg["loop"]["period_s"], substeps=max(1, round(cfg["loop"]["period_s"] / 0.002)))
    ctrl = Controller(cfg, build_policy(cfg), motion_enabled=True)
    d = robot.data
    t = 0.0
    costs, samples, rejects, states = [], [], {}, []

    def tick(msg=None):
        nonlocal t
        if msg is not None:
            ctrl.handle_message(msg, t)
        q = d.qpos[robot.qadr].copy()
        snap = Snapshot(q, d.qvel[robot.vadr].copy(), d.qpos[3:7].copy())
        out = ctrl.update(snap, t)
        if out is not None:
            target = out[:, 0]
            s = time.perf_counter()
            ok = checker.check_path(q, target)
            costs.append(time.perf_counter() - s)
            states.append(ctrl.state)
            samples.append(math.ceil(np.max(np.abs(target - q)) / TRANSITION_STEP))
            if not ok:
                rejects[ctrl.state] = rejects.get(ctrl.state, 0) + 1
        robot.command = (np.full(12, 10), out)
        robot.step()
        t += robot.dt

    def run(seconds, msg):
        for _ in range(max(1, int(seconds / robot.dt))):
            tick(msg)

    tick()
    tick({"mode": "stand_up"})
    while ctrl.state != "STAND":
        tick({"heartbeat": True})
    run(4.0, {"vx": 0.4, "wz": 0.0})
    run(2.0, {"vx": 0.0, "wz": 0.0})
    run(4.0, {"vx": 0.0, "wz": 0.55})
    run(2.0, {"vx": 0.0, "wz": 0.0})
    run(4.0, {"vx": 0.4, "wz": 0.105})
    run(3.0, {"vx": 0.0, "wz": 0.0})
    tick({"mode": "sit"})
    while ctrl.state != "PASSIVE":
        tick({"heartbeat": True})
    c = np.array(costs) * 1e3
    n = np.array(samples)
    result = {
        "config": args.config, "period_s": robot.dt, "frames": len(c), "init_s": round(init_s, 3),
        "ms_p50": round(float(np.percentile(c, 50)), 3), "ms_p90": round(float(np.percentile(c, 90)), 3),
        "ms_p99": round(float(np.percentile(c, 99)), 3), "ms_max": round(float(c.max()), 3),
        "samples_p50": int(np.percentile(n, 50)), "samples_p99": int(np.percentile(n, 99)),
        "samples_max": int(n.max()), "ms_per_sample": round(float(c.sum() / max(1, n.sum())), 4),
        "walk_ms_p50": round(float(np.percentile(c[[x == "WALK" for x in states]], 50)), 3),
        "walk_ms_p99": round(float(np.percentile(c[[x == "WALK" for x in states]], 99)), 3),
        "walk_samples_p50": int(np.percentile(n[[x == "WALK" for x in states]], 50)),
        "rejects_by_state": rejects, "faults": ctrl.faults,
    }
    print(json.dumps(result))
    if args.out:
        Path(args.out).write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
