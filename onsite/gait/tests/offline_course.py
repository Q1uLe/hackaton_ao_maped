"""In-process replica of the team's course (participant/t3/tools/onsite_course.py) driven
through our Controller (no UDP, no SDK) to isolate runtime differences quickly.

straight v until 3 m -> 0.8 s zero -> turn w until 180 deg -> 0.8 s zero -> arc (v_arc, w_arc)
until the start line -> 1 s zero. Metrics follow onsite_course.py (turn max drift from the
pivot, arc mean radial error to the commanded circle, straight exit heading).

    PYTHONPATH=/repo/participant/t3 python3 tests/offline_course.py --config config/policy_onsite.json \
        --set policy.kp=45 --set policy.kd=1.0 --set command.heading_mode=\\"off\\"
Ablations: --set command.accel=[100,100,100] (no ramps), --set command.auto_stand_after_s=0.02
(stop -> STAND right away, like the team's static stand at zero command).
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

GAIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(GAIT))
sys.path.insert(0, str(GAIT / "sim"))
from emulator import Robot, quat_to_rpy  # noqa: E402
from go1_gait.config import load_config  # noqa: E402
from go1_gait.controller import Controller, Snapshot  # noqa: E402
from go1_gait.run import build_policy  # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--config", action="append", default=[])
    p.add_argument("--set", action="append", default=[])
    p.add_argument("--v", type=float, default=0.6)
    p.add_argument("--w-turn", type=float, default=0.55)
    p.add_argument("--v-arc", type=float, default=0.525)
    p.add_argument("--w-arc", type=float, default=0.15)
    p.add_argument("--direction", type=float, default=1.0, help="first episode direction")
    p.add_argument("--label", default="")
    p.add_argument("--start", choices=("lying", "standing"), default="lying",
                   help="robot pose before stand_up (standing ~ team's home keyframe)")
    p.add_argument("--seeds", type=int, nargs="+", default=[0],
                   help="per seed: random body velocity kick before the course (team: qvel ~ N(0, 0.07)); "
                        "direction alternates +1/-1 like onsite_course.evaluate")
    args = p.parse_args()
    rows = [episode(args, seed, (-1) ** i * args.direction) for i, seed in enumerate(args.seeds)]
    for row in rows:
        print(json.dumps(row))
    keys = ("max_lateral_m", "exit_heading_deg", "turn_err_deg", "turn_drift_m", "arc_radial_err_m")
    summary = {"label": args.label, "episodes": len(rows), "team_pass": sum(r["team_pass"] for r in rows),
               "straight_pass": sum(r["straight_pass"] for r in rows),
               "turn_pass": sum(r["turn_pass"] for r in rows), "arc_pass": sum(r["arc_pass"] for r in rows)}
    summary.update({f"mean_{k}": round(float(np.mean([abs(r[k]) for r in rows])), 3) for k in keys})
    print("SUMMARY " + json.dumps(summary))


def episode(args, seed, direction):  # noqa: C901
    cfg = load_config(args.config, args.set)
    robot = Robot(dt=cfg["loop"]["period_s"], substeps=max(1, round(cfg["loop"]["period_s"] / 0.002)), start=args.start)
    ctrl = Controller(cfg, build_policy(cfg), motion_enabled=True)
    d = robot.data
    t = [0.0]
    msg = [{"vx": 0.0, "wz": 0.0}]

    def yaw():
        return quat_to_rpy(d.qpos[3:7])[2]

    def tick():
        ctrl.handle_message(msg[0], t[0])
        snap = Snapshot(d.qpos[robot.qadr].copy(), d.qvel[robot.vadr].copy(), d.qpos[3:7].copy())
        robot.command = (np.full(12, 10), ctrl.update(snap, t[0]))
        robot.step()
        t[0] += robot.dt

    def run(seconds, observe=None, finish=None):
        for _ in range(int(seconds / robot.dt)):
            tick()
            if observe:
                observe()
            if finish and finish():
                return True
        return False

    msg[0] = {"heartbeat": True}
    tick()
    ctrl.handle_message({"mode": "stand_up"}, t[0])
    while ctrl.state != "STAND":
        tick()
    run(1.0)
    if seed:
        rng = np.random.default_rng(seed)
        d.qvel[:] += rng.normal(0, 0.07, len(d.qvel))
    origin, heading = d.qpos[:2].copy(), yaw()
    fwd = np.array([math.cos(heading), math.sin(heading)])
    lat = np.array([-fwd[1], fwd[0]])
    progress = lambda: float((d.qpos[:2] - origin) @ fwd)  # noqa: E731
    lateral = []
    msg[0] = {"vx": args.v, "wz": 0.0}
    ok_s = run(12.0, lambda: lateral.append(float((d.qpos[:2] - origin) @ lat)), lambda: progress() >= 3)
    msg[0] = {"vx": 0.0, "wz": 0.0}
    run(0.8, lambda: lateral.append(float((d.qpos[:2] - origin) @ lat)))
    exit_heading = math.degrees(math.remainder(yaw() - heading, math.tau))

    pivot, prev = d.qpos[:2].copy(), [yaw()]
    rot, drift = [0.0], [0.0]

    def turn_obs():
        y = yaw()
        rot[0] += math.remainder(y - prev[0], math.tau)
        prev[0] = y
        drift[0] = max(drift[0], float(np.linalg.norm(d.qpos[:2] - pivot)))
    wz = direction * args.w_turn
    msg[0] = {"vx": 0.0, "wz": wz}
    t0 = t[0]
    run(20.0, turn_obs, lambda: rot[0] * direction >= math.pi)
    turn_s = t[0] - t0
    msg[0] = {"vx": 0.0, "wz": 0.0}
    run(0.8, turn_obs)
    turn_err = abs(math.degrees(rot[0] * direction) - 180)

    xy, hdg = d.qpos[:2].copy(), yaw()
    radius = args.v_arc / args.w_arc
    center = xy + direction * radius * np.array([-math.sin(hdg), math.cos(hdg)])
    radial = []
    msg[0] = {"vx": args.v_arc, "wz": direction * args.w_arc}
    reached = run(24.0, lambda: radial.append(abs(float(np.linalg.norm(d.qpos[:2] - center)) - radius)),
                  lambda: progress() <= 0)
    msg[0] = {"vx": 0.0, "wz": 0.0}
    run(1.0)
    max_lat = max(map(abs, lateral))
    radial_err = float(np.mean(radial))
    return {
        "label": args.label, "seed": seed, "direction": direction,
        "straight_pass": bool(ok_s and max_lat + 0.15 <= 0.4),
        "turn_pass": bool(turn_err <= 10 and drift[0] <= 0.25),
        "arc_pass": bool(reached and radial_err <= 0.45),
        "straight_ok": bool(ok_s), "max_lateral_m": round(max(map(abs, lateral)), 3),
        "exit_heading_deg": round(exit_heading, 2),
        "turn_err_deg": round(turn_err, 1), "turn_drift_m": round(drift[0], 3), "turn_s": round(turn_s, 1),
        "arc_reached": bool(reached), "arc_radial_err_m": round(float(np.mean(radial)), 3),
        "team_pass": bool(ok_s and max(map(abs, lateral)) + 0.15 <= 0.4 and turn_err <= 10 and drift[0] <= 0.25
                          and reached and np.mean(radial) <= 0.45),
        "state": ctrl.state, "faults": ctrl.faults,
    }


if __name__ == "__main__":
    main()
