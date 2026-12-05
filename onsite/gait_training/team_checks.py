"""Independent checks of the team's on-site variant with THEIR evaluator (participant/t3/tools/onsite_course.py).

Two modes (participant/ is only imported, never modified):

  candidates  my residuals vs the team's variant on the same seeds as their report (nominal 722000+12,
              stress 722100+20, stress=1.0, mixed directions, FreeDog joint limits), with and without the turn trim.
  robustness  the team's chosen variant (OnsiteWalkingPolicy(onsite_robust_residual.npz, turn=residual.npz) + trim)
              vs original WTW (+ the same trim) under conditions their report does not cover: PD gains 20/0.5 and
              30/0.7, payload 1..3 kg, one-step command delay, lower command speeds (turn trim inactive away from
              +-0.55 rad/s), starts from a stand and stops (built into every episode).

  python3 team_checks.py robustness --workers 3 --seeds 6 --out /runs/team/robustness.json
  python3 team_checks.py candidates --workers 3 --residual mine_v2=/runs/train_v2/final.npz --out /runs/team/candidates.json
"""

import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path
from statistics import mean

import numpy as np

HERE = Path(__file__).resolve().parent
T3 = Path(os.environ.get("T3_ROOT", HERE.parents[1] / "participant" / "t3"))
sys.path.insert(0, str(T3))

from go1_t3.onsite_policy import OnsiteWalkingPolicy  # noqa: E402
from go1_t3.policy import WalkingPolicy  # noqa: E402
from tools.onsite_compare import SDK_LIMITS  # noqa: E402
from tools.onsite_conditions import Conditions  # noqa: E402
from tools.onsite_course import Course, read_sdk_limits  # noqa: E402

W = T3 / "weights"
TEAM = {"residual": str(W / "onsite_robust_residual.npz"), "turn": str(W / "residual.npz"), "trim": True}
WTW_TRIM = {"residual": None, "turn": None, "trim": True}
WTW_RAW = {"residual": None, "turn": None, "trim": False}

# name -> (episode kwargs, Conditions overrides, (kp, kd))
ROBUST = {
    "nominal_g45": ({}, {}, (45.0, 1.0)),
    "gains_30_0.7": ({}, {}, (30.0, 0.7)),
    "gains_20_0.5": ({}, {}, (20.0, 0.5)),
    "payload_1kg": ({}, {"payload_kg": 1.0, "payload_x_m": 0.10}, (45.0, 1.0)),
    "payload_2kg": ({}, {"payload_kg": 2.0, "payload_x_m": 0.10}, (45.0, 1.0)),
    "payload_3kg": ({}, {"payload_kg": 3.0, "payload_x_m": 0.10}, (45.0, 1.0)),
    "payload_2kg_g30": ({}, {"payload_kg": 2.0, "payload_x_m": 0.10}, (30.0, 0.7)),
    "delay_20ms": ({}, {"delay": True}, (45.0, 1.0)),
    "slow_0.3_turn0.3_arc0.35": (dict(straight_mps=0.3, turn_rad_s=0.3, arc_mps=0.35, arc_rad_s=0.1), {}, (45.0, 1.0)),
    "slow_0.4_turn0.45_arc0.4": (dict(straight_mps=0.4, turn_rad_s=0.45, arc_mps=0.4, arc_rad_s=0.12), {}, (45.0, 1.0)),
    "turn0.55_arc0.35": (dict(straight_mps=0.4, turn_rad_s=0.55, arc_mps=0.35, arc_rad_s=0.1), {}, (45.0, 1.0)),
}


class NoTrimOnsitePolicy(OnsiteWalkingPolicy):
    """Same two residuals as the team's variant but without the turn trim."""

    def step(self, q, dq, quat, velocity):
        vx, vy, yaw = velocity
        turning = max(abs(vx), abs(vy)) < 0.01 <= abs(yaw)
        residual = self.turn_residual if turning and self.turn_residual is not None else self.residual
        return self._step(q, dq, quat, velocity, residual)


def make_policy(spec):
    if spec["trim"]:
        return OnsiteWalkingPolicy(residual_weights=spec["residual"], turn_weights=spec["turn"])
    if spec["turn"] is not None:
        return NoTrimOnsitePolicy(residual_weights=spec["residual"], turn_weights=spec["turn"])
    return WalkingPolicy(residual_weights=spec["residual"])


def summarize(rows):
    turns = [r["turn"] for r in rows if r["turn"] is not None]
    arcs = [r["arc"] for r in rows if r["arc"] is not None]
    m = lambda xs: float(mean(xs)) if xs else None  # noqa: E731
    return {
        "episodes": len(rows), "falls": sum(r["fallen"] for r in rows),
        "full_successes": sum(r["straight"]["success"] and bool(r["turn"] and r["turn"]["success"])
                              and bool(r["arc"] and r["arc"]["success"]) for r in rows),
        "straight_ok": sum(r["straight"]["success"] for r in rows),
        "turn_ok": sum(t["success"] for t in turns), "arc_ok": sum(a["success"] for a in arcs),
        "arc_crossed": sum(a["crossed_start_line"] for a in arcs),
        "straight_extent_m": m([r["straight"]["max_extent_from_center_m"] for r in rows]),
        "straight_heading_deg": m([r["straight"]["exit_heading_error_deg"] for r in rows]),
        "straight_s": m([r["straight"]["seconds"] for r in rows]),
        "turn_drift_m": m([t["max_drift_m"] for t in turns]), "turn_err_deg": m([t["angle_error_deg"] for t in turns]),
        "turn_s": m([t["seconds"] for t in turns]),
        "arc_radial_err_m": m([a["mean_radial_error_m"] for a in arcs]),
        "arc_stop_drift_m": m([a["stop_drift_m"] for a in arcs]),
        "max_tilt_deg": m([r["max_tilt_deg"] for r in rows]), "min_height_m": m([r["min_height_m"] for r in rows]),
    }


def run_robust(job):
    policy_name, spec, cond_name, seeds = job
    kwargs, overrides, (kp, kd) = ROBUST[cond_name]
    course = Course(joint_limits=read_sdk_limits(SDK_LIMITS))
    policy = make_policy(spec)
    policy.kp, policy.kd = kp, kd
    rows = []
    for i, seed in enumerate(seeds):
        conditions = replace(Conditions(), **overrides)
        row = course.episode(policy, seed, (-1) ** i, conditions=conditions, opposite_arc=i % 4 >= 2, **kwargs)
        row["conditions"] = asdict(conditions)
        rows.append(row)
    return policy_name, cond_name, {"summary": summarize(rows), "kp": kp, "kd": kd, "commands": kwargs,
                                    "trials": rows}


def run_candidate(job):
    name, spec, kind, seeds, stress = job
    course = Course(joint_limits=read_sdk_limits(SDK_LIMITS))
    policy = make_policy(spec)
    rows = []
    for i, seed in enumerate(seeds):  # identical to tools.onsite_course.evaluate(mixed_directions=True)
        rng = np.random.default_rng(seed + 50000)
        friction = damping = 1.0  # onsite_compare does not pass perturbed=True
        conditions = Conditions.sample(rng, stress) if stress else None
        row = course.episode(policy, seed, (-1) ** i, friction=friction, damping=damping, conditions=conditions,
                             opposite_arc=i % 4 >= 2)
        rows.append(row)
    return name, kind, {"summary": summarize(rows), "trials": rows}


def table(results, group_key):
    cols = ["falls", "full_successes", "straight_ok", "turn_ok", "arc_ok", "straight_extent_m", "straight_heading_deg",
            "turn_drift_m", "turn_err_deg", "turn_s", "arc_radial_err_m", "arc_stop_drift_m", "max_tilt_deg"]
    lines = ["| " + group_key + " | policy | n | " + " | ".join(cols) + " |", "|" + "---|" * (len(cols) + 3)]
    for g in sorted(results):
        for p in sorted(results[g]):
            s = results[g][p]["summary"]
            cells = [g, p, str(s["episodes"])]
            for c in cols:
                v = s[c]
                cells.append("-" if v is None else (f"{v:.3f}" if isinstance(v, float) else str(v)))
            lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=("robustness", "candidates"))
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--seeds", type=int, default=6)
    ap.add_argument("--seed-base", type=int, default=722000)
    ap.add_argument("--conditions", nargs="*")
    ap.add_argument("--residual", nargs="*", default=[], help="name=path (my candidates)")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    t0 = time.time()
    results = {}
    if args.mode == "robustness":
        seeds = tuple(range(args.seed_base, args.seed_base + args.seeds))
        pols = {"team_variant": TEAM, "wtw_same_trim": WTW_TRIM}
        jobs = [(p, s, c, seeds) for c in (args.conditions or ROBUST) for p, s in pols.items()]
        fn, group = run_robust, "condition"
    else:
        nominal = tuple(range(args.seed_base, args.seed_base + 12))
        stress = tuple(range(args.seed_base + 100, args.seed_base + 120))
        pols = {"team_variant": TEAM,
                "team_variant_no_trim": {**TEAM, "trim": False},
                "wtw": WTW_RAW}
        for item in args.residual:
            name, path = item.split("=", 1)
            pols[f"{name}_trim"] = {"residual": path, "turn": None, "trim": True}
            pols[f"{name}_no_trim"] = {"residual": path, "turn": None, "trim": False}
        jobs = [(n, s, kind, sd, st) for n, s in pols.items()
                for kind, sd, st in (("nominal", nominal, 0.0), ("stress", stress, 1.0))]
        fn, group = run_candidate, "series"
    with ProcessPoolExecutor(args.workers) as pool:
        for a, b, res in pool.map(fn, jobs):
            results.setdefault(b, {})[a] = res
            print(a, b, json.dumps(res["summary"]), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps({"mode": args.mode, "wall_s": round(time.time() - t0, 1), "policies":
                                    {k: v for k, v in pols.items()}, "results": results}, indent=1) + "\n")
    md = table(results, group)
    args.out.with_suffix(".md").write_text(md + "\n")
    print(md)


if __name__ == "__main__":
    main()
