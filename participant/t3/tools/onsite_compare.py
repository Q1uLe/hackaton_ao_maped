"""Compare policies on matched, independent Go1 MuJoCo trials."""

import argparse
import hashlib
import json
import platform
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

from go1_t3.control import MODEL_DIR, ROOT
from go1_t3.policy import BASE_WEIGHTS, RESIDUAL_WEIGHTS
from tools.onsite_course import (
    ARC_MPS, ARC_RADIAL_ERROR_M, ARC_RAD_S, CORRIDOR_HALF_WIDTH_M, STRAIGHT_MPS, TURN_DRIFT_M,
    TURN_RAD_S, TURN_TOLERANCE_DEG, evaluate, read_sdk_limits,
)


SDK_LIMITS = ROOT / "results" / "onsite" / "sdk-loopback-arm64.json"
def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def run_policy(weights, trim, turn_weights, limits_path, stress, nominal_seeds, stress_seeds):
    limits = read_sdk_limits(limits_path)
    options = dict(turn_trim=trim, turn_weights=turn_weights, joint_limits=limits, mixed_directions=True)
    return {
        "residual_sha256": digest(weights) if weights else None,
        "turn_residual_sha256": digest(turn_weights) if turn_weights else None,
        "turn_trim": trim,
        "nominal": evaluate(weights, nominal_seeds, **options),
        "stress": evaluate(weights, stress_seeds, stress=stress, **options),
    }


METRICS = {
    "turn_drift_m": ("turn", "max_drift_m"),
    "turn_time_s": ("turn", "seconds"),
    "turn_angle_error_deg": ("turn", "angle_error_deg"),
    "arc_radial_error_m": ("arc", "mean_radial_error_m"),
    "arc_stop_drift_m": ("arc", "stop_drift_m"),
    "straight_extent_m": ("straight", "max_extent_from_center_m"),
    "straight_heading_error_deg": ("straight", "exit_heading_error_deg"),
    "straight_seconds": ("straight", "seconds"),
    "max_tilt_deg": ("max_tilt_deg",),
}


def value(trial, keys):
    for key in keys:
        if trial is None:
            break
        trial = trial[key]
    return trial


def paired(before, after):
    trials = zip(before["trials"], after["trials"], strict=True)
    rows = []
    for old, new in trials:
        for field in ("seed", "direction", "friction", "damping", "conditions"):
            if old.get(field) != new.get(field):
                raise ValueError(f"unmatched scenario field: {field}")
        rows.append((old, new))
    result = {}
    rng = np.random.default_rng(12871)
    for name, keys in METRICS.items():
        pairs = [(value(old, keys), value(new, keys)) for old, new in rows]
        pairs = [(old, new) for old, new in pairs if old is not None and new is not None]
        if not pairs:
            continue
        old, new = np.asarray(pairs).T
        gains = old - new
        interval = np.quantile(rng.choice(gains, (10000, len(gains))).mean(axis=1), [.025, .975])
        result[name] = {"pairs": len(pairs), "before_mean": float(old.mean()), "after_mean": float(new.mean()),
                        "improvement": float(gains.mean()), "bootstrap_95": interval.tolist()}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate", required=True, type=Path)
    parser.add_argument("--turn-residual", type=Path)
    parser.add_argument("--sdk-limits", type=Path, default=SDK_LIMITS)
    parser.add_argument("--stress", type=float, default=1.0)
    parser.add_argument("--workers", type=int, default=4, choices=range(1, 5))
    parser.add_argument("--seed-base", type=int, default=716000)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if not 0 < args.stress <= 1.5:
        parser.error("--stress must be greater than zero and at most 1.5")
    nominal_seeds = tuple(range(args.seed_base, args.seed_base + 12))
    stress_seeds = tuple(range(args.seed_base + 100, args.seed_base + 120))
    policies = {
        "walk_these_ways": (None, False, None),
        "walk_these_ways_same_trim": (None, True, None),
        "t3_onsite": (RESIDUAL_WEIGHTS, True, None),
        "candidate": (args.candidate, True, args.turn_residual),
    }
    with ProcessPoolExecutor(args.workers) as pool:
        jobs = {name: pool.submit(run_policy, weights, trim, turn_weights, args.sdk_limits, args.stress,
                                  nominal_seeds, stress_seeds)
                for name, (weights, trim, turn_weights) in policies.items()}
        results = {}
        for name, job in jobs.items():
            result = job.result()
            results[name] = result
            print(name, [(kind, result[kind]["full_successes"], result[kind]["falls"])
                         for kind in ("nominal", "stress")], flush=True)
    report = {
        "base_sha256": digest(BASE_WEIGHTS), "sdk_limits_sha256": digest(args.sdk_limits),
        "scene_sha256": {name: digest(MODEL_DIR / name) for name in ("scene.xml", "go1.xml", "t2_collision_pairs.csv")},
        "python": platform.python_version(), "numpy": np.__version__, "mujoco": mujoco.__version__,
        "stress": args.stress, "nominal_seeds": nominal_seeds, "stress_seeds": stress_seeds,
        "commands": {"straight_mps": STRAIGHT_MPS, "turn_rad_s": TURN_RAD_S,
                     "arc_mps": ARC_MPS, "arc_rad_s": ARC_RAD_S},
        "local_tolerances": {"corridor_half_width_m": CORRIDOR_HALF_WIDTH_M, "turn_drift_m": TURN_DRIFT_M,
                             "turn_angle_deg": TURN_TOLERANCE_DEG, "arc_radial_error_m": ARC_RADIAL_ERROR_M},
        "policies": results,
        "paired": {
            baseline: {kind: paired(results[baseline][kind], results["candidate"][kind])
                       for kind in ("nominal", "stress")}
            for baseline in ("walk_these_ways", "walk_these_ways_same_trim", "t3_onsite")
        },
    }
    args.output.parent.mkdir(exist_ok=True, parents=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
