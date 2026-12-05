"""Score training checkpoints on the 'select' suite (seeds disjoint from the report seeds).

Incremental: checkpoints already scored in <run>/selection.jsonl are skipped.
Writes <run>/best_selected.npz (+ selection.json) for the best score.

  python3 select_checkpoints.py --run /runs/train_v1 --workers 1 [--include-initial] [--loop 600]
"""

import argparse
import json
import shutil
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from scenario_eval import SUITES, run_job

SELECT_FIRST_SEED = 5100  # report uses 7100+


def selection_score(eps):
    """Higher is better. Proxy points minus continuous penalties (falls dominate)."""
    def g(e, path, default):
        cur = e
        for k in path.split("."):
            cur = cur.get(k) if isinstance(cur, dict) else None
            if cur is None:
                return default
        return cur
    pts = np.mean([e["points_proxy"] for e in eps])
    falls = np.mean([e["fallen"] for e in eps])
    drift = np.mean([min(2.0, g(e, "turn.drift_m", 2.0)) for e in eps])
    turn = np.mean([min(90.0, abs(g(e, "turn.angle_error_deg", 90.0))) for e in eps]) / 30.0
    rerr = np.mean([min(2.0, abs(g(e, "arc.r_err_rel", 2.0))) for e in eps])
    lat = np.mean([min(0.6, g(e, "straight.max_abs_lateral_m", 0.6)) for e in eps])
    rp = np.mean([g(e, "straight.roll_rms_deg", 5) + g(e, "straight.pitch_rms_deg", 5) for e in eps]) / 10
    score = pts - 10 * falls - drift - turn - rerr - 2 * lat - rp
    return float(score), {"points": float(pts), "fall_rate": float(falls), "turn_drift_m": float(drift),
                          "turn_err_deg": float(turn * 30), "r_err_rel": float(rerr), "lat_max_m": float(lat),
                          "rp_rms_sum_deg": float(rp * 10)}


def evaluate(path, workers, seeds):
    conds, profs = SUITES["select"]
    spec = (None, None, None) if path is None else (str(path), None, None)
    name = "wtw_pretrained" if path is None else path.name
    jobs = [(name, spec, c, p, SELECT_FIRST_SEED + i) for c in conds for p in profs for i in range(seeds)]
    with Pool(workers, maxtasksperchild=40) as pool:
        eps = list(pool.imap_unordered(run_job, jobs))
    return eps


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--workers", type=int, default=1)
    ap.add_argument("--seeds", type=int, default=1)
    ap.add_argument("--include-initial", action="store_true")
    ap.add_argument("--include-wtw", action="store_true", help="also score pretrained WTW (reference, never selected)")
    ap.add_argument("--loop", type=float, default=0, help="poll for new checkpoints every N s until training ends")
    args = ap.parse_args()
    log = args.run / "selection.jsonl"
    while True:
        done = set()
        if log.exists():
            done = {json.loads(line)["file"] for line in log.read_text().splitlines() if line.strip()}
        cands = sorted((args.run / "checkpoints").glob("residual_*.npz"))
        if args.include_initial and (args.run / "initial.npz").exists():
            cands = [args.run / "initial.npz", *cands]
        if args.include_wtw and "wtw_pretrained" not in done:
            cands = [None, *cands]
        for path in cands:
            if path is not None and path.name in done:
                continue
            t0 = time.time()
            eps = evaluate(path, args.workers, args.seeds)
            score, parts = selection_score(eps)
            row = {"file": "wtw_pretrained" if path is None else path.name,
                   "steps": int(path.stem.split("_")[-1]) if path is not None and path.stem[-1].isdigit() else 0,
                   "score": score, **parts, "episodes": len(eps), "wall_s": round(time.time() - t0, 1)}
            with log.open("a") as f:
                f.write(json.dumps(row) + "\n")
            print(json.dumps(row), flush=True)
        rows = [json.loads(line) for line in log.read_text().splitlines() if line.strip()] if log.exists() else []
        if rows:
            best = max((r for r in rows if r["file"] != "wtw_pretrained"), key=lambda r: r["score"])
            src = args.run / ("initial.npz" if best["file"] == "initial.npz" else f"checkpoints/{best['file']}")
            shutil.copyfile(src, args.run / "best_selected.npz")
            (args.run / "selection.json").write_text(json.dumps({"best": best, "all": rows}, indent=1) + "\n")
        status = json.loads((args.run / "status.json").read_text()) if (args.run / "status.json").exists() else {}
        if not args.loop or status.get("state") in ("complete", "failed"):
            if status.get("state") in ("complete", "failed") and args.loop:
                continue_once = [p for p in sorted((args.run / "checkpoints").glob("residual_*.npz"))
                                 if p.name not in {r["file"] for r in rows}]
                if continue_once:
                    continue
            break
        time.sleep(args.loop)


if __name__ == "__main__":
    main()
