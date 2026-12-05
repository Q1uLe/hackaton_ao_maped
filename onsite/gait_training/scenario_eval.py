"""Headless MuJoCo evaluator of the on-site Task 1 scenario.

One episode = stand -> straight 3 m (omega = 0) -> stop -> 180 deg turn in place
(operator releases the command when the IMU yaw reaches 180 deg) -> stop ->
arc with constant (v, omega), R = v/|omega| in [3, 4] m, until the start-line
level -> stop and check the stance. Same policy + SafetyBlock + Plant chain as
participant/t3/tools/evaluate.py, plus domain variations (see common.Domain).

Example:
  python3 scenario_eval.py --policies wtw=none residual=orig --suite quick --seeds 2 --workers 3 \
      --out /runs/eval/quick.json
"""

import argparse
import json
import math
import time
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from common import (ORIGINAL_RESIDUAL, POLICY_PERIOD, SAFETY_PERIOD, Domain, Runner, roll_pitch, runtime_reset,
                    runtime_step, yaw_from_quat)

CORRIDOR_HALF_WIDTH = 0.40
BODY_HALF_WIDTH = 0.14          # Go1 trunk + legs, ~280 mm wide
LATERAL_MARGIN = CORRIDOR_HALF_WIDTH - BODY_HALF_WIDTH

# Command profiles chosen by the operator (all inside the allowed limits).
PROFILES = {
    "slow": {"v": 0.30, "turn_w": 0.30, "arc_v": 0.30, "arc_w": 0.10},   # R = 3.00 m
    "mid": {"v": 0.45, "turn_w": 0.45, "arc_v": 0.45, "arc_w": 0.13},    # R = 3.46 m
    "fast": {"v": 0.60, "turn_w": 0.60, "arc_v": 0.60, "arc_w": 0.17},   # R = 3.53 m
}

G45 = dict(kp=45.0, kd=1.0)
G20 = dict(kp=20.0, kd=0.5)
NOISE = dict(q_noise=0.01, dq_noise=0.3, imu_noise_deg=0.5)


def pushes_for(seed):
    rng = np.random.default_rng(seed + 9001)
    sign = 1 if rng.random() < 0.5 else -1
    # lateral push during the straight, a second one during the turn/arc phase
    return ((rng.uniform(2.0, 4.0), 0.15, rng.uniform(-10, 10), sign * rng.uniform(25, 35)),
            (rng.uniform(18.0, 24.0), 0.15, rng.uniform(-10, 10), -sign * rng.uniform(25, 35)))


CONDITIONS = {
    "nominal_g45": Domain(**G45),
    "nominal_g20": Domain(**G20),
    "payload2kg_g45": Domain(**G45, payload_kg=2.0),
    "payload2kg_g20": Domain(**G20, payload_kg=2.0),
    "friction0.4_g45": Domain(**G45, friction=0.4),
    "motor0.85_g45": Domain(**G45, motor=0.85),
    "motor1.15_g45": Domain(**G45, motor=1.15),
    "latency20ms_g45": Domain(**G45, latency_ms=20),
    "noise_g45": Domain(**G45, **NOISE),
    "push_g45": Domain(**G45),  # pushes filled per seed
    "lowdamp_g20": Domain(**G20, damping=0.25),
    "lowdamp_g45": Domain(**G45, damping=0.25),
    "robotlike_g20": Domain(**G20, payload_kg=1.5, payload_pos=(0.12, 0.0, 0.09), friction=0.7, motor=0.9,
                            latency_ms=10, **NOISE),
    "robotlike_g30": Domain(kp=30.0, kd=0.7, payload_kg=1.5, payload_pos=(0.12, 0.0, 0.09), friction=0.7,
                            motor=0.9, latency_ms=10, **NOISE),
    # same, but joint damping 0.5 N*m*s/rad instead of the scene's 2.0 (closer to IsaacGym where WTW was trained)
    "robotlike_g20_lowdamp": Domain(**G20, payload_kg=1.5, payload_pos=(0.12, 0.0, 0.09), friction=0.7, motor=0.9,
                                    latency_ms=10, damping=0.25, **NOISE),
}

SUITES = {
    "quick": (["nominal_g45", "nominal_g20", "payload2kg_g45", "robotlike_g20"], ["slow", "fast"]),
    "full": (list(CONDITIONS), list(PROFILES)),
    "select": (["nominal_g45", "payload2kg_g45", "robotlike_g30", "robotlike_g20_lowdamp", "push_g45",
                "latency20ms_g45"], ["slow", "mid", "fast"]),
}


def parse_spec(text):
    """'path[@heading_mode][%residual_scale]' -> (residual path or None, mode or None, scale or None)."""
    scale = None
    if "%" in text:
        text, sc = text.split("%", 1)
        scale = float(sc)
    mode = None
    if "@" in text:
        text, mode = text.split("@", 1)
    return resolve_policy(text), mode, scale


def resolve_policy(spec):
    if spec in ("none", "wtw", ""):
        return None
    if spec == "orig":
        return str(ORIGINAL_RESIDUAL)
    return spec


class Recorder:
    """Per-tick (100 Hz) body metrics for one phase."""

    def __init__(self, runner):
        self.r = runner
        self.rows = []

    def __call__(self):
        d = self.r.plant.data
        roll, pitch = roll_pitch(d.qpos[3:7])
        self.rows.append((d.time, d.qpos[0], d.qpos[1], d.qpos[2], roll, pitch, yaw_from_quat(d.qpos[3:7]),
                          d.qvel[0], d.qvel[1], d.qvel[3], d.qvel[4], d.qvel[5],
                          float(np.mean(np.abs(self.r.plant.last_torque)))))

    def array(self):
        return np.array(self.rows) if self.rows else np.zeros((0, 13))


def fit_circle(xy):
    """Algebraic (Kasa) circle fit, returns radius."""
    x, y = xy[:, 0], xy[:, 1]
    a = np.column_stack((x, y, np.ones_like(x)))
    b = x * x + y * y
    sol, *_ = np.linalg.lstsq(a, b, rcond=None)
    cx, cy = sol[0] / 2, sol[1] / 2
    return float(math.sqrt(max(sol[2] + cx * cx + cy * cy, 0.0)))


class Episode:
    def __init__(self, runner, profile, domain, seed):
        self.r = runner
        self.p = profile
        self.dom = domain
        self.seed = seed
        self.sign = 1.0 if seed % 2 == 0 else -1.0
        self.violation = 0
        self.fallen = False
        self.actions = []
        self.targets = []

    def tick_check(self, rec):
        def hook():
            rec()
            self.violation = self.violation + 1 if self.r.plant.pose_limits().any() else 0
            if self.violation * SAFETY_PERIOD > 0.5:
                self.fallen = True
        return hook

    def run_phase(self, velocity, until, timeout, moving=True):
        rec = Recorder(self.r)
        hook = self.tick_check(rec)
        steps = int(round(timeout / POLICY_PERIOD))
        done = False
        for _ in range(steps):
            if moving:
                self.r.start_motion_clock()
            ctx = runtime_step(self.r, velocity, hook)
            if ctx is not None:
                self.actions.append(self.r.policy.previous.copy())
                self.targets.append(self.r.safety.accepted[:, 0].copy())
            if self.fallen:
                break
            if until is not None and until():
                done = True
                break
        return rec.array(), done

    def body_stats(self, arr):
        if len(arr) == 0:
            return {}
        roll, pitch, z = np.degrees(arr[:, 4]), np.degrees(arr[:, 5]), arr[:, 3]
        return {"roll_rms_deg": float(np.sqrt(np.mean(roll**2))), "pitch_rms_deg": float(np.sqrt(np.mean(
            (pitch - pitch.mean())**2))), "pitch_mean_deg": float(pitch.mean()),
            "roll_peak_deg": float(np.max(np.abs(roll))), "pitch_peak_deg": float(np.max(np.abs(pitch))),
            "rp_rate_rms_dps": float(np.degrees(np.sqrt(np.mean(arr[:, 9]**2 + arr[:, 10]**2)))),
            "height_mean_m": float(z.mean()), "height_std_m": float(z.std()),
            "torque_mean_nm": float(arr[:, 12].mean())}

    def tracking(self, arr, v_cmd, w_cmd, skip=1.5):
        if len(arr) == 0:
            return {}
        t = arr[:, 0]
        steady = arr[t >= t[0] + skip]
        if len(steady) < 20:
            steady = arr
        yaw = steady[:, 6]
        vx = steady[:, 7] * np.cos(yaw) + steady[:, 8] * np.sin(yaw)
        vy = -steady[:, 7] * np.sin(yaw) + steady[:, 8] * np.cos(yaw)
        wz = steady[:, 11]
        return {"vx_mean": float(vx.mean()), "vy_mean": float(vy.mean()), "wz_mean": float(wz.mean()),
                "vx_err": float(vx.mean() - v_cmd), "wz_err": float(wz.mean() - w_cmd)}

    def run(self):
        r, p = self.r, self.p
        d = r.plant.data
        out = {"seed": self.seed, "turn_sign": self.sign}
        # 1) straight 3 m, zero omega. Corridor along world +x, centred at the start position.
        x0, y0 = float(d.qpos[0]), float(d.qpos[1])
        v = p["v"]
        arr, done = self.run_phase(np.array([v, 0, 0]), lambda: d.qpos[0] - x0 >= 3.0, 3.0 / v * 2.5 + 4)
        lat = arr[:, 2] - y0 if len(arr) else np.zeros(1)
        prog = arr[:, 1] - x0 if len(arr) else np.zeros(1)
        outside = np.abs(lat) > LATERAL_MARGIN
        first_out = float(prog[np.argmax(outside)]) if outside.any() else None
        out["straight"] = {"reached_3m": bool(done), "time_s": float(arr[-1, 0] - arr[0, 0]) if len(arr) else 0,
                           "max_abs_lateral_m": float(np.max(np.abs(lat))), "final_lateral_m": float(lat[-1]),
                           "first_exit_at_m": first_out,
                           "final_yaw_deg": float(np.degrees(arr[-1, 6])) if len(arr) else 0,
                           **self.tracking(arr, v, 0.0), **self.body_stats(arr)}
        if self.fallen:
            return self.finish(out, "straight")
        # 2) stop
        stop, _ = self.run_phase(np.zeros(3), None, 2.5, moving=False)
        out["stop1"] = {"drift_m": float(np.hypot(*(stop[-1, 1:3] - stop[0, 1:3]))), **self.body_stats(stop)}
        if self.fallen:
            return self.finish(out, "stop1")
        # 3) turn in place: release when the IMU yaw change reaches 180 deg
        w = self.sign * p["turn_w"]
        start_xy = d.qpos[:2].copy()
        yaw_meas = [yaw_from_quat(r.sensed_state()[2])]
        yaw_true = [yaw_from_quat(d.qpos[3:7])]

        def turned():
            yaw_meas.append(yaw_from_quat(r.sensed_state()[2]))
            yaw_true.append(yaw_from_quat(d.qpos[3:7]))
            return abs(np.unwrap(yaw_meas)[-1] - yaw_meas[0]) >= math.pi

        arr, done = self.run_phase(np.array([0, 0, w]), turned, math.pi / abs(w) * 3 + 3)
        stop, _ = self.run_phase(np.zeros(3), None, 2.5, moving=False)
        yaw_true.extend(stop[:, 6].tolist())
        total = abs(np.unwrap(yaw_true)[-1] - yaw_true[0]) if done else abs(np.unwrap(yaw_true)[-1] - yaw_true[0])
        out["turn"] = {"released": bool(done), "time_s": float(arr[-1, 0] - arr[0, 0]) if len(arr) else 0,
                       "final_angle_deg": float(np.degrees(total)), "angle_error_deg": float(np.degrees(total - math.pi)),
                       "drift_m": float(np.hypot(*(d.qpos[:2] - start_xy))),
                       "max_drift_m": float(np.max(np.hypot(arr[:, 1] - start_xy[0], arr[:, 2] - start_xy[1])))
                       if len(arr) else 0,
                       **self.tracking(arr, 0.0, w, skip=1.0), **self.body_stats(arr)}
        if self.fallen:
            return self.finish(out, "turn")
        # 4) arc with constant (v, omega) until the start-line level (world x <= x0)
        # the arc curves opposite to the turn, so a turn overshoot does not keep it from the start line
        av, aw = p["arc_v"], -self.sign * p["arc_w"]
        r_cmd = av / abs(aw)
        arr, done = self.run_phase(np.array([av, 0, aw]), lambda: d.qpos[0] <= x0,
                                   (math.pi / 2 * r_cmd * 1.6) / av + 6)
        arc = {"reached_start_line": bool(done), "r_cmd_m": r_cmd,
               "time_s": float(arr[-1, 0] - arr[0, 0]) if len(arr) else 0}
        if len(arr) > 50:
            steady = arr[arr[:, 0] >= arr[0, 0] + 1.0]
            r_fit = fit_circle(steady[:, 1:3]) if len(steady) > 50 else float("nan")
            path = float(np.sum(np.hypot(np.diff(steady[:, 1]), np.diff(steady[:, 2]))))
            dyaw = float(abs(np.unwrap(steady[:, 6])[-1] - steady[0, 6]))
            arc.update({"r_fit_m": r_fit, "r_path_m": path / max(dyaw, 1e-6),
                        "r_err_rel": (r_fit - r_cmd) / r_cmd})
        arc.update({**self.tracking(arr, av, aw), **self.body_stats(arr)})
        out["arc"] = arc
        if self.fallen:
            return self.finish(out, "arc")
        # 5) final stop: stable stance?
        stop, _ = self.run_phase(np.zeros(3), None, 5.5, moving=False)
        tail = stop[stop[:, 0] >= stop[-1, 0] - 1.0]
        speed = np.hypot(tail[:, 7], tail[:, 8])
        out["final_stop"] = {"stable": bool(not self.fallen and speed.max() < 0.05
                                            and np.degrees(np.abs(tail[:, 4:6])).max() < 6
                                            and tail[:, 3].min() > 0.2),
                             "drift_m": float(np.hypot(*(stop[-1, 1:3] - stop[0, 1:3]))),
                             "end_speed_mps": float(speed.max()), **self.body_stats(tail)}
        return self.finish(out, None)

    def finish(self, out, fell_in):
        out["fallen"] = self.fallen
        out["fell_in"] = fell_in if self.fallen else None
        a = np.array(self.actions) if self.actions else np.zeros((2, 12))
        tq = np.array(self.targets) if self.targets else np.zeros((2, 12))
        out["smooth"] = {"action_rate_rms": float(np.sqrt(np.mean(np.diff(a, axis=0)**2))),
                         "target_rate_rms_rad_s": float(np.sqrt(np.mean(np.diff(tq, axis=0)**2)) / POLICY_PERIOD)}
        out["points_proxy"] = points_proxy(out)
        return out


def points_proxy(ep):
    """Our proxy of the objectively judged elements (max 15 = 7 + 3 + 3 + 2); not the official score."""
    pts = 0.0
    s = ep.get("straight", {})
    if s:
        first = s.get("first_exit_at_m")
        if s.get("reached_3m") and first is None:
            pts += 7
        elif first is not None and first > 1.0 or (first is None and not s.get("reached_3m")
                                                    and s.get("max_abs_lateral_m", 1) <= LATERAL_MARGIN):
            pts += 4
    t = ep.get("turn", {})
    if t and t.get("released") and abs(t.get("angle_error_deg", 99)) <= 15 and t.get("drift_m", 9) <= 0.3:
        pts += 3
    a = ep.get("arc", {})
    if a and a.get("reached_start_line") and abs(a.get("r_err_rel", 9)) <= 0.25 and not ep["fallen"]:
        pts += 3
    if not ep["fallen"]:
        pts += 2
    return pts


_RUNNERS = {}


def run_job(job):
    policy_name, spec, cond_name, profile_name, seed = job
    residual, mode, scale = spec
    runner = _RUNNERS.get(residual)
    if runner is None:
        base = next(iter(_RUNNERS.values()), None)
        runner = Runner(residual, plant=base.plant if base else None,
                        collision=base.safety.collision if base else None)
        _RUNNERS[residual] = runner
    domain = CONDITIONS[cond_name]
    if cond_name.startswith("push"):
        domain = replace(domain, pushes=pushes_for(seed))
    if mode:
        domain = replace(domain, heading_mode=mode)
    if scale is not None:
        domain = replace(domain, residual_scale=scale)
    rng = np.random.default_rng(seed)
    runtime_reset(runner, domain, rng)
    t0 = time.time()
    ep = Episode(runner, PROFILES[profile_name], domain, seed).run()
    ep.update({"policy": policy_name, "condition": cond_name, "profile": profile_name,
               "wall_s": round(time.time() - t0, 2), "sim_s": round(runner.plant.data.time, 2)})
    return ep


def _get(ep, path, default=float("nan")):
    cur = ep
    for key in path.split("."):
        if not isinstance(cur, dict) or key not in cur or cur[key] is None:
            return default
        cur = cur[key]
    return cur


SUMMARY_FIELDS = [
    ("falls", lambda eps: sum(e["fallen"] for e in eps)),
    ("pts", lambda eps: np.mean([e["points_proxy"] for e in eps])),
    ("lat_max", lambda eps: np.nanmean([_get(e, "straight.max_abs_lateral_m") for e in eps])),
    ("in_corr", lambda eps: sum(bool(_get(e, "straight.reached_3m", False))
                                and _get(e, "straight.first_exit_at_m", None) is None for e in eps)),
    ("vx_err", lambda eps: np.nanmean([_get(e, "straight.vx_err") for e in eps])),
    ("turn_err", lambda eps: np.nanmean([abs(_get(e, "turn.angle_error_deg")) for e in eps])),
    ("turn_drift", lambda eps: np.nanmean([_get(e, "turn.drift_m") for e in eps])),
    ("turn_t", lambda eps: np.nanmean([_get(e, "turn.time_s") for e in eps])),
    ("arc_ok", lambda eps: sum(bool(_get(e, "arc.reached_start_line", False)) for e in eps)),
    ("R_err%", lambda eps: 100 * np.nanmean([abs(_get(e, "arc.r_err_rel")) for e in eps])),
    ("stance", lambda eps: sum(bool(_get(e, "final_stop.stable", False)) for e in eps)),
    ("rp_rms", lambda eps: np.nanmean([np.hypot(_get(e, "straight.roll_rms_deg"), _get(e, "straight.pitch_rms_deg"))
                                       for e in eps])),
    ("rp_peak", lambda eps: np.nanmean([max(_get(e, f"{ph}.roll_peak_deg", 0), _get(e, f"{ph}.pitch_peak_deg", 0))
                                        for e in eps for ph in ("straight", "turn", "arc")])),
    ("z_std", lambda eps: 100 * np.nanmean([_get(e, "straight.height_std_m") for e in eps])),
    ("act_rate", lambda eps: np.nanmean([_get(e, "smooth.action_rate_rms") for e in eps])),
]


def summarize(episodes):
    groups = {}
    for e in episodes:
        groups.setdefault((e["condition"], e["profile"], e["policy"]), []).append(e)
    rows = []
    for (cond, prof, pol), eps in sorted(groups.items()):
        row = {"condition": cond, "profile": prof, "policy": pol, "n": len(eps)}
        for name, fn in SUMMARY_FIELDS:
            val = fn(eps)
            row[name] = None if isinstance(val, float) and not math.isfinite(val) else float(val)
        rows.append(row)
    return rows


def format_table(rows):
    cols = ["condition", "profile", "policy", "n"] + [n for n, _ in SUMMARY_FIELDS]
    fmt = {"pts": "{:.1f}", "lat_max": "{:.3f}", "vx_err": "{:+.2f}", "turn_err": "{:.1f}", "turn_drift": "{:.2f}",
           "turn_t": "{:.1f}", "R_err%": "{:.0f}", "rp_rms": "{:.1f}", "rp_peak": "{:.1f}", "z_std": "{:.2f}",
           "act_rate": "{:.3f}"}
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        cells = []
        for c in cols:
            v = r.get(c)
            if v is None:
                cells.append("-")
            elif c in fmt:
                cells.append(fmt[c].format(v))
            elif isinstance(v, float):
                cells.append(f"{v:g}")
            else:
                cells.append(str(v))
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policies", nargs="+", default=["wtw=none", "residual_orig=orig"],
                    help="name=path|none|orig")
    ap.add_argument("--suite", choices=list(SUITES), default="quick")
    ap.add_argument("--conditions", nargs="*")
    ap.add_argument("--profiles", nargs="*")
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--first-seed", type=int, default=7100)
    ap.add_argument("--workers", type=int, default=1)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    conds, profs = SUITES[args.suite]
    conds = args.conditions or conds
    profs = args.profiles or profs
    policies = [(s.split("=", 1)[0], parse_spec(s.split("=", 1)[1])) for s in args.policies]
    jobs = [(name, path, c, p, args.first_seed + i) for c in conds for p in profs
            for i in range(args.seeds) for name, path in policies]
    t0 = time.time()
    episodes = []
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with Pool(args.workers, maxtasksperchild=40) as pool:
        for ep in pool.imap_unordered(run_job, jobs, chunksize=1):
            episodes.append(ep)
            print(json.dumps({k: ep[k] for k in ("policy", "condition", "profile", "seed", "fallen", "points_proxy",
                                                  "wall_s", "sim_s")}), flush=True)
    rows = summarize(episodes)
    result = {"created_unix": time.time(), "wall_s": round(time.time() - t0, 1),
              "policies": {k: list(v) for k, v in policies}, "conditions": {c: CONDITIONS[c].to_json() for c in conds},
              "profiles": {p: PROFILES[p] for p in profs}, "seeds": [args.first_seed + i for i in range(args.seeds)],
              "summary": rows, "episodes": sorted(episodes, key=lambda e: (e["condition"], e["profile"], e["seed"],
                                                                           e["policy"]))}
    args.out.write_text(json.dumps(result, indent=1) + "\n")
    table = format_table(rows)
    args.out.with_suffix(".md").write_text(table + "\n")
    print(table)
    print(f"wall {result['wall_s']} s, {len(episodes)} episodes")


if __name__ == "__main__":
    main()
