"""Fine-tune the Go1 residual for straight motion, in-place turns, and 3–4 m arcs."""

import argparse
import json
import math
import time
from functools import partial
from pathlib import Path

import numpy as np
import torch
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

from go1_t3.control import POLICY_PERIOD, ROOT, rotation_gravity
from go1_t3.onsite_policy import trim_turn
from go1_t3.policy import BASE_WEIGHTS, RESIDUAL_SCALE, RESIDUAL_WEIGHTS, yaw_from_quat
from go1_t3.safety import SafetyBlock
from tools.onsite_conditions import Conditions, Perturbation
from tools.onsite_course import ARC_MPS, ARC_RAD_S, TURN_RAD_S, evaluate, read_sdk_limits
from training.long_run import copy_atomic, export_actor, save_ppo, set_sleep_prevention, sha256, write_json
from training.ppo_devices import initialize_actor, make_model
from training.train import WalkingEnv


VALIDATION_SEEDS = (614301, 614302)
HOLDOUT_SEEDS = tuple(range(614800, 614808))


class OnsiteEnv(WalkingEnv):
    def __init__(self, config):
        super().__init__(config)
        self.domain = Perturbation(self.plant) if config.get("train_stress") else None
        self.motion_start = 0.0
        if config.get("joint_limits") is not None:
            limits = tuple(np.asarray(values) for values in config["joint_limits"])
            self.safety = SafetyBlock(self.safety.collision, joint_limits=limits)

    def configure_plant(self, rng):
        if self.domain is None:
            super().configure_plant(rng)
            return
        strength = (self.config["train_stress"] * rng.uniform(self.config.get("stress_floor", 0.35), 1.15)
                    if rng.random() < 0.78 else 0.0)
        conditions = Conditions.sample(rng, strength) if strength else Conditions()
        self.model.dof_damping[:] = self.damping * conditions.damping
        self.model.geom_friction[:, 0] = self.friction[:, 0] * conditions.friction
        self.domain.prepare(self.plant, conditions)

    def reset(self, **kwargs):
        obs, info = super().reset(**kwargs)
        self.filtered = np.zeros(3)
        self.motion_start = self.plant.data.time
        return obs, info

    def apply_command(self, command):
        if self.domain is not None:
            self.domain.push(self.plant, self.plant.data.time - self.motion_start, self.forward)
            command = self.domain.target(command)
        super().apply_command(command)

    def sample_command(self, rng):
        choice = rng.random()
        straight_fraction = self.config.get("straight_fraction", 0.25)
        if choice < straight_fraction:
            return np.array([0.6 if rng.random() < 0.65 else rng.uniform(0.1, 0.6), 0.0, 0.0])
        sign = rng.choice((-1, 1))
        if choice < straight_fraction + self.config.get("turn_fraction", 0.43):
            rate_probability = 0.85 if self.config["turn_trim"] else 0.6
            omega = TURN_RAD_S if rng.random() < rate_probability else rng.uniform(0.1, 0.6)
            return np.array([0.0, 0.0, sign * omega])
        if rng.random() < 0.6:
            return np.array([ARC_MPS, 0.0, sign * ARC_RAD_S])
        radius = rng.uniform(3.0, 4.0)
        speed = rng.uniform(0.1 * radius, 0.6)
        return np.array([speed, 0.0, sign * speed / radius])

    def policy_command(self):
        return trim_turn(self.command) if self.config["turn_trim"] else self.command

    def step(self, action):
        d = self.plant.data
        start_xy = d.qpos[:2].copy()
        yaw_before = yaw_from_quat(d.qpos[3:7])
        reference_yaw = self.policy.heading
        self.apply_command(self.policy.command_from_action(self.base_action + RESIDUAL_SCALE * action))
        yaw = yaw_from_quat(d.qpos[3:7])
        delta = math.remainder(yaw - yaw_before, math.tau)
        c, s = math.cos(yaw_before + delta / 2), math.sin(yaw_before + delta / 2)
        dx, dy = (d.qpos[:2] - start_xy) / POLICY_PERIOD
        twist = np.array([c * dx + s * dy, -s * dx + c * dy, delta / POLICY_PERIOD])
        target = self.command
        self.filtered += 0.11 * (twist - self.filtered)
        vx, vy, wz = self.filtered - target
        ix, iy = (d.qpos[:2] - self.start) @ np.column_stack((self.forward, self.lateral))
        if target[2] == 0:
            path_error = abs(iy)
        else:
            radius = target[0] / target[2]
            path_error = abs(math.hypot(ix, iy - radius) - abs(radius))
        tilt = rotation_gravity(d.qpos[3:7])[:2]
        self.bad_steps = self.bad_steps + 1 if self.plant.pose_limits().any() else 0
        terminated = self.bad_steps >= 8
        self.steps += 1
        truncated = self.steps * POLICY_PERIOD >= self.config["episode_seconds"]
        reward = (
            2.3 * math.exp(-(vx / 0.25) ** 2 - (vy / 0.16) ** 2)
            + 1.8 * math.exp(-(wz / 0.23) ** 2)
            - 0.9 * (1 - math.cos(yaw - reference_yaw))
            - 1.25 * min(path_error, 1.0) ** 2
            - 1.1 * float(tilt @ tilt) - 5.0 * (d.qpos[2] - 0.27) ** 2
            - 0.035 * np.mean(action ** 2) - 0.08 * np.mean((action - self.previous) ** 2)
            - 0.00004 * np.mean(self.plant.last_torque ** 2) - 8.0 * terminated
        )
        if self.domain is not None:
            # Keep the trunk centered during turns, follow the arc, and penalize tilt and effort.
            reward += (
                0.8 * math.exp(-(vy / 0.10) ** 2)
                + 0.55 * math.exp(-(vx / 0.16) ** 2)
                + 0.45 * math.exp(-(wz / 0.18) ** 2)
                - 3.2 * min(path_error, 1.2) ** 2
                - 2.4 * float(tilt @ tilt) - 0.00015 * np.mean(self.plant.last_torque ** 2)
            )
        if target[2] == 0 and self.config.get("straight_heading_weight", 0):
            heading_error = math.remainder(yaw - reference_yaw, math.tau)
            weight = self.config["straight_heading_weight"]
            reward += weight * (math.exp(-(heading_error / 0.14) ** 2) - 2.0 * heading_error**2
                                - min(1.0, (iy / 0.35) ** 2))
        if target[2] == 0 and self.config.get("straight_corridor_weight", 0):
            excursion = min(abs(iy) / 0.22, 1.3)
            weight = self.config["straight_corridor_weight"]
            reward += weight * (math.exp(-(iy / 0.13) ** 2) - excursion**4)
        if target[0] == 0 and self.config.get("turn_center_weight", 0):
            reward -= self.config["turn_center_weight"] * min(path_error / 0.25, 2.0) ** 2
        self.previous = action.copy()
        info = {"fallen": terminated, "path_error_m": path_error}
        return self.observe(), float(reward), terminated, truncated, info


def selection_score(metrics):
    turn_drift = metrics["mean_turn_drift_m"]
    turn_error = metrics["mean_turn_error_deg"]
    radial_error = metrics["mean_radial_error_m"]
    loss = ((turn_drift if turn_drift is not None else 5.0)
            + (turn_error if turn_error is not None else 360.0) / 180
            + (radial_error if radial_error is not None else 5.0))
    return (metrics["straight_successes"], -metrics["falls"], metrics["full_successes"],
            metrics["turn_successes"] + metrics["arc_successes"], metrics["arc_line_crossings"], -loss)


def paired_score(reports):
    nominal, stressed = (reports[key] for key in ("nominal", "stress"))
    def loss(m):
        value_or = lambda key, fallback: fallback if m[key] is None else m[key]
        return (3.0 * value_or("mean_turn_drift_m", 3.0)
                + 2.0 * value_or("mean_radial_error_m", 3.0)
                + m["mean_straight_extent_m"] + 0.04 * value_or("mean_turn_time_s", 20.0)
                + 0.11 * m["mean_straight_time_s"] + 0.025 * m["mean_max_tilt_deg"])
    return (nominal["full_successes"], -nominal["falls"] - stressed["falls"], stressed["full_successes"],
            nominal["straight_successes"] + stressed["straight_successes"],
            -(0.4 * loss(nominal) + 0.6 * loss(stressed)))


class Monitor(BaseCallback):
    def __init__(self, out, validation_steps, deadline, turn_trim, config):
        super().__init__()
        self.out = out
        self.validation_steps = validation_steps
        self.next_validation = validation_steps
        self.deadline = deadline
        self.turn_trim = turn_trim
        self.config = config
        self.regressions = 0
        self.stale_checks = 0
        self.lr = config["learning_rate"]
        self.episodes = []
        self.best_steps = 0
        self.last_checked = 0
        self.trained_steps = 0

    def measure(self, weights, *, holdout=False):
        if not self.config.get("train_stress"):
            seeds = HOLDOUT_SEEDS if holdout else VALIDATION_SEEDS
            return evaluate(weights, seeds, perturbed=holdout, turn_trim=self.turn_trim)
        options = {"turn_trim": self.turn_trim, "mixed_directions": True,
                   "joint_limits": tuple(np.asarray(values) for values in self.config["joint_limits"])}
        first = 715000 if holdout else 714000
        nominal_count = 12 if holdout else self.config.get("validation_nominal_cases", 4)
        stress_count = 20 if holdout else self.config.get("validation_stress_cases", 4)
        return {
            "nominal": evaluate(weights, range(first, first + nominal_count), **options),
            "stress": evaluate(weights, range(first + 100, first + 100 + stress_count),
                               stress=self.config["validation_stress"], **options),
        }

    def score(self, metrics):
        return paired_score(metrics) if self.config.get("train_stress") else selection_score(metrics)

    def log(self, row):
        line = json.dumps(row, allow_nan=False)
        with (self.out / "progress.jsonl").open("a", encoding="utf-8") as file:
            file.write(line + "\n")
        if row["event"] != "update":
            print(line, flush=True)

    def validate(self, model):
        steps = self.trained_steps
        path = self.out / f"residual_{steps:08d}.npz"
        export_actor(model, path)
        metrics = self.measure(path)
        result = self.score(metrics)
        improved = result > self.best_score
        if improved:
            self.best_score, self.best_steps = result, steps
            copy_atomic(path, self.out / "best.npz")
            write_json(self.out / "best-validation.json", metrics)
            if self.config.get("train_stress"):
                save_ppo(model, self.out / "best.zip")
        if self.config.get("train_stress"):
            self.regressions = self.regressions + 1 if result[:2] < self.best_score[:2] else 0
            self.stale_checks = 0 if improved else self.stale_checks + 1
            patience = self.config.get("stale_checks_before_rollback")
            if self.regressions >= 3 or (patience and self.stale_checks >= patience):
                model.set_parameters(self.out / "best.zip", device=model.device)
                self.lr = max(self.config["min_learning_rate"], self.lr * 0.72)
                model.learning_rate = self.lr
                model._setup_lr_schedule()
                self.log({"event": "rollback", "steps": steps, "best_steps": self.best_steps, "lr": self.lr})
                self.regressions = 0
                self.stale_checks = 0
        self.last_checked = steps
        write_json(self.out / f"validation_{steps:08d}.json", metrics)
        row = {"event": "validation", "steps": steps, "score": result, "best_steps": self.best_steps}
        if self.config.get("train_stress"):
            row["stress_episodes"] = metrics["stress"]["episodes"]
        self.log(row)

    def record_update(self, model):
        steps = model.num_timesteps
        self.trained_steps = steps
        values = model.logger.name_to_value
        self.log({"event": "update", "steps": steps,
                  "rollout_s": model.rollout_seconds, "update_s": model.update_seconds,
                  "episodes": len(self.episodes), "falls": sum(x["fallen"] for x in self.episodes),
                  "reward": float(np.mean([x["r"] for x in self.episodes])) if self.episodes else None,
                  "path_error_m": float(np.mean([x["path_error_m"] for x in self.episodes])) if self.episodes else None,
                  "approx_kl": float(values["train/approx_kl"]) if "train/approx_kl" in values else None,
                  "lr": self.lr})
        self.episodes.clear()
        if steps >= self.next_validation:
            save_ppo(model, self.out / "latest.zip")
            self.validate(model)
            self.next_validation = steps + self.validation_steps

    def _on_step(self):
        self.episodes.extend(info["episode"] for info in self.locals["infos"] if "episode" in info)
        return time.monotonic() < self.deadline and not (self.out / "STOP").exists()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--initial", type=Path, default=RESIDUAL_WEIGHTS)
    parser.add_argument("--config", type=Path, default=ROOT / "training" / "long_config.json")
    parser.add_argument("--steps", type=int, default=1200000)
    parser.add_argument("--validation-steps", type=int, default=100000)
    parser.add_argument("--minutes", type=float, default=50.0)
    parser.add_argument("--mode", choices=("cpu", "hybrid"), default="hybrid")
    parser.add_argument("--learning-rate", type=float, default=0.0002)
    parser.add_argument("--turn-trim", action="store_true")
    parser.add_argument("--seed", type=int, default=614300)
    parser.add_argument("--sdk-limits", type=Path)
    args = parser.parse_args()
    if min(args.steps, args.validation_steps, args.minutes, args.learning_rate) <= 0:
        parser.error("steps, validation steps, minutes, and learning rate must be positive")
    torch.set_num_threads(1)
    if args.mode == "hybrid" and not torch.cuda.is_available():
        parser.error("hybrid mode requires CUDA")
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    config = json.loads(args.config.read_text(encoding="utf-8"))
    config.update(learning_rate=args.learning_rate, seed=args.seed, turn_trim=args.turn_trim)
    if not config.get("train_stress"):
        config["initial_log_std"] = -1.42
    elif args.sdk_limits is None:
        parser.error("--sdk-limits is required for this training configuration")
    if args.sdk_limits:
        config["joint_limits"] = [values.tolist() for values in read_sdk_limits(args.sdk_limits)]
    write_json(out / "config.json", config)
    write_json(out / "run.json", {"steps": args.steps, "validation_steps": args.validation_steps,
                                 "minutes": args.minutes, "mode": args.mode, "torch": torch.__version__,
                                 "turn_trim": args.turn_trim, "gpu": torch.cuda.get_device_name() if torch.cuda.is_available() else None,
                                 "base_sha256": sha256(BASE_WEIGHTS), "initial_sha256": sha256(args.initial)})
    copy_atomic(args.initial, out / "baseline.npz")
    copy_atomic(args.initial, out / "best.npz")
    started = time.monotonic()
    monitor = Monitor(out, args.validation_steps, started + args.minutes * 60, args.turn_trim, config)
    baseline = monitor.measure(out / "baseline.npz")
    monitor.best_score = monitor.score(baseline)
    write_json(out / "baseline-validation.json", baseline)
    monitor.log({"event": "baseline", "score": monitor.best_score})

    blocked_sleep = set_sleep_prevention(True)
    env = None
    try:
        env = VecMonitor(SubprocVecEnv([partial(OnsiteEnv, config) for _ in range(config["workers"])],
                                      start_method="spawn"), info_keywords=("fallen", "path_error_m"))
        model = make_model(env, config, args.mode)
        initialize_actor(model, out / "baseline.npz")
        if config.get("train_stress"):
            save_ppo(model, out / "best.zip")
        model.after_update = monitor.record_update
        model.learn(args.steps, callback=monitor)
        save_ppo(model, out / "latest.zip")
        if monitor.trained_steps > monitor.last_checked:
            monitor.validate(model)
    finally:
        if env is not None:
            env.close()
        if blocked_sleep:
            set_sleep_prevention(False)
    baseline = monitor.measure(out / "baseline.npz", holdout=True)
    candidate = monitor.measure(out / "best.npz", holdout=True)
    write_json(out / "final.json", {"steps": model.num_timesteps, "trained_steps": monitor.trained_steps,
                                   "best_steps": monitor.best_steps,
                                   "turn_trim": args.turn_trim,
                                   "elapsed_s": time.monotonic() - started,
                                   "baseline": baseline, "candidate": candidate,
                                   "candidate_sha256": sha256(out / "best.npz")})
    monitor.log({"event": "finished", "steps": model.num_timesteps, "best_steps": monitor.best_steps,
                 "baseline": monitor.score(baseline), "candidate": monitor.score(candidate)})


if __name__ == "__main__":
    main()
