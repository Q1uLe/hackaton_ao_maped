"""PPO fine-tuning of the T3 residual for the on-site Task 1 command distribution.

Starts from participant/t3/weights/residual.npz (actor), keeps the residual's
84 input features, 84-64-32-12 ELU architecture, tanh-free clip(-1, 1) output
and RESIDUAL_SCALE, so the exported npz is a drop-in for
WalkingPolicy(residual_weights=...).

Commands: straight vx 0.1..0.6, pure turns |w| 0.1..0.6, arcs R 2.5..4.5 m,
mixed (vx, w), starts from stance and stops (zero command = STAND inside the
policy wrapper). Domain randomisation: PD gains, trunk payload + COM shift,
friction, motor strength, joint damping, command latency, sensor noise, pushes.

Wall-time bounded: stops itself at --hours, checkpoints every
checkpoint_interval_s, writes status.json / train.jsonl / checkpoints/*.npz.
Create an empty STOP file in the run directory to stop early.
"""

import argparse
import hashlib
import json
import math
import os
import shutil
import time
from datetime import datetime, timezone
from functools import partial
from pathlib import Path

import gymnasium as gym
import numpy as np
import torch
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor, VecNormalize

from common import (ORIGINAL_RESIDUAL, RESIDUAL_SCALE, Domain, Runner, runtime_reset, yaw_from_quat)
from training.ppo_devices import TimedPPO, actor_layers, initialize_actor, make_model  # participant/t3 (read-only)

HERE = Path(__file__).resolve().parent
COMPONENTS = ("track_lin", "track_yaw", "heading", "tilt", "rp_rate", "vz", "height", "res_mag", "res_rate",
              "act_rate", "torque", "fall")


def sample_domain(rng, cfg):
    dr = cfg["dr"]
    kp = rng.uniform(*dr["kp"])
    kd = float(np.clip(kp / 45.0 + rng.uniform(-0.15, 0.15), dr["kd"][0], dr["kd"][1]))
    payload = rng.uniform(0, dr["payload_kg"]) if rng.random() < dr["payload_prob"] else 0.0
    pos = (rng.uniform(*dr["payload_x"]), rng.uniform(-0.02, 0.02), rng.uniform(*dr["payload_z"]))
    pushes = ()
    if rng.random() < dr["push_prob"]:
        pushes = tuple((rng.uniform(1.0, cfg["episode_seconds"] - 1.0), rng.uniform(0.08, 0.2),
                        *(rng.uniform(*dr["push_force"]) * np.array([math.cos(phi), math.sin(phi)])))
                       for phi in rng.uniform(-math.pi, math.pi, rng.integers(1, 3)))
    return Domain(kp=kp, kd=kd, payload_kg=payload, payload_pos=pos, friction=rng.uniform(*dr["friction"]),
                  motor=rng.uniform(*dr["motor"]), damping=rng.uniform(*dr["damping"]),
                  latency_ms=float(rng.choice(dr["latency_ms"])), q_noise=rng.uniform(0, dr["q_noise"]),
                  dq_noise=rng.uniform(0, dr["dq_noise"]), imu_noise_deg=rng.uniform(0, dr["imu_noise_deg"]),
                  pushes=pushes, heading_mode="track" if rng.random() < dr.get("track_prob", 0.85) else "turns",
                  heading_kp=rng.uniform(*dr.get("heading_kp", [2.0, 2.0])))


def sample_schedule(rng, cfg):
    """List of (duration_s, (vx, vy, wz)). The first segment always moves (a start from stance)."""
    c = cfg["commands"]
    segments, total = [], 0.0
    while total < cfg["episode_seconds"]:
        kind = rng.choice(["straight", "turn", "arc", "mixed", "stop"], p=c["mix"])
        if not segments and kind == "stop":
            continue
        if segments and kind == "stop" and not np.any(segments[-1][1]):
            continue
        sign = 1.0 if rng.random() < 0.5 else -1.0
        if kind == "straight":
            cmd, dur = (rng.uniform(*c["vx"]), 0.0, 0.0), rng.uniform(2.5, 6.0)
        elif kind == "turn":
            cmd, dur = (0.0, 0.0, sign * rng.uniform(*c["wz"])), rng.uniform(2.5, 7.0)
        elif kind == "arc":
            vx = rng.uniform(c["arc_vx"][0], c["arc_vx"][1])
            w = float(np.clip(vx / rng.uniform(*c["arc_radius"]), c["wz"][0], c["wz"][1]))
            cmd, dur = (vx, 0.0, sign * w), rng.uniform(3.0, 7.0)
        elif kind == "mixed":
            cmd, dur = (rng.uniform(*c["vx"]), 0.0, rng.uniform(-c["wz"][1], c["wz"][1])), rng.uniform(2.0, 5.0)
        else:
            cmd, dur = (0.0, 0.0, 0.0), rng.uniform(0.8, 3.5)
        segments.append((dur, np.array(cmd)))
        total += dur
    return segments


class OnsiteEnv(gym.Env):
    """One PPO step = one 50 Hz WALK step of the runtime mirror (common.RuntimeController).

    The command goes through the robot runtime's shaper (slew limit + IMU heading controller);
    STAND phases (start, after a stop) are simulated inside the env without PPO actions.
    """

    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(12,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(84,), dtype=np.float32)
        self.runner = Runner(residual=None)
        self.w = cfg["reward"]

    def tick_clock(self):
        self.seg_t += 0.02
        while self.seg < len(self.schedule) and self.seg_t >= self.schedule[self.seg][0]:
            self.seg_t -= self.schedule[self.seg][0]
            self.seg += 1

    def check_fall(self):
        self.bad = self.bad + 1 if self.runner.plant.pose_limits().any() else 0
        return self.bad >= 8

    def next_walk_obs(self):
        """Run STAND ticks until the policy has to act; None = schedule over or fallen."""
        r, ctrl = self.runner, self.runner.ctrl
        while self.seg < len(self.schedule):
            ctx = ctrl.begin(self.schedule[self.seg][1], r.sensed_state())
            if ctx is not None:
                self.ctx = ctx
                return ctx.features
            r.control_step(ctrl.end(None))
            self.tick_clock()
            self.ema, self.prev_res, self.prev_phys = None, np.zeros(12), None
            if self.check_fall():
                self.fell = True
                return None
        return None

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        rng = self.np_random
        self.domain = sample_domain(rng, self.cfg)
        runtime_reset(self.runner, self.domain, rng, stand_s=rng.uniform(0.3, 1.0))
        self.runner.start_motion_clock()
        self.schedule = sample_schedule(rng, self.cfg)
        self.seg, self.seg_t = 0, 0.0
        self.bad, self.steps, self.fell = 0, 0, False
        self.ema, self.prev_res, self.prev_phys = None, np.zeros(12), None
        self.sums = dict.fromkeys(COMPONENTS, 0.0)
        self.track = {"vx_abs_err": 0.0, "wz_abs_err": 0.0, "n": 0}
        obs = self.next_walk_obs()
        if obs is None:  # fell while standing: resample
            return self.reset()
        return obs, {}

    def step(self, action):
        r, w, ctx = self.runner, self.w, self.ctx
        d = r.plant.data
        a = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        cmd = ctx.operator
        phys = ctx.base_action + self.domain.residual_scale * a
        r.control_step(r.ctrl.end(phys))
        fallen = self.check_fall()
        yaw = yaw_from_quat(d.qpos[3:7])
        c, s = math.cos(yaw), math.sin(yaw)
        v_body = np.array([c * d.qvel[0] + s * d.qvel[1], -s * d.qvel[0] + c * d.qvel[1], d.qvel[5]])
        self.ema = v_body if self.ema is None else self.ema + 0.1 * (v_body - self.ema)
        lin_err = (self.ema[0] - cmd[0])**2 + (self.ema[1] - cmd[1])**2
        g = d.qpos[3:7]
        tilt = 4 * ((g[0] * g[1] + g[2] * g[3])**2 + (g[0] * g[2] - g[1] * g[3])**2)
        heading_err = yaw - r.policy.heading
        phys_rate = 0.0 if self.prev_phys is None else float(np.mean((phys - self.prev_phys)**2))
        comp = {
            "track_lin": w["track_lin"] * math.exp(-lin_err / w["sigma_lin"]**2),
            "track_yaw": w["track_yaw"] * math.exp(-(self.ema[2] - cmd[2])**2 / w["sigma_yaw"]**2),
            "heading": -w["heading"] * (1 - math.cos(heading_err)),
            "tilt": -w["tilt"] * tilt,
            "rp_rate": -w["rp_rate"] * float(d.qvel[3]**2 + d.qvel[4]**2),
            "vz": -w["vz"] * float(d.qvel[2]**2),
            "height": -w["height"] * float(min(0.0, d.qpos[2] - w["min_height"])**2),
            "res_mag": -w["res_mag"] * float(np.mean(a**2)),
            "res_rate": -w["res_rate"] * float(np.mean((a - self.prev_res)**2)),
            "act_rate": -w["act_rate"] * phys_rate,
            "torque": -w["torque"] * float(np.mean(r.plant.last_torque**2)),
            "fall": -w["fall"] * float(fallen),
        }
        reward = float(sum(comp.values()))
        for k, v in comp.items():
            self.sums[k] += v
        self.track["vx_abs_err"] += abs(self.ema[0] - cmd[0])
        self.track["wz_abs_err"] += abs(self.ema[2] - cmd[2])
        self.track["n"] += 1
        self.prev_res, self.prev_phys = a, phys
        self.steps += 1
        self.tick_clock()
        obs = None if fallen else self.next_walk_obs()
        if self.fell and not fallen:
            fallen = True
            reward -= w["fall"]
        truncated = (not fallen) and obs is None
        info = {}
        if fallen or truncated:
            n = max(1, self.track["n"])
            info["ep_stats"] = {**{k: v / max(1, self.steps) for k, v in self.sums.items()},
                                "vx_abs_err": self.track["vx_abs_err"] / n, "wz_abs_err": self.track["wz_abs_err"] / n,
                                "fallen": bool(fallen), "kp": self.domain.kp, "payload_kg": self.domain.payload_kg}
        if obs is None:
            obs = self.ctx.features
        return obs, reward, bool(fallen), bool(truncated), info


# ----- run management -----------------------------------------------------------
def utc(ts=None):
    return datetime.fromtimestamp(ts or time.time(), timezone.utc).isoformat(timespec="seconds")


def write_json(path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, indent=2) + "\n")
    os.replace(tmp, path)


def export_actor(model, path):
    arrays = {}
    for i, layer in enumerate(actor_layers(model)):
        arrays[f"residual_{i}_w"] = layer.weight.detach().cpu().numpy().astype(np.float32)
        arrays[f"residual_{i}_b"] = layer.bias.detach().cpu().numpy().astype(np.float32)
    if not all(np.isfinite(v).all() for v in arrays.values()):
        raise FloatingPointError("nonfinite actor weights")
    tmp = path.with_name(path.name + ".tmp")
    with tmp.open("wb") as f:
        np.savez_compressed(f, **arrays)
    os.replace(tmp, path)


class OnsitePPO(TimedPPO):
    """TimedPPO whose value-function parameters use a higher learning rate (lr_mult per param group)."""

    def _update_learning_rate(self, optimizers):
        super()._update_learning_rate(optimizers)
        for opt in (optimizers if isinstance(optimizers, list) else [optimizers]):
            for group in opt.param_groups:
                group["lr"] *= group.get("lr_mult", 1.0)


def split_optimizer(model, value_lr_mult):
    """Rebuild Adam with two groups: actor (+log_std) at lr, critic at lr * value_lr_mult."""
    pol = model.policy
    critic = [*pol.mlp_extractor.value_net.parameters(), *pol.value_net.parameters()]
    ids = {id(p) for p in critic}
    actor = [p for p in pol.parameters() if id(p) not in ids]
    lr = model.lr_schedule(1)
    pol.optimizer = pol.optimizer_class([{"params": actor, "lr_mult": 1.0},
                                         {"params": critic, "lr_mult": value_lr_mult}], lr=lr,
                                        **pol.optimizer_kwargs)


def actor_parameters(model):
    pol = model.policy
    return [*pol.mlp_extractor.policy_net.parameters(), *pol.action_net.parameters(), pol.log_std]


class Monitor(BaseCallback):
    def __init__(self, out, cfg, deadline):
        super().__init__()
        self.out, self.cfg, self.deadline = out, cfg, deadline
        self.stats = []
        self.last_ckpt = time.time()
        self.t_start = time.time()
        self.last_steps = 0
        self.last_time = time.time()
        self.frozen = False

    def _on_training_start(self):
        if self.model.num_timesteps < self.cfg["value_warmup_steps"]:
            for p in actor_parameters(self.model):
                p.requires_grad_(False)
            self.frozen = True

    def _on_step(self):
        for info in self.locals["infos"]:
            if "ep_stats" in info:
                self.stats.append(info["ep_stats"])
        return time.time() < self.deadline and not (self.out / "STOP").exists()

    def _on_rollout_end(self):
        pass

    def after_update(self, model):
        now = time.time()
        if self.frozen and model.num_timesteps >= self.cfg["value_warmup_steps"]:
            for p in actor_parameters(model):
                p.requires_grad_(True)
            self.frozen = False
        logger = model.logger.name_to_value
        row = {"utc": utc(), "elapsed_s": round(now - self.t_start, 1), "steps": model.num_timesteps,
               "steps_per_s": round((model.num_timesteps - self.last_steps) / max(1e-6, now - self.last_time), 1),
               "rollout_s": round(model.rollout_seconds, 2), "update_s": round(model.update_seconds, 2),
               "actor_frozen": self.frozen, "episodes": len(self.stats)}
        self.last_steps, self.last_time = model.num_timesteps, now
        if self.stats:
            row["falls"] = int(sum(s["fallen"] for s in self.stats))
            for k in (*COMPONENTS, "vx_abs_err", "wz_abs_err"):
                row[k] = float(np.mean([s[k] for s in self.stats]))
            row["step_reward"] = float(sum(row[k] for k in COMPONENTS))
        ep = [e["r"] for e in model.ep_info_buffer] if model.ep_info_buffer else []
        row["ep_reward_mean"] = float(np.mean(ep)) if ep else None
        row["ep_len_mean"] = float(np.mean([e["l"] for e in model.ep_info_buffer])) if ep else None
        for name in ("approx_kl", "clip_fraction", "value_loss", "entropy_loss", "explained_variance", "std"):
            v = logger.get(f"train/{name}")
            row[name] = float(v) if v is not None and math.isfinite(float(v)) else None
        self.stats.clear()
        with (self.out / "train.jsonl").open("a") as f:
            f.write(json.dumps(row) + "\n")
        if now - self.last_ckpt >= self.cfg["checkpoint_interval_s"]:
            self.checkpoint(model)
        write_json(self.out / "status.json", {"state": "training", "updated_utc": utc(), "steps": model.num_timesteps,
                                              "deadline_utc": utc(self.deadline),
                                              "seconds_remaining": round(self.deadline - now), "last": row})

    def checkpoint(self, model):
        ck = self.out / "checkpoints"
        ck.mkdir(exist_ok=True)
        name = f"residual_{model.num_timesteps:09d}.npz"
        export_actor(model, ck / name)
        shutil.copyfile(ck / name, self.out / "latest.npz")
        tmp = self.out / "latest_ppo.tmp.zip"
        model.save(tmp)
        os.replace(tmp, self.out / "latest_ppo.zip")
        model.get_vec_normalize_env().save(str(self.out / "vecnormalize.pkl"))
        self.last_ckpt = time.time()
        with (self.out / "events.jsonl").open("a") as f:
            f.write(json.dumps({"utc": utc(), "event": "checkpoint", "steps": model.num_timesteps, "file": name}) + "\n")


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--config", type=Path, default=HERE / "configs" / "onsite_finetune.json")
    ap.add_argument("--initial", type=Path, default=ORIGINAL_RESIDUAL)
    ap.add_argument("--hours", type=float, default=2.85)
    ap.add_argument("--resume", action="store_true", help="continue from latest_ppo.zip, keep the deadline")
    ap.add_argument("--benchmark", type=int, default=0, help="only time N PPO iterations and exit")
    ap.add_argument("--init-ppo", type=Path, help="initialise actor AND critic from a PPO zip (e.g. a previous run)")
    args = ap.parse_args()
    torch.set_num_threads(1)
    out = args.out
    if args.resume:
        run = json.loads((out / "run.json").read_text())
        cfg = json.loads((out / "config.json").read_text())
    else:
        out.mkdir(parents=True, exist_ok=args.benchmark > 0)
        cfg = json.loads(args.config.read_text())
        start = time.time()
        run = {"start_utc": utc(start), "start_unix": start, "deadline_unix": start + args.hours * 3600,
               "deadline_utc": utc(start + args.hours * 3600), "hours": args.hours,
               "initial": str(args.initial), "initial_sha256": sha256(args.initial),
               "residual_scale": RESIDUAL_SCALE, "torch": torch.__version__}
        write_json(out / "config.json", cfg)
        write_json(out / "run.json", run)
        shutil.copyfile(args.initial, out / "initial.npz")
    deadline = run["deadline_unix"]
    env = VecMonitor(SubprocVecEnv([partial(OnsiteEnv, cfg) for _ in range(cfg["workers"])], start_method="spawn"))
    # Reward normalisation only (observations stay raw: the exported actor must see the deployed features).
    env = VecNormalize(env, norm_obs=False, norm_reward=True, gamma=cfg["gamma"], clip_reward=20.0)
    if args.resume and (out / "vecnormalize.pkl").exists():
        env = VecNormalize.load(out / "vecnormalize.pkl", env.venv)
    try:
        model = make_model(env, cfg, "cpu")
        model.__class__ = OnsitePPO
        initialize_actor(model, args.initial)
        split_optimizer(model, cfg.get("value_lr_mult", 10.0))
        if args.init_ppo and not args.resume:
            model.set_parameters(str(args.init_ppo), device="cpu")
            export_actor(model, out / "initial.npz")
            model.num_timesteps = 0
        if args.resume and (out / "latest_ppo.zip").exists():
            model.set_parameters(str(out / "latest_ppo.zip"), device="cpu")
            model.num_timesteps = json.loads((out / "status.json").read_text()).get("steps", 0)
        monitor = Monitor(out, cfg, deadline if not args.benchmark else time.time() + 3600)
        model.after_update = monitor.after_update
        steps = (args.benchmark * cfg["rollout_steps"] * cfg["workers"]) if args.benchmark else 2_000_000_000
        print(json.dumps({"event": "start", **run}), flush=True)
        model.learn(steps, callback=monitor, reset_num_timesteps=False)
        if not args.benchmark:
            monitor.checkpoint(model)
            export_actor(model, out / "final.npz")
        write_json(out / "status.json", {"state": "complete" if not args.benchmark else "benchmark_done",
                                         "updated_utc": utc(), "steps": model.num_timesteps})
    except BaseException as e:
        write_json(out / "status.json", {"state": "failed", "updated_utc": utc(), "error": f"{type(e).__name__}: {e}"})
        raise
    finally:
        env.close()


if __name__ == "__main__":
    main()
