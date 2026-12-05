"""Runtime configuration: defaults, JSON file overlay and `--set key.sub=value` overrides.

JSON (not YAML) so that the runtime needs nothing beyond numpy and the FreeDog wheel.
"""

import copy
import json
from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parent

DEFAULTS = {
    # Low-level UDP session (Go1Client arguments). peer = robot MCU.
    "sdk": {
        "local": ["0.0.0.0", 8090],
        "peer": ["192.168.123.10", 8007],
        "state_timeout": 0.02,
        "command_timeout": 0.02,
        "power_factor": 9,
        # Send one mode=0 startup packet if no LowState arrives at start (SDK request_telemetry).
        "request_telemetry_on_start": True,
        "startup_wait_s": 3.0,
        # If the MCU only answers our commands, one lost datagram stalls the exchange. After
        # resync_after_s without a new frame we send one more startup packet (zero gains,
        # i.e. no energy is added). Set to 0 to disable.
        "resync_after_s": 0.01,
        "resync_min_interval_s": 0.02,
    },
    "loop": {
        "period_s": 0.002,
        "policy_decimation": 10,
        # Busy-wait the last part of each period for a steadier 500 Hz (costs CPU).
        "spin_s": 0.0002,
    },
    "policy": {
        "base_weights": "weights/walk_these_ways.npz",
        "residual_weights": "weights/residual.npz",
        "use_residual": True,
        # 0 = pretrained WTW only (the residual stays loaded and can be enabled in STAND
        # with {"params": {"residual_scale": 0.35}}); 0.35 = the team's trained setting.
        "residual_scale": 0.0,
        # On-site variant (see config/policy_onsite.json): residual used while turning in
        # place (null = main residual) and the turn trim table (null = off):
        # {"rate": 0.55, "tolerance": 0.01, "negative": [vx, vy], "positive": [vx, vy]}.
        "turn_residual_weights": None,
        "turn_trim": None,
        "gait_frequency": 3.0,
        "kp": 20.0,
        "kd": 0.5,
    },
    "command": {
        "vx": [-0.3, 0.6],
        "vy": [-0.2, 0.2],
        "wz": [-0.6, 0.6],
        "deadband": 0.02,
        "accel": [0.5, 0.5, 1.0],     # slew limit, (m/s^2, m/s^2, rad/s^2)
        "timeout_s": 0.5,             # no command message for this long -> zero velocity
        "auto_stand_after_s": 1.0,    # zero shaped command this long in WALK -> STAND (0 = never)
        "heading_settle_wz": 0.06,    # ... and heading correction below this (rad/s, track mode)
        "auto_stand_max_s": 4.0,      # ... or zero command this long anyway
        "auto_walk": True,            # non-zero command in STAND starts WALK
        # Heading control from the IMU yaw: "auto" (= "turns" with residual, "track" without),
        # "track" (reference integrates the operator wz), "turns" (track only after a wz
        # command in this WALK), "hold" (only while wz == 0 and moving), "off". See shaping.py.
        "heading_mode": "auto",
        "heading_kp": 2.0,            # rad/s per rad of heading error
        "heading_max_wz": 0.6,        # |correction| limit, rad/s
        "heading_max_error": 1.0,     # rad, anti wind-up
        "policy_wz_max": 1.2,         # |wz| passed to the policy
        "turn_vx_bias": 0.0,          # vx added while turning in place (drift compensation)
    },
    "pose": {
        # Wire order FR, FL, RR, RL. Stand = policy nominal pose (no jump into WALK).
        "stand": [-0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 1.0, -1.5, 0.1, 1.0, -1.5],
        "sit": [-0.1, 1.15, -2.65, 0.1, 1.15, -2.65, -0.1, 1.15, -2.65, 0.1, 1.15, -2.65],
        "stand_kp": 40.0,
        "stand_kd": 1.0,
        "stand_up_kp_start": 10.0,
        "stand_up_s": 2.5,
        "stand_settle_s": 0.5,
        "walk_blend_s": 0.3,
        "stop_blend_s": 0.5,
        "sit_down_s": 2.0,
        "sit_release_s": 1.0,
        "damping_kd": 1.0,       # PASSIVE (with --enable-motion) and ESTOP: kp=0, kd=this
        "max_upright_tilt": 0.35,  # refuse STAND_UP if |roll| or |pitch| is above (rad)
    },
    "limits": {
        "joint_margin": 0.02,          # rad inside the MJCF joint range
        "max_target_rate": 8.73,       # rad/s per joint (= 5 deg / 10 ms of the team's SafetyBlock)
        "max_tilt": 0.6,               # rad |roll| or |pitch| -> ESTOP
        "tilt_hold_s": 0.1,
        "max_joint_velocity": 35.0,    # rad/s, implausible above -> ESTOP
        "telemetry_timeout_s": 0.1,    # no new LowState while active -> ESTOP
        "max_consecutive_rejects": 25,
    },
    "io": {
        "command_bind": ["127.0.0.1", 9870],
        "telemetry_targets": [["127.0.0.1", 9871]],
        "telemetry_every": 10,          # control ticks (10 -> 50 Hz)
        "subscriber_ttl_s": 2.0,        # command senders also get telemetry for this long
    },
}


def _merge(base, extra):
    for key, value in extra.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = value
    return base


def _parse_value(text):
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        return text


def load_config(paths=None, overrides=()):
    """paths: None, one path or a list of JSON overlays applied in order."""
    config = copy.deepcopy(DEFAULTS)
    if isinstance(paths, (str, Path)):
        paths = [paths]
    for path in paths or ():
        _merge(config, json.loads(Path(path).read_text(encoding="utf-8")))
    for item in overrides:
        key, _, value = item.partition("=")
        node = config
        parts = key.split(".")
        for part in parts[:-1]:
            node = node.setdefault(part, {})
        node[parts[-1]] = _parse_value(value)
    return config


def resolve_path(value):
    """Weights paths are relative to the package directory unless absolute."""
    if value in (None, "", False):
        return None
    path = Path(value)
    return path if path.is_absolute() else PACKAGE_DIR / path
