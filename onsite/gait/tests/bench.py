"""Per-tick cost of the runtime pieces (no network): SDK decode + send path, controller, policy.

    python3 tests/bench.py
"""
import sys
import time
from pathlib import Path

import numpy as np

GAIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(GAIT))
sys.path.insert(0, str(GAIT / "sim"))
from frames import encode_low_state  # noqa: E402
from go1_gait.config import load_config  # noqa: E402
from go1_gait.controller import Controller, Snapshot, WALK  # noqa: E402
from go1_gait.run import build_policy  # noqa: E402


def timeit(fn, n):
    fn()
    t0 = time.perf_counter()
    for _ in range(n):
        fn()
    return (time.perf_counter() - t0) / n * 1e6


def main():
    import robot_interface
    from ucl.complex import motorCmd
    from ucl.unitree_safety import Go1Safety, decode_low_state
    cfg = load_config()
    q = np.array(cfg["pose"]["stand"])
    packet = encode_low_state(tick=1, quat=[1, 0, 0, 0], gyro=[0, 0, 0], acc=[0, 0, 9.8], rpy=[0, 0, 0],
                              q=q, dq=np.zeros(12), tau=np.zeros(12), foot_force=[0] * 4)
    res = {}
    res["sdk_decode_low_state_us"] = timeit(lambda: decode_low_state(packet), 2000)
    state = decode_low_state(packet)
    res["snapshot_us"] = timeit(lambda: Snapshot.from_low_state(state), 2000)
    guard = Go1Safety(peer=("127.0.0.1", 1), state_timeout=1.0, command_timeout=1.0, power_factor=9)
    cmds = [motorCmd(mode=10, q=float(x), Kp=20.0, Kd=0.5) for x in q]
    tick = [1]

    def build():
        tick[0] += 1
        pkt = encode_low_state(tick=tick[0], quat=[1, 0, 0, 0], gyro=[0, 0, 0], acc=[0, 0, 9.8],
                               rpy=[0, 0, 0], q=q, dq=np.zeros(12), tau=np.zeros(12), foot_force=[0] * 4)
        t0 = time.perf_counter()
        guard.build(pkt, sender=("127.0.0.1", 1), received_at=time.monotonic(), commands=cmds,
                    command_at=time.monotonic())
        return time.perf_counter() - t0
    build()
    res["sdk_send_safe_build_us"] = float(np.mean([build() for _ in range(2000)]) * 1e6)
    for residual in (False, True):
        cfg = load_config(overrides=[f"policy.use_residual={'true' if residual else 'false'}"])
        policy = build_policy(cfg)
        snap = Snapshot(q, np.zeros(12), [1, 0, 0, 0])
        res[f"policy_step_us_residual_{residual}"] = timeit(
            lambda: policy.step(snap.q, snap.dq, snap.quat, np.array([0.4, 0, 0])), 500)
    ctrl = Controller(cfg, policy, motion_enabled=True)
    ctrl.update(snap, 0.0)
    ctrl._enter(WALK)
    ctrl.command_target = np.array([0.4, 0, 0])
    ctrl.last_command_at = 1e12
    k = [0]

    def ctrl_tick():
        k[0] += 1
        ctrl.walk_ticks = 1      # never the policy tick
        ctrl.update(snap, 0.0)
    res["controller_tick_no_policy_us"] = timeit(ctrl_tick, 5000)
    for key, value in res.items():
        print(f"{key:40s} {value:9.1f}")


if __name__ == "__main__":
    main()
