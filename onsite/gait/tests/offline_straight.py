"""Fast in-process check (no UDP, no SDK): Controller + emulator physics, straight 3 m.

    python3 tests/offline_straight.py --set policy.use_residual=false --set policy.kp=45 --set policy.kd=1.0
Prints final/max lateral and heading. Useful to compare runtime settings quickly.
"""

import argparse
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
    p.add_argument("--set", action="append", default=[])
    p.add_argument("--v", type=float, default=0.4)
    p.add_argument("--wz", type=float, default=0.0)
    p.add_argument("--seconds", type=float, default=10.0)
    p.add_argument("--settle", type=float, default=0.0, help="zero command afterwards (s)")
    args = p.parse_args()
    cfg = load_config(overrides=args.set)
    robot = Robot(dt=cfg["loop"]["period_s"])
    ctrl = Controller(cfg, build_policy(cfg), motion_enabled=True)
    d = robot.data
    t = 0.0

    def tick():
        nonlocal t
        snap = Snapshot(d.qpos[robot.qadr].copy(), d.qvel[robot.vadr].copy(), d.qpos[3:7].copy())
        out = ctrl.update(snap, t)
        robot.command = (np.full(12, 10), out)
        robot.step()
        t += robot.dt
    tick()
    ctrl.handle_message({"mode": "stand_up"}, t)
    while ctrl.state != "STAND":
        tick()
    start = d.qpos[:2].copy()
    yaw0 = quat_to_rpy(d.qpos[3:7])[2]
    lat = []
    for _ in range(int(args.seconds / robot.dt)):
        ctrl.handle_message({"vx": args.v, "wz": args.wz}, t)
        tick()
        dx, dy = d.qpos[0] - start[0], d.qpos[1] - start[1]
        along = math.cos(yaw0) * dx + math.sin(yaw0) * dy
        lat.append(-math.sin(yaw0) * dx + math.cos(yaw0) * dy)
        if args.wz == 0 and along >= 3.0:
            break
    for _ in range(int(args.settle / robot.dt)):
        ctrl.handle_message({"vx": 0.0, "wz": 0.0}, t)
        tick()
    yaw = quat_to_rpy(d.qpos[3:7])[2]
    print(f"{' '.join(args.set)} | along={along:.2f} m in {len(lat) * robot.dt:.1f}s "
          f"lat_final={lat[-1]:+.3f} lat_max={max(map(abs, lat)):.3f} dyaw={math.degrees(yaw - yaw0):+.1f}deg drift={math.hypot(d.qpos[0]-start[0], d.qpos[1]-start[1]):.2f}m "
          f"state={ctrl.state} faults={ctrl.faults}")


if __name__ == "__main__":
    main()
