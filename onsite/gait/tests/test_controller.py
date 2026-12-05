"""State machine, monitors, shaping and policy port (no network, no MuJoCo)."""

import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from go1_gait.config import load_config  # noqa: E402
from go1_gait.controller import (ESTOP, PASSIVE, SIT_DOWN, STAND, STAND_UP, WALK,  # noqa: E402
                                 Controller, Snapshot)
from go1_gait.conventions import rotation_gravity  # noqa: E402
from go1_gait.run import build_policy  # noqa: E402
from go1_gait.shaping import CommandShaper  # noqa: E402

LYING = np.tile([0.0, 1.15, -2.7], 4)
UPRIGHT = np.array([1.0, 0.0, 0.0, 0.0])


def tilted(roll):
    return np.array([math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0])


class Harness:
    def __init__(self, motion=True, **overrides):
        self.cfg = load_config(overrides=[f"{k}={v}" for k, v in overrides.items()])
        self.policy = build_policy(self.cfg)
        self.ctrl = Controller(self.cfg, self.policy, motion_enabled=motion)
        self.q = LYING.copy()
        self.now = 0.0
        self.step()       # first LowState

    def step(self, n=1, quat=UPRIGHT, dq=None):
        out = None
        for _ in range(n):
            self.now += 0.002
            out = self.ctrl.update(Snapshot(self.q, np.zeros(12) if dq is None else dq, quat), self.now)
            if out is not None and out[0, 3] > 0:
                self.q = out[:, 0].copy()      # ideal position tracking
        return out

    def seconds(self, s, **kw):
        return self.step(int(round(s / 0.002)), **kw)

    def msg(self, **m):
        return self.ctrl.handle_message(m, self.now)


class ControllerTests(unittest.TestCase):
    def test_no_motion_without_flag(self):
        h = Harness(motion=False)
        self.assertIsNone(h.step())
        self.assertIsNotNone(h.msg(mode="stand_up"))
        self.assertEqual(h.ctrl.state, PASSIVE)
        self.assertIsNone(h.step())

    def test_full_cycle_is_smooth(self):
        h = Harness()
        out = h.step()
        self.assertEqual(out[0, 3], 0.0)                 # PASSIVE = damping only
        self.assertIsNone(h.msg(mode="stand_up"))
        self.assertEqual(h.ctrl.state, STAND_UP)
        prev = h.q.copy()
        max_step = 0.0
        for _ in range(1600):
            out = h.step()
            max_step = max(max_step, float(np.max(np.abs(out[:, 0] - prev))))
            prev = out[:, 0].copy()
        self.assertEqual(h.ctrl.state, STAND)
        np.testing.assert_allclose(out[:, 0], h.cfg["pose"]["stand"], atol=1e-6)
        # walk: velocity command starts WALK automatically
        h.msg(vx=0.4, wz=0.0)
        h.step()
        self.assertEqual(h.ctrl.state, WALK)
        for _ in range(1000):
            h.msg(vx=0.4, wz=0.0) if h.ctrl.tick % 25 == 0 else None
            out = h.step()
            max_step = max(max_step, float(np.max(np.abs(out[:, 0] - prev))))
            prev = out[:, 0].copy()
        self.assertEqual(h.ctrl.state, WALK)
        self.assertAlmostEqual(h.ctrl.gains[0], h.cfg["policy"]["kp"])
        # stop: zero command -> ramp down -> auto stand
        for _ in range(3000):
            h.msg(vx=0.0, wz=0.0) if h.ctrl.tick % 25 == 0 else None
            out = h.step()
            max_step = max(max_step, float(np.max(np.abs(out[:, 0] - prev))))
            prev = out[:, 0].copy()
        self.assertEqual(h.ctrl.state, STAND)
        self.assertLessEqual(max_step, h.cfg["limits"]["max_target_rate"] * 0.002 + 1e-9)
        # sit
        self.assertIsNone(h.msg(mode="sit"))
        h.seconds(1.0)
        self.assertEqual(h.ctrl.state, SIT_DOWN)
        h.seconds(3.0)
        self.assertEqual(h.ctrl.state, PASSIVE)

    def test_turn_in_place_runs_policy(self):
        h = Harness()
        h.msg(mode="stand_up")
        h.seconds(3.2)
        self.assertEqual(h.ctrl.state, STAND)
        h.msg(vx=0.0, wz=0.5)
        h.step()
        self.assertEqual(h.ctrl.state, WALK)
        runs = h.ctrl.policy_runs
        h.seconds(1.0)
        self.assertGreaterEqual(h.ctrl.policy_runs - runs, 49)

    def test_command_timeout_returns_to_stand(self):
        h = Harness()
        h.msg(mode="stand_up")
        h.seconds(3.2)
        h.msg(vx=0.4)
        h.seconds(1.0)
        self.assertEqual(h.ctrl.state, WALK)
        h.seconds(0.6)                      # operator silent > 0.5 s
        self.assertTrue(h.ctrl.command_timed_out)
        self.assertEqual(list(h.ctrl.command_target), [0.0, 0.0, 0.0])
        h.seconds(3.0)
        self.assertEqual(h.ctrl.state, STAND)
        self.assertEqual(h.ctrl.faults, [])

    def test_tilt_and_velocity_estop_latched(self):
        h = Harness()
        h.msg(mode="stand_up")
        h.seconds(0.5)
        h.step(100, quat=tilted(0.8))
        self.assertEqual(h.ctrl.state, ESTOP)
        self.assertIn("tilt", h.ctrl.faults)
        out = h.step()
        self.assertEqual(out[0, 3], 0.0)
        self.assertGreater(out[0, 4], 0.0)
        self.assertIsNotNone(h.msg(mode="stand_up"))    # latched
        self.assertIsNone(h.msg(mode="reset"))
        self.assertEqual(h.ctrl.state, PASSIVE)
        h.msg(mode="stand_up")
        h.step(dq=np.full(12, 50.0))
        self.assertIn("joint_velocity", h.ctrl.faults)

    def test_refuses_stand_up_when_not_upright(self):
        h = Harness()
        h.step(quat=tilted(0.6))
        self.assertIsNotNone(h.msg(mode="stand_up"))
        self.assertEqual(h.ctrl.state, PASSIVE)

    def test_power_trip_cannot_be_reset(self):
        h = Harness()
        h.step()
        h.ctrl.fault("power_tripped")
        self.assertEqual(h.ctrl.state, ESTOP)
        self.assertIsNotNone(h.msg(mode="reset"))

    def test_params_rejected_while_walking(self):
        h = Harness()
        h.msg(mode="stand_up")
        h.seconds(3.2)
        self.assertIsNone(h.msg(params={"kp": 45, "kd": 1.0}))
        self.assertEqual(h.ctrl.walk_kp, 45)
        h.msg(vx=0.3)
        h.step()
        self.assertIsNotNone(h.msg(params={"kp": 20}))


class ShaperTests(unittest.TestCase):
    def test_clamp_and_ratio_preserving_slew(self):
        cfg = load_config()["command"]
        s = CommandShaper(cfg)
        np.testing.assert_allclose(s.clamp([2.0, 0.0, -3.0]), [0.6, 0.0, -0.6])
        np.testing.assert_allclose(s.clamp([float("nan"), 0, 0]), [0, 0, 0])
        np.testing.assert_allclose(s.clamp([0.01, 0, 0.01]), [0, 0, 0])
        for _ in range(10):
            out = s.step([0.4, 0.0, 0.115], 0.02)
            self.assertAlmostEqual(out[0] / out[2], 0.4 / 0.115, places=6)
        for _ in range(100):
            out = s.step([0.4, 0.0, 0.115], 0.02)
        np.testing.assert_allclose(out, [0.4, 0.0, 0.115])

    def test_heading_track_turns_by_commanded_angle(self):
        cfg = load_config()["command"]
        s = CommandShaper(cfg)
        self.assertEqual(s.effective_mode(), "track")
        s.residual_active = True
        self.assertEqual(s.effective_mode(), "turns")
        yaw = 0.0
        # robot that only achieves 50 % of the commanded yaw rate
        for i in range(int(8 / 0.02)):
            target = [0.0, 0.0, 0.5] if i * 0.02 < math.pi / 0.5 else [0.0, 0.0, 0.0]
            op = s.step(target, 0.02)
            cmd = s.policy_command(op, yaw, 0.02)
            yaw += 0.5 * cmd[2] * 0.02
        for _ in range(500):
            op = s.step([0, 0, 0], 0.02)
            yaw += 0.5 * s.policy_command(op, yaw, 0.02)[2] * 0.02
        self.assertAlmostEqual(yaw, math.pi, delta=0.05)


class PolicyTests(unittest.TestCase):
    def test_policy_matches_reference_layout(self):
        cfg = load_config()
        policy = build_policy(cfg)
        self.assertFalse(policy.residual_active)      # default scale 0: pretrained only
        policy.residual_scale = 0.35
        self.assertTrue(policy.residual_active)
        q = np.array(cfg["pose"]["stand"])
        target = policy.step(q, np.zeros(12), UPRIGHT, [0.4, 0.0, 0.0])
        self.assertEqual(target.shape, (12,))
        self.assertTrue(np.all(np.isfinite(target)))
        np.testing.assert_allclose(rotation_gravity(UPRIGHT), [0, 0, -1])
        self.assertLess(np.max(np.abs(target - q)), 1.0)

    def test_onsite_selection_and_trim(self):
        cfg = load_config(Path(__file__).resolve().parents[1] / "config" / "policy_onsite.json")
        policy = build_policy(cfg)
        self.assertIsNotNone(policy.turn_residual)
        cmd, residual = policy.select(np.array([0.0, 0.0, 0.55]), np.array([0.0, 0.0, 0.55]))
        np.testing.assert_allclose(cmd, [-0.32, 0.08, 0.55])
        self.assertIs(residual, policy.turn_residual)
        cmd, residual = policy.select(np.array([0.0, 0.0, -0.9]), np.array([0.0, 0.0, -0.55]))
        np.testing.assert_allclose(cmd, [-0.28, 0.05, -0.9])   # selection by operator command
        cmd, residual = policy.select(np.array([0.0, 0.0, 0.5]), np.array([0.0, 0.0, 0.5]))
        np.testing.assert_allclose(cmd, [0.0, 0.0, 0.5])       # no trim off the trigger rate
        self.assertIs(residual, policy.turn_residual)
        cmd, residual = policy.select(np.array([0.5, 0.0, 0.55]), np.array([0.5, 0.0, 0.55]))
        self.assertIs(residual, policy.residual)                # arc: main residual, no trim

    def test_onsite_matches_team_policy(self):
        """Same targets as participant/t3 OnsiteWalkingPolicy for non-zero commands."""
        try:
            from go1_t3.onsite_policy import OnsiteWalkingPolicy
        except ImportError:
            self.skipTest("participant/t3 not on PYTHONPATH")
        from go1_gait.policy import ONSITE_RESIDUAL_WEIGHTS, RESIDUAL_WEIGHTS
        team = OnsiteWalkingPolicy(residual_weights=ONSITE_RESIDUAL_WEIGHTS, turn_weights=RESIDUAL_WEIGHTS)
        cfg = load_config(Path(__file__).resolve().parents[1] / "config" / "policy_onsite.json")
        ours = build_policy(cfg)
        rng = np.random.default_rng(1)
        q0 = np.array(cfg["pose"]["stand"])
        commands = [[0.6, 0, 0]] * 5 + [[0, 0, 0.55]] * 5 + [[0, 0, -0.3]] * 3 + [[0.525, 0, 0.15]] * 5
        for command in commands:
            q = q0 + rng.normal(0, 0.05, 12)
            dq = rng.normal(0, 1, 12)
            quat = np.array([0.99, 0.01, 0.02, 0.1])
            quat /= np.linalg.norm(quat)
            expected = team.step(q, dq, quat, np.array(command, dtype=float))[:, 0]
            np.testing.assert_allclose(ours.step(q, dq, quat, command), expected, atol=1e-5)


if __name__ == "__main__":
    unittest.main()
