"""Emulator wire format against the FreeDog SDK encoder/decoder."""

import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "sim"))
from frames import decode_low_cmd, encode_low_state  # noqa: E402

try:
    import robot_interface as sdk  # noqa: F401
    from ucl.complex import motorCmd
    from ucl.unitree_safety import decode_low_state, encode_native_command, to_native_command
    HAVE_SDK = True
except ImportError:
    HAVE_SDK = False


@unittest.skipUnless(HAVE_SDK, "FreeDog wheel not installed")
class FrameTests(unittest.TestCase):
    def test_low_state_accepted_by_sdk(self):
        q = np.linspace(-1, 1, 12)
        packet = encode_low_state(tick=7, quat=[0.99, 0.01, -0.02, 0.1], gyro=[0.1, 0.2, 0.3],
                                  acc=[0.0, 0.1, 9.8], rpy=[0.01, 0.02, 0.2], q=q, dq=-q,
                                  tau=q * 3, foot_force=[10, 20, 30, 40])
        state = decode_low_state(packet)
        self.assertEqual(state.tick, 7)
        np.testing.assert_allclose([m.q for m in state.motorState[:12]], q, atol=1e-6)
        np.testing.assert_allclose([m.dq for m in state.motorState[:12]], -q, atol=1e-6)
        np.testing.assert_allclose([m.tauEst for m in state.motorState[:12]], q * 3, atol=1 / 256)
        np.testing.assert_allclose(state.imu.quaternion, [0.99, 0.01, -0.02, 0.1], atol=1e-6)
        np.testing.assert_allclose(state.imu.accelerometer, [0.0, 0.1, 9.8], atol=1e-5)
        self.assertEqual(list(state.footForce), [10, 20, 30, 40])

    def test_low_cmd_from_sdk_decodes(self):
        import robot_interface
        cmds = [motorCmd(mode=10, q=0.1 * i, dq=0.0, tau=0.5, Kp=20.0, Kd=0.5) for i in range(12)]
        wire = encode_native_command(to_native_command(robot_interface, cmds))
        modes, cmd = decode_low_cmd(wire)
        self.assertTrue(np.all(modes == 10))
        np.testing.assert_allclose(cmd[:, 0], 0.1 * np.arange(12), atol=1e-6)
        np.testing.assert_allclose(cmd[:, 2:], np.tile([0.5, 20.0, 0.5], (12, 1)), atol=1e-6)
        corrupted = bytearray(wire)
        corrupted[30] ^= 0xFF
        self.assertIsNone(decode_low_cmd(bytes(corrupted)))


if __name__ == "__main__":
    unittest.main()
