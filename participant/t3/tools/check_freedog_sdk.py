"""Verify the installed FreeDog Safety SDK and Go1 policy over UDP loopback."""

import argparse
import json
import socket
import struct
from pathlib import Path
from time import monotonic

import numpy as np
import robot_interface as sdk
from ucl.common import genCrc
from ucl.go1 import SendResult
from ucl.unitree_safety import Rejected

from go1_t3.control import STAND
from go1_t3.freedog import make_client, motor_targets, policy_state
from go1_t3.onsite_policy import TURN_RAD_S, OnsiteWalkingPolicy
from go1_t3.policy import RESIDUAL_WEIGHTS


def telemetry(tick, pose):
    packet = bytearray(807)
    packet[:3] = b"\xfe\xef\xff"
    struct.pack_into("<f", packet, 22, 1)
    for index, position in enumerate(pose):
        struct.pack_into("<Bf", packet, 75 + index * 32, 10, position)
    struct.pack_into("<I", packet, 755, tick)
    packet[-4:] = genCrc(packet[:800])
    return bytes(packet)


def joint_limits():
    limiter = sdk.Safety(sdk.LeggedType.Go1)
    result = []
    for value in (-100, 100):
        cmd = sdk.LowCmd()
        for i in range(12):
            cmd.motorCmd[i].q = value
        limiter.PositionLimit(cmd)
        result.append([float(cmd.motorCmd[i].q) for i in range(12)])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    policy = OnsiteWalkingPolicy(residual_weights=RESIDUAL_WEIGHTS)
    invalid_start = np.array([-0.848812, -0.322350, -2.145124, 0.749517, 2.909521, -1.436219,
                              -0.475363, 3.574871, -1.727294, -0.307991, 3.817975, -2.402089])
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
        peer.bind(("127.0.0.1", 0))
        peer.settimeout(0.5)
        with make_client(local=("127.0.0.1", 0), peer=peer.getsockname(), state_timeout=0.5,
                         command_timeout=0.5) as client:
            peer.sendto(telemetry(1, STAND), client.local_address)
            observed = client.read_telemetry()
            if observed is None:
                raise RuntimeError("no loopback telemetry received")
            targets = motor_targets(policy.step(*policy_state(observed), np.array([0., 0., TURN_RAD_S])))
            send = client.send_safe(targets, command_at=monotonic())
            command = peer.recv(1024)
            if send is not SendResult.SENT or len(command) != 614:
                raise RuntimeError("safe command was not delivered")
            if command[22:346:27] != b"\x0a" * 12:
                raise RuntimeError("unexpected motor commands")
            peer.sendto(telemetry(2, invalid_start), client.local_address)
            try:
                client.send_safe(targets, command_at=monotonic())
            except Rejected as error:
                if "self-collision" not in str(error):
                    raise
            else:
                raise RuntimeError("SDK did not reject colliding telemetry")
            try:
                peer.recv(1024)
            except TimeoutError:
                pass
            else:
                raise RuntimeError("a collision generated an outbound command")
    lower, upper = joint_limits()
    report = json.dumps({"loopback_payload_bytes": len(command), "collision_rejected": True,
                         "position_limit_min_rad": lower, "position_limit_max_rad": upper},
                        indent=2, allow_nan=False)
    if args.output is not None:
        args.output.write_text(report + "\n", encoding="utf-8")
    print(report)


if __name__ == "__main__":
    main()
