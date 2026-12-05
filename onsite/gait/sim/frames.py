"""Go1 low-level wire format (FreeDog layout) for the emulator: LowCmd decode, LowState encode.

LowCmd  614 bytes: header(22) + 20 x motor(27: <BffhHHIII, tau*256, Kp*32, Kd*16) + bms(4)
                   + wirelessRemote(40) + reserve(4) + crc(4, "encrypted").
LowState 807 bytes: header(22) + imu(53) + 20 x motor(32) + bms(24) + footForce(4h)
                   + footForceEst(4h) + tick(I) + wirelessRemote(40) + reserve(4) + crc(4).
CRC: CRC-32/MPEG-2 over the first len//4-1 little-endian words fed MSB first.
"""

import struct

import numpy as np

try:
    import crcmod
    _crc = crcmod.mkCrcFun(0x104C11DB7, initCrc=0xFFFFFFFF, rev=False)
except ImportError:  # pure Python fallback
    _TABLE = []
    for _i in range(256):
        _c = _i << 24
        for _ in range(8):
            _c = ((_c << 1) ^ 0x04C11DB7) if _c & 0x80000000 else (_c << 1)
        _TABLE.append(_c & 0xFFFFFFFF)

    def _crc(data, crc=0xFFFFFFFF):
        for byte in data:
            crc = ((crc << 8) & 0xFFFFFFFF) ^ _TABLE[((crc >> 24) ^ byte) & 0xFF]
        return crc

LOWCMD_SIZE = 614
LOWSTATE_SIZE = 807
_MOTOR_CMD = struct.Struct("<BffhHHIII")
_IMU = struct.Struct("<4f3f3f3fb")
_MOTOR_STATE = struct.Struct("<BffhhffhbII")
HEAD = b"\xfe\xef\xff"


def wire_crc(packet):
    count = len(packet) // 4 - 1
    words = struct.unpack_from(f"<{count}I", packet)
    return _crc(struct.pack(f">{count}I", *words))


def encrypt_crc(value):
    data = struct.pack("<I", value ^ 0xEDCAB9DE)
    return bytes((data[1], data[2], data[3], data[0]))


def decode_low_cmd(packet, check_crc=True):
    """Return (modes[12], cmd[12, 5] = q, dq, tau, kp, kd) or None if the frame is invalid."""
    if len(packet) != LOWCMD_SIZE or packet[:3] != HEAD:
        return None
    if check_crc and packet[-4:] != encrypt_crc(wire_crc(packet)):
        return None
    modes = np.zeros(12, dtype=int)
    cmd = np.zeros((12, 5))
    for i in range(12):
        mode, q, dq, tau, kp, kd, *_ = _MOTOR_CMD.unpack_from(packet, 22 + i * _MOTOR_CMD.size)
        modes[i] = mode
        cmd[i] = (q, dq, tau / 256.0, kp / 32.0, kd / 16.0)
    if not np.isfinite(cmd).all():
        return None
    return modes, cmd


def encode_low_state(*, tick, quat, gyro, acc, rpy, q, dq, tau, foot_force, mode=10):
    packet = bytearray(LOWSTATE_SIZE)
    packet[:3] = HEAD
    _IMU.pack_into(packet, 22, *quat, *gyro, *acc, *rpy, 25)
    for i in range(12):
        t = int(max(-32768, min(32767, round(tau[i] * 256))))
        _MOTOR_STATE.pack_into(packet, 75 + i * 32, mode, q[i], dq[i], 0, t, q[i], dq[i], 0, 30, 0, 0)
    struct.pack_into("<4h", packet, 739, *[int(max(-32768, min(32767, f))) for f in foot_force])
    struct.pack_into("<4h", packet, 747, *[int(max(-32768, min(32767, f))) for f in foot_force])
    struct.pack_into("<I", packet, 755, tick & 0xFFFFFFFF)
    packet[803:807] = struct.pack("<I", wire_crc(packet))
    return bytes(packet)
