import math
import socket
import time

from ucl.highCmd import highCmd
from ucl.highState import highState

from go1_highlevel.fake_legged_sport import (FakeLeggedSport, build_state, parse_cmd, CMD_LEN,
                                             STATE_LEN)
from go1_highlevel.odom import OdomEstimator
from go1_highlevel.protocol import CmdEncoder, StateDecoder, yaw_from_quat_wxyz
from go1_highlevel.shaping import Frame, GAIT_TROT, MODE_VEL_WALK


def test_cmd_roundtrip_sdk_to_fake_parser():
    enc = CmdEncoder()
    wire = enc.encode(Frame(MODE_VEL_WALK, GAIT_TROT, 0.2, -0.1, 0.3))
    assert len(wire) == CMD_LEN
    c = parse_cmd(wire)                     # also checks head and CRC
    assert c['mode'] == 2 and c['gait'] == 1 and c['level'] == 0
    assert math.isclose(c['velocity'][0], 0.2, rel_tol=1e-6)
    assert math.isclose(c['velocity'][1], -0.1, rel_tol=1e-6)
    assert math.isclose(c['yaw_speed'], 0.3, rel_tol=1e-6)


def test_cmd_scale_and_cache():
    enc = CmdEncoder(scale_linear=2.0, scale_angular=4.0)
    f = Frame(MODE_VEL_WALK, GAIT_TROT, 0.4, 0.0, 0.4)
    w1 = enc.encode(f)
    assert enc.encode(f) is w1              # cached
    c = parse_cmd(w1)
    assert math.isclose(c['velocity'][0], 0.2, rel_tol=1e-6)
    assert math.isclose(c['yaw_speed'], 0.1, rel_tol=1e-6)


def test_bad_crc_and_length_rejected():
    wire = bytearray(CmdEncoder().encode(Frame(MODE_VEL_WALK, GAIT_TROT, 0.2)))
    wire[53] ^= 0x01
    assert parse_cmd(bytes(wire)) is None
    assert parse_cmd(bytes(wire[:-1])) is None


def test_state_roundtrip_fake_to_sdk_parser():
    frame = build_state(mode=2, gait=1, quat=(0.9, 0.0, 0.0, 0.43589), gyro=(0.1, 0.2, 0.3),
                        accel=(0.0, 0.1, 9.81), rpy=(0.0, 0.0, 0.9), position=(1.5, -2.5, 0.1),
                        velocity=(0.2, 0.05, 0.0), yaw_speed=0.3, foot_force=(10, 20, 30, 40),
                        soc=77, current_ma=-1234)
    assert len(frame) == STATE_LEN and StateDecoder.valid(frame)
    st = highState()
    st.parseData(frame)                      # the SDK's own decoder
    assert st.mode == 2 and st.gaitType == 1
    assert [round(x, 4) for x in st.position] == [1.5, -2.5, 0.1]
    assert [round(x, 4) for x in st.velocity] == [0.2, 0.05, 0.0]
    assert math.isclose(st.yawSpeed, 0.3, rel_tol=1e-6)
    assert st.footForce == [10, 20, 30, 40]
    assert st.bms.SOC == 77 and st.bms.current == -1234
    d = StateDecoder().decode(frame)
    assert math.isclose(d['gyro'][2], 0.3, rel_tol=1e-6) and d['soc'] == 77
    assert abs(yaw_from_quat_wxyz(d['quat']) - 2 * math.atan2(0.43589, 0.9)) < 1e-4


def test_sdk_highcmd_class_is_what_fake_parses():
    c = highCmd()
    c.mode, c.gaitType, c.velocity, c.yawSpeed = 2, 1, [0.3, 0.0], -0.2
    p = parse_cmd(bytes(c.buildCmd()))
    assert p['mode'] == 2 and math.isclose(p['yaw_speed'], -0.2, rel_tol=1e-6)


def _drive_fake(fake, frame, seconds, scale=1.0):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.5)
    enc = CmdEncoder()
    wire = enc.encode(frame)
    end = time.monotonic() + seconds
    reply = None
    while time.monotonic() < end:
        s.sendto(wire, ('127.0.0.1', fake.port))
        try:
            reply, _ = s.recvfrom(2048)
        except socket.timeout:
            pass
        time.sleep(0.005)
    s.close()
    return reply


def test_fake_threshold_and_standing_requirement():
    fake = FakeLeggedSport('127.0.0.1', 0, walk_threshold=0.1, stand_time=0.2, tau=0.05).start()
    try:
        # walking before standing does nothing
        _drive_fake(fake, Frame(MODE_VEL_WALK, GAIT_TROT, 0.3), 0.4)
        assert abs(fake.truth()['x']) < 1e-6
        _drive_fake(fake, Frame(1, 0), 0.5)
        assert fake.truth()['standing']
        _drive_fake(fake, Frame(MODE_VEL_WALK, GAIT_TROT, 0.08), 0.6)     # below threshold
        assert abs(fake.truth()['x']) < 1e-6
        _drive_fake(fake, Frame(MODE_VEL_WALK, GAIT_TROT, 0.2), 1.0)      # above threshold
        t = fake.truth()
        assert 0.12 < t['x'] < 0.22, t
        reply = _drive_fake(fake, Frame(MODE_VEL_WALK, GAIT_TROT, 0.2), 0.1)
        st = highState()
        st.parseData(reply)
        assert st.mode == 2 and st.velocity[0] > 0.1
    finally:
        fake.stop()


def test_odom_position_and_integrate_agree_body_frame():
    a = OdomEstimator('position', 'body')
    b = OdomEstimator('integrate', 'body')
    yaw0, ox, oy = 0.7, 5.0, -3.0          # robot starts at (5, -3) heading 0.7 in its inertial frame
    x, y, yaw, t = ox, oy, yaw0, 0.0
    dt, vx, wz = 0.005, 0.2, 0.3
    for _ in range(400):                   # 2 s on an arc
        x += math.cos(yaw) * vx * dt
        y += math.sin(yaw) * vx * dt
        yaw += wz * dt
        t += dt
        for e in (a, b):
            e.update(t, (x, y), (vx, 0.0), yaw, wz)
    # expected pose relative to the start pose
    dx, dy = x - ox, y - oy
    ex = math.cos(-yaw0) * dx - math.sin(-yaw0) * dy
    ey = math.sin(-yaw0) * dx + math.cos(-yaw0) * dy
    for e in (a, b):
        assert abs(e.x - ex) < 0.02 and abs(e.y - ey) < 0.02
        assert abs(e.yaw - 0.6) < 0.01


def test_odom_world_velocity_frame_converted_to_body():
    e = OdomEstimator('integrate', 'world')
    yaw = math.pi / 2                          # facing +y in the inertial frame
    e.update(0.0, (0, 0), (0.0, 0.2), yaw, 0.0)   # moving +y in world = forward in body
    assert abs(e.vx - 0.2) < 1e-9 and abs(e.vy) < 1e-9
