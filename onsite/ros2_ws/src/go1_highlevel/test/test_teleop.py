from go1_highlevel.teleop_keyboard import TeleopState


def test_keys_latch_and_stop():
    t = TeleopState(lin=0.2, ang=0.4)
    assert t.twist(0.0) == (0.0, 0.0, 0.0)
    t.key('w', 1.0)
    assert t.twist(5.0) == (0.2, 0.0, 0.0)            # latched
    t.key('e', 1.0)
    assert t.twist(1.1) == (0.0, 0.0, -0.4)
    t.key(' ', 2.0)
    assert t.twist(2.0) == (0.0, 0.0, 0.0)


def test_speed_keys_and_limits():
    t = TeleopState(lin=0.2, ang=0.4, lin_max=0.35, ang_max=0.7)
    for _ in range(10):
        t.key('+', 0.0)
        t.key(']', 0.0)
    assert t.lin == 0.35 and abs(t.ang - 0.7) < 1e-9
    for _ in range(20):
        t.key('-', 0.0)
        t.key('[', 0.0)
    assert abs(t.lin - 0.05) < 1e-9 and abs(t.ang - 0.1) < 1e-9


def test_key_timeout_and_quit():
    t = TeleopState()
    t.key('a', 1.0)
    assert t.twist(1.2, key_timeout=0.5) == (0.0, 0.2, 0.0)
    assert t.twist(2.0, key_timeout=0.5) == (0.0, 0.0, 0.0)
    assert t.key('\x1b', 3.0) is False
