import math

from go1_highlevel.shaping import (Frame, GAIT_IDLE, GAIT_TROT, MODE_FORCE_STAND, MODE_IDLE,
                                   MODE_STAND_DOWN, MODE_STAND_UP, MODE_VEL_WALK, Sequencer,
                                   SequencerConfig, Shaper, ShaperConfig)


def shaper(**kw):
    base = dict(acc_lin=0.0, acc_ang=0.0)
    base.update(kw)
    return Shaper(ShaperConfig(**base))


def test_clamp_and_sanitise():
    s = shaper(min_linear_speed=0.0, min_angular_speed=0.0)
    assert s.limit(1.0, -1.0, 5.0) == (0.35, -0.25, 0.7)
    assert s.limit(float('nan'), 0.1, 0.1) == (0.0, 0.0, 0.0)
    assert s.limit(1e-5, 0.0, 1e-5) == (0.0, 0.0, 0.0)


def test_min_linear_lift_keeps_direction():
    s = shaper(min_linear_speed=0.15)
    vx, vy, wz = s.limit(0.03, 0.04, 0.0)          # |v| = 0.05 -> 0.15, same direction
    assert math.isclose(math.hypot(vx, vy), 0.15, rel_tol=1e-9)
    assert math.isclose(vy / vx, 4 / 3, rel_tol=1e-9)
    assert s.limit(-0.05, 0.0, 0.0)[0] == -0.15
    assert s.limit(0.2, 0.0, 0.0)[0] == 0.2        # above minimum: untouched
    assert s.limit(0.0, 0.0, 0.0) == (0.0, 0.0, 0.0)


def test_min_linear_disabled():
    assert shaper(min_linear_speed=0.0).limit(0.05, 0.0, 0.0) == (0.05, 0.0, 0.0)


def test_min_angular_only_for_turn_in_place():
    s = shaper(min_angular_speed=0.3, min_linear_speed=0.15)
    assert s.limit(0.0, 0.0, 0.1) == (0.0, 0.0, 0.3)
    assert s.limit(0.0, 0.0, -0.1) == (0.0, 0.0, -0.3)
    assert s.limit(0.2, 0.0, 0.1) == (0.2, 0.0, 0.1)   # arc: wz is not lifted


def test_ramp_limits_acceleration():
    s = Shaper(ShaperConfig(acc_lin=1.0, acc_ang=2.0, min_linear_speed=0.0, min_angular_speed=0.0))
    v = s.step((0.35, 0.0, 0.0), 0.1)
    assert math.isclose(v[0], 0.1)
    for _ in range(10):
        v = s.step((0.35, 0.0, 0.0), 0.1)
    assert v[0] == 0.35
    v = s.step((0.0, 0.0, 0.0), 0.1)
    assert math.isclose(v[0], 0.25)
    s.reset()
    assert s.out == (0.0, 0.0, 0.0)


def test_ramp_starts_at_min_speed_and_snaps_to_zero():
    s = Shaper(ShaperConfig(acc_lin=1.0, acc_ang=0.0, min_linear_speed=0.15))
    v = s.step((0.3, 0.0, 0.0), 0.01)          # ramp would give 0.01
    assert v[0] == 0.15
    s.out = (0.2, 0.0, 0.0)
    for _ in range(100):
        v = s.step((0.0, 0.0, 0.0), 0.01)
        assert v[0] == 0.0 or v[0] >= 0.15      # never sits in the dead zone
    assert v == (0.0, 0.0, 0.0)


# ---------------------------------------------------------------- sequencer
def seq(**kw):
    cfg = dict(start_stand_duration=3.0, stand_up_duration=3.0, idle_stand_delay=2.0,
               shutdown_time=0.2)
    cfg.update(kw)
    return Sequencer(SequencerConfig(**cfg))


def test_disabled_sends_nothing():
    q = seq()
    assert q.update(0.0, (0.2, 0.0, 0.0)) is None
    assert not q.accepts_motion


def test_start_sequence_like_example():
    q = seq()
    q.enable(10.0)
    assert q.update(10.0, (0, 0, 0)) == Frame(MODE_IDLE, GAIT_IDLE)            # one neutral frame
    assert q.update(10.002, (0, 0, 0)) == Frame(MODE_FORCE_STAND, GAIT_IDLE)
    assert not q.accepts_motion
    # velocity during the start phase is ignored
    assert q.update(12.9, (0.2, 0, 0)) == Frame(MODE_FORCE_STAND, GAIT_IDLE)
    assert q.update(13.1, (0, 0, 0)) == Frame(MODE_FORCE_STAND, GAIT_IDLE)
    assert q.state == Sequencer.STAND and q.accepts_motion


def test_walk_and_return_to_stand_after_idle_delay():
    q = seq()
    q.enable(0.0)
    q.update(0.0, (0, 0, 0))
    q.update(3.5, (0, 0, 0))
    assert q.update(4.0, (0.2, 0, 0.1)) == Frame(MODE_VEL_WALK, GAIT_TROT, 0.2, 0, 0.1)
    assert q.update(4.1, (0, 0, 0)) == Frame(MODE_VEL_WALK, GAIT_TROT, 0, 0, 0)
    assert q.update(5.9, (0, 0, 0)).mode == MODE_VEL_WALK
    assert q.update(6.2, (0, 0, 0)) == Frame(MODE_FORCE_STAND, GAIT_IDLE)
    assert q.state == Sequencer.STAND
    assert q.update(7.0, (0.2, 0, 0)).mode == MODE_VEL_WALK            # walks again


def test_motion_resets_idle_timer():
    q = seq()
    q.enable(0.0)
    q.update(0.0, (0, 0, 0))
    q.update(3.5, (0, 0, 0))
    q.update(4.0, (0.2, 0, 0))
    q.update(4.1, (0, 0, 0))
    q.update(5.5, (0.2, 0, 0))
    assert q.update(7.0, (0, 0, 0)).mode == MODE_VEL_WALK     # timer restarted at 7.0
    assert q.update(8.9, (0, 0, 0)).mode == MODE_VEL_WALK
    assert q.update(9.1, (0, 0, 0)).mode == MODE_FORCE_STAND


def test_stand_up_down():
    q = seq()
    q.enable(0.0)
    q.update(0.0, (0, 0, 0))
    q.update(3.5, (0, 0, 0))
    q.stand_down(4.0)
    assert q.update(4.1, (0.2, 0, 0)) == Frame(MODE_STAND_DOWN, GAIT_IDLE)
    assert not q.accepts_motion
    q.stand_up(5.0)
    assert q.update(5.1, (0, 0, 0)) == Frame(MODE_STAND_UP, GAIT_IDLE)
    assert q.update(8.2, (0, 0, 0)) == Frame(MODE_FORCE_STAND, GAIT_IDLE)
    assert q.accepts_motion


def test_disable_sends_zero_velocity_then_stand_then_stops():
    q = seq()
    q.enable(0.0)
    q.update(0.0, (0, 0, 0))
    q.update(3.5, (0, 0, 0))
    q.update(4.0, (0.2, 0, 0))
    q.disable(4.5)
    assert q.update(4.5, (0.2, 0, 0)) == Frame(MODE_VEL_WALK, GAIT_TROT, 0, 0, 0)
    assert q.update(4.6, (0.2, 0, 0)) == Frame(MODE_VEL_WALK, GAIT_TROT, 0, 0, 0)
    assert q.update(4.8, (0.2, 0, 0)) == Frame(MODE_FORCE_STAND, GAIT_IDLE)
    assert q.update(5.0, (0, 0, 0)) is None and q.state == Sequencer.DISABLED
