"""State machine tests with a scripted backend and a tick-locked clock."""
from go1_mission.route import Item, parse_route
from go1_mission.runner import FAILED, RUNNING, SUCCEEDED, MissionRunner


class FakeTask:
    def __init__(self, outcome, duration):
        self.outcome, self.duration = outcome, duration
        self.t = 0.0
        self.state = RUNNING
        self.reason = ''
        self.cancelled = False

    def step(self, dt):
        self.t += dt
        if self.state == RUNNING and self.outcome != 'hang' and self.t >= self.duration:
            self.state = SUCCEEDED if self.outcome == 'ok' else FAILED
            self.reason = self.outcome

    def cancel(self):
        self.cancelled = True
        self.state, self.reason = FAILED, 'canceled'


class FakeBackend:
    """script: dict name -> list of outcomes per attempt ('ok'|'fail'|'hang')."""

    def __init__(self, script, duration=0.5, pose=None):
        self.script, self.duration = script, duration
        self.calls, self.tasks = [], []
        self._pose = pose
        self.cleared = 0
        self.spin_angles = []

    def pose(self):
        return self._pose

    def clear_costmaps(self):
        self.cleared += 1

    def _make(self, item):
        seq = self.script.get(item.name, ['ok'])
        n = sum(1 for c in self.calls if c == item.name)
        self.calls.append(item.name)
        t = FakeTask(seq[min(n, len(seq) - 1)], self.duration)
        self.tasks.append(t)
        return t

    navigate = _make

    def spin(self, item):
        self.spin_angles.append(item.angle)
        return self._make(item)


def run(items, script, dt=0.1, max_t=600, pose=None, **kw):
    be = FakeBackend(script, pose=pose)
    kw.setdefault('final_retry_delay_s', 0.5)
    r = MissionRunner(items, be, retry_delay_s=0.5, cancel_grace_s=1.0, log=lambda m: None, **kw)
    now = 0.0
    r.start(now)
    while not r.finished and now < max_t:
        for t in be.tasks:
            t.step(dt)
        r.tick(now)
        now += dt
    return r, be


def goto(name, timeout=5.0, retries=1, **kw):
    return Item('goto', name, timeout_s=timeout, retries=retries, **kw)


FINAL = dict(final=True)


def test_empty_route_goes_to_final():
    r, be = run([goto('F', retries=2, **FINAL)], {})
    assert r.final_reached and be.calls == ['F']


def test_order_and_success():
    items = [goto('A'), Item('wait', 'W', seconds=1.0), Item('spin', 'S', angle=1.0, timeout_s=5),
             goto('F', **FINAL)]
    r, be = run(items, {})
    assert be.calls == ['A', 'S', 'F']
    assert [x['result'] for x in r.records] == ['ok'] * 4 and r.final_reached


def test_failed_survey_item_is_skipped_after_retries():
    items = [goto('A', retries=2), goto('B'), goto('F', **FINAL)]
    r, be = run(items, {'A': ['fail']})
    assert be.calls == ['A', 'A', 'A', 'B', 'F']
    assert r.records[0]['result'] == 'skipped' and r.records[0]['attempts'] == 3
    assert r.final_reached


def test_retry_then_success():
    r, be = run([goto('A', retries=1), goto('F', **FINAL)], {'A': ['fail', 'ok']})
    assert be.calls == ['A', 'A', 'F'] and r.records[0]['result'] == 'ok'


def test_timeout_cancels_and_skips():
    r, be = run([goto('A', timeout=2.0, retries=0), goto('F', **FINAL)], {'A': ['hang']})
    assert be.tasks[0].cancelled
    assert r.records[0]['result'] == 'skipped' and r.records[0]['reason'] in ('timeout', 'canceled')
    assert r.final_reached


def test_timeout_is_not_fatal_even_if_cancel_ignored():
    class Stubborn(FakeTask):
        def cancel(self):
            self.cancelled = True
    be = FakeBackend({'A': ['hang']})
    be._make = lambda item: (be.tasks.append(Stubborn('hang', 1)) or be.tasks[-1]) \
        if item.name == 'A' else FakeTask('ok', 0.1)
    be.navigate = be.spin = be._make
    r = MissionRunner([goto('A', timeout=1.0, retries=0), goto('F', **FINAL)], be,
                      cancel_grace_s=1.0, log=lambda m: None)
    now = 0.0
    r.start(now)
    while not r.finished and now < 50:
        for t in be.tasks:
            t.step(0.1)
        r.tick(now)
        now += 0.1
    assert r.records[0]['result'] == 'skipped' and r.records[0]['reason'] == 'timeout'


def test_final_fast_aborts_are_retried_until_success_with_pauses_and_costmap_clear():
    items = [goto('F', timeout=100.0, **FINAL)]
    r, be = run(items, {'F': ['fail'] * 8 + ['ok']}, final_retry_delay_s=3.0)
    assert r.final_reached and r.final_result == 'nav2_succeeded'
    assert be.calls.count('F') == 9 and len(r.final_attempts) == 8
    assert be.cleared == 8                       # before every re-send
    t = [a['t'] for a in r.final_attempts]
    assert all(t2 - t1 >= 3.0 for t1, t2 in zip(t, t[1:]))     # pause between attempts
    assert r.records[-1]['attempts'] == 9


def test_final_budget_is_time_not_count():
    items = [goto('F', timeout=60.0, **FINAL)]
    r, be = run(items, {'F': ['fail']}, final_retry_delay_s=3.0)
    assert not r.final_reached and r.final_result == 'failed' and r.finished
    assert be.calls.count('F') >= 12             # many more than the old 6 attempts
    assert r.final_attempts[-1]['t'] <= 61.0
    assert all(a['reason'] == 'fail' for a in r.final_attempts)


def test_final_attempt_timeout_uses_remaining_budget():
    r, be = run([goto('F', timeout=10.0, **FINAL)], {'F': ['hang']})
    assert be.calls.count('F') == 1 and be.tasks[0].cancelled
    assert r.final_result == 'failed' and r.final_attempts[0]['reason'] in ('timeout', 'canceled')


def test_final_abort_near_goal_fixes_heading_only():
    fin = goto('F', timeout=100.0, x=5.0, y=1.0, yaw=0.0, **FINAL)
    r, be = run([fin], {'F': ['fail']}, pose=(4.9, 1.1, 1.2))      # 0.14 m away, yaw error -68.8 deg
    assert be.calls == ['F', 'final_heading'] and be.spin_angles   # one nav attempt, one spin
    assert abs(be.spin_angles[0] - (-1.2)) < 1e-6
    assert r.final_reached and r.final_result == 'position_ok_heading_fixed'
    assert r.final_position_ok is True
    assert r.final_attempts[0]['dist_m'] == 0.14


def test_final_abort_near_goal_small_heading_error_no_spin():
    fin = goto('F', timeout=100.0, x=5.0, y=1.0, yaw=0.0, **FINAL)
    r, be = run([fin], {'F': ['fail']}, pose=(5.2, 1.0, 0.1))
    assert not be.spin_angles and r.final_result == 'position_ok' and r.final_reached


def test_final_abort_far_from_goal_keeps_trying():
    fin = goto('F', timeout=100.0, x=5.0, y=1.0, yaw=0.0, **FINAL)
    r, be = run([fin], {'F': ['fail', 'fail', 'ok']}, pose=(3.0, 1.0, 0.0))
    assert r.final_result == 'nav2_succeeded' and not be.spin_angles
    assert r.final_position_ok is False        # (fake pose is static, so the check reports it)


def test_timeout_near_goal_is_treated_as_reached():
    fin = goto('F', timeout=10.0, x=5.0, y=1.0, yaw=0.0, **FINAL)
    r, be = run([fin], {'F': ['hang']}, pose=(5.0, 1.3, 0.0))
    assert r.final_reached and r.final_result == 'position_ok'


def test_failed_spin_skips_rest_of_its_group():
    items = parse_route([{'type': 'spin', 'angle': 4.0, 'step': 1.0, 'pause_s': 0.2,
                          'name': 'S', 'retries': 0}])
    items.append(goto('F', **FINAL))
    r, be = run(items, {'S.1': ['fail']})
    assert be.calls == ['S.0', 'S.1', 'F']
    skipped = [x['name'] for x in r.records if x['result'] == 'skipped']
    assert 'S.1' in skipped and 'S.2' in skipped and 'S.3' in skipped


def test_survey_budget_skips_survey_but_not_final():
    items = [goto('A'), goto('B'), goto('F', **FINAL)]
    r, be = run(items, {}, survey_budget_s=0.4)
    assert 'F' in be.calls and 'B' not in be.calls
    assert r.final_reached


def test_abort_cancels_active_task():
    be = FakeBackend({'A': ['hang']})
    r = MissionRunner([goto('A', timeout=100), goto('F', **FINAL)], be, log=lambda m: None)
    r.start(0.0)
    r.tick(0.0)
    r.abort(1.0)
    assert r.finished and be.tasks[0].cancelled and not r.final_reached
