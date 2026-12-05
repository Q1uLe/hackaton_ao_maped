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

    def __init__(self, script, duration=0.5):
        self.script, self.duration = script, duration
        self.calls, self.tasks = [], []

    def _make(self, item):
        seq = self.script.get(item.name, ['ok'])
        n = sum(1 for c in self.calls if c == item.name)
        self.calls.append(item.name)
        t = FakeTask(seq[min(n, len(seq) - 1)], self.duration)
        self.tasks.append(t)
        return t

    navigate = spin = _make


def run(items, script, dt=0.1, max_t=600, **kw):
    be = FakeBackend(script)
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


def test_final_failure_after_retries_ends_mission():
    r, be = run([goto('A'), goto('F', retries=3, **FINAL)], {'F': ['fail']})
    assert be.calls.count('F') == 4
    assert not r.final_reached and r.finished
    assert r.records[-1]['result'] == 'failed'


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
