"""Mission state machine. ROS-free and tick-driven (all time comes from the `now` argument).

A backend creates tasks:  backend.navigate(item) / backend.spin(item) -> Task
Task.state is one of 'running', 'succeeded', 'failed'; Task.cancel() requests cancellation;
Task.reason is a short text. The runner never blocks.
"""
import time

RUNNING, SUCCEEDED, FAILED = 'running', 'succeeded', 'failed'


class MissionRunner:
    def __init__(self, items, backend, retry_delay_s=1.0, cancel_grace_s=3.0,
                 survey_budget_s=0.0, log=print):
        self.items = list(items)
        self.backend = backend
        self.retry_delay_s = retry_delay_s
        self.cancel_grace_s = cancel_grace_s
        self.survey_budget_s = survey_budget_s
        self.log = log
        self.index = -1
        self.finished = False
        self.final_reached = False
        self.records = []          # one dict per executed/skipped item
        self.t_start = None
        self._phase = 'next'       # next | task | cancelling | waiting | retry_delay
        self._task = None
        self._attempt = 0
        self._t_item = 0.0
        self._t_phase = 0.0
        self._skip_group = None

    # ------------------------------------------------------------------ public
    def start(self, now):
        self.t_start = now

    @property
    def current(self):
        return self.items[self.index] if 0 <= self.index < len(self.items) else None

    def elapsed(self, now):
        return 0.0 if self.t_start is None else now - self.t_start

    def abort(self, now):
        if self._task is not None and self._task.state == RUNNING:
            self._task.cancel()
        self._record('aborted', now, 'abort')
        self.finished = True

    def tick(self, now):
        if self.finished:
            return
        if self._phase == 'next':
            self._next_item(now)
            return
        it = self.current
        if self._phase == 'task':
            if self._task.state == SUCCEEDED:
                self._done(now, True, '')
            elif self._task.state == FAILED:
                self._failed(now, self._task.reason or 'failed')
            elif now - self._t_phase > it.timeout_s:
                self.log('item %d %s: timeout %.0fs, cancelling' % (self.index, it.describe(), it.timeout_s))
                self._task.cancel()
                self._phase, self._t_phase = 'cancelling', now
        elif self._phase == 'cancelling':
            if self._task.state != RUNNING or now - self._t_phase > self.cancel_grace_s:
                self._failed(now, 'timeout')
        elif self._phase == 'waiting':
            if now - self._t_phase >= it.seconds:
                self._done(now, True, '')
        elif self._phase == 'retry_delay':
            if now - self._t_phase >= self.retry_delay_s:
                self._launch(now)

    # ---------------------------------------------------------------- internals
    def _next_item(self, now):
        self.index += 1
        while self.index < len(self.items):
            it = self.items[self.index]
            if not it.final and self._skip_group is not None and it.group == self._skip_group:
                self._record('skipped', now, 'earlier part of the same spin failed')
                self.index += 1
                continue
            if (not it.final and self.survey_budget_s > 0
                    and self.elapsed(now) > self.survey_budget_s):
                self._record('skipped', now, 'survey time budget exceeded')
                self.index += 1
                continue
            break
        if self.index >= len(self.items):
            self.finished = True
            return
        self._attempt = 0
        self._t_item = now
        self._launch(now)

    def _launch(self, now):
        it = self.current
        self._attempt += 1
        self.log('item %d/%d %s attempt %d' % (self.index + 1, len(self.items), it.describe(), self._attempt))
        if it.type == 'wait':
            self._phase, self._t_phase = 'waiting', now
            return
        self._task = self.backend.navigate(it) if it.type == 'goto' else self.backend.spin(it)
        self._phase, self._t_phase = 'task', now

    def _done(self, now, ok, reason):
        it = self.current
        self._record('ok', now, reason)
        if it.final:
            self.final_reached = True
            self.finished = True
        self._phase = 'next'
        self._task = None

    def _failed(self, now, reason):
        it = self.current
        self.log('item %d %s failed: %s' % (self.index, it.describe(), reason))
        if self._attempt <= it.retries:
            self._phase, self._t_phase = 'retry_delay', now
            return
        self._record('skipped' if not it.final else 'failed', now, reason)
        if it.type == 'spin':
            self._skip_group = it.group
        if it.final:
            self.finished = True
        self._phase = 'next'
        self._task = None

    def _record(self, result, now, reason):
        it = self.current
        if it is None:
            return
        self.records.append({'index': self.index, 'name': it.name, 'type': it.type,
                             'desc': it.describe(), 'result': result, 'attempts': self._attempt,
                             'reason': reason, 'elapsed_s': round(self.elapsed(now), 2)})
