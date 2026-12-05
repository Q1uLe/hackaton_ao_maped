"""Mission state machine. ROS-free and tick-driven (all time comes from the `now` argument).

A backend creates tasks:  backend.navigate(item) / backend.spin(item) -> Task
Task.state is one of 'running', 'succeeded', 'failed'; Task.cancel() requests cancellation;
Task.reason is a short text. Optional backend methods:
  backend.pose() -> (x, y, yaw) in map or None;   backend.clear_costmaps()
The runner never blocks.

Survey items: count-based retries, then SKIPPED. The FINAL goto is bounded by time instead:
it is re-sent (fresh goal, pause `final_retry_delay_s`, costmaps cleared) until its timeout_s
budget (counted from the start of the final item) is used up. If an attempt fails while the
robot is already within `near_dist` of the goal, the position counts as reached: only the
heading is fixed (one spin if the error exceeds `yaw_tol_deg`) and the mission ends.
"""
import math

RUNNING, SUCCEEDED, FAILED = 'running', 'succeeded', 'failed'


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class MissionRunner:
    def __init__(self, items, backend, retry_delay_s=1.0, cancel_grace_s=3.0,
                 survey_budget_s=0.0, log=print, final_retry_delay_s=3.0, near_dist=0.35,
                 yaw_tol_deg=15.0, clear_costmaps=True, fix_spin_timeout_s=30.0):
        self.items = list(items)
        self.backend = backend
        self.retry_delay_s = retry_delay_s
        self.cancel_grace_s = cancel_grace_s
        self.survey_budget_s = survey_budget_s
        self.log = log
        self.final_retry_delay_s = final_retry_delay_s
        self.near_dist = near_dist
        self.yaw_tol_deg = yaw_tol_deg
        self.clear_costmaps = clear_costmaps
        self.fix_spin_timeout_s = fix_spin_timeout_s
        self.index = -1
        self.finished = False
        self.final_reached = False
        self.final_result = 'not_started'   # nav2_succeeded | position_ok | position_ok_heading_fixed
        #                                     | position_ok_heading_unfixed | failed | aborted
        self.final_position_ok = None
        self.final_yaw_error_deg = None
        self.final_attempts = []           # [{attempt, t, reason, dist_m}]
        self.records = []
        self.t_start = None
        self._phase = 'next'               # next | task | cancelling | waiting | retry_delay | fix_heading
        self._task = None
        self._attempt = 0
        self._t_phase = 0.0
        self._t_final = None
        self._skip_group = None
        self._fix_cancel_t = None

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
        if self.current is not None and self.current.final:
            self.final_result = 'aborted'
        self.finished = True

    def final_info(self):
        return {'final_reached': self.final_reached, 'final_result': self.final_result,
                'final_position_ok': self.final_position_ok,
                'final_yaw_error_deg': self.final_yaw_error_deg,
                'final_attempts': self.final_attempts}

    def tick(self, now):
        if self.finished:
            return
        if self._phase == 'next':
            self._next_item(now)
            return
        it = self.current
        if self._phase == 'task':
            deadline = (self._t_final + it.timeout_s) if it.final else (self._t_phase + it.timeout_s)
            if self._task.state == SUCCEEDED:
                self._done(now)
            elif self._task.state == FAILED:
                self._failed(now, self._task.reason or 'failed')
            elif now > deadline:
                self.log('item %d %s: timeout, cancelling' % (self.index, it.describe()))
                self._task.cancel()
                self._phase, self._t_phase = 'cancelling', now
        elif self._phase == 'cancelling':
            if self._task.state != RUNNING or now - self._t_phase > self.cancel_grace_s:
                self._failed(now, 'timeout')
        elif self._phase == 'waiting':
            if now - self._t_phase >= it.seconds:
                self._done(now)
        elif self._phase == 'retry_delay':
            delay = self.final_retry_delay_s if it.final else self.retry_delay_s
            if now - self._t_phase >= delay:
                self._launch(now)
        elif self._phase == 'fix_heading':
            if self._task.state == SUCCEEDED:
                self._finish_final(now, 'position_ok_heading_fixed')
            elif self._task.state == FAILED:
                self._finish_final(now, 'position_ok_heading_unfixed')
            elif now - self._t_phase > self.fix_spin_timeout_s:
                self._task.cancel()
                self._finish_final(now, 'position_ok_heading_unfixed')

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
        if self.items[self.index].final:
            self._t_final = now
        self._launch(now)

    def _launch(self, now):
        it = self.current
        if it.final and self._attempt >= 1 and self.clear_costmaps:
            clear = getattr(self.backend, 'clear_costmaps', None)
            if clear:
                clear()
        self._attempt += 1
        self.log('item %d/%d %s attempt %d' % (self.index + 1, len(self.items), it.describe(), self._attempt))
        if it.type == 'wait':
            self._phase, self._t_phase = 'waiting', now
            return
        self._task = self.backend.navigate(it) if it.type == 'goto' else self.backend.spin(it)
        self._phase, self._t_phase = 'task', now

    def _pose_error(self):
        """(distance m, yaw error rad) of the robot to the final goal, or None."""
        pose = getattr(self.backend, 'pose', lambda: None)()
        it = self.current
        if pose is None or it is None:
            return None
        return math.hypot(pose[0] - it.x, pose[1] - it.y), wrap(it.yaw - pose[2])

    def _done(self, now):
        it = self.current
        self._record('ok', now, '')
        if it.final:
            self._set_final_error()
            self.final_result = 'nav2_succeeded'
            self.final_reached = True
            self.finished = True
        self._phase = 'next'
        self._task = None

    def _set_final_error(self):
        e = self._pose_error()
        if e is not None:
            self.final_position_ok = e[0] <= self.near_dist
            self.final_yaw_error_deg = round(math.degrees(e[1]), 1)

    def _failed(self, now, reason):
        it = self.current
        self.log('item %d %s failed: %s' % (self.index, it.describe(), reason))
        if it.final:
            return self._final_failed(now, reason)
        if self._attempt <= it.retries:
            self._phase, self._t_phase = 'retry_delay', now
            return
        self._record('skipped', now, reason)
        if it.type == 'spin':
            self._skip_group = it.group
        self._phase = 'next'
        self._task = None

    def _final_failed(self, now, reason):
        it = self.current
        e = self._pose_error()
        self.final_attempts.append({'attempt': self._attempt, 't': round(self.elapsed(now), 1),
                                    'reason': reason,
                                    'dist_m': None if e is None else round(e[0], 2)})
        if e is not None and e[0] <= self.near_dist:
            self.log('final goal %s but robot is %.2f m from it: position reached' % (reason, e[0]))
            if abs(math.degrees(e[1])) > self.yaw_tol_deg:
                from go1_mission.route import Item
                spin = Item('spin', 'final_heading', angle=e[1], timeout_s=self.fix_spin_timeout_s)
                self.log('fixing heading: spin %.1f deg' % math.degrees(e[1]))
                self._task = self.backend.spin(spin)
                self._phase, self._t_phase = 'fix_heading', now
            else:
                self._finish_final(now, 'position_ok')
            return
        remaining = self._t_final + it.timeout_s - now
        if remaining > self.final_retry_delay_s + 1.0:
            self._phase, self._t_phase = 'retry_delay', now
            return
        self._record('failed', now, reason)
        self._set_final_error()
        self.final_result = 'failed'
        self.finished = True

    def _finish_final(self, now, result):
        self._record('position_fix' if result != 'failed' else 'failed', now, result)
        self._set_final_error()
        self.final_result = result
        self.final_reached = True
        self.finished = True
        self._phase = 'next'

    def _record(self, result, now, reason):
        it = self.current
        if it is None:
            return
        self.records.append({'index': self.index, 'name': it.name, 'type': it.type,
                             'desc': it.describe(), 'result': result, 'attempts': self._attempt,
                             'reason': reason, 'elapsed_s': round(self.elapsed(now), 2)})
