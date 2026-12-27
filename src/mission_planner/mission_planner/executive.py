"""Carrying out a plan: one goal at a time, with retries, skips and a verdict.

Pure python, host-testable. The node feeds it what happens (Nav2 reached the
goal, aborted or rejected it; a wait ran out) and does what it returns:

  ('send', goal)             send this goal to Nav2
  ('wait', seconds)          stand still this long, then call ``reached``
  ('done', outcome, reason)  the mission is over

A goal without a heading that the robot already stands on (within its
tolerance) is reached without asking Nav2. A failed goal is retried ``retries`` times; after
that the mission's ``on_failure`` decides: ``skip`` goes on with the next
goal, ``abort`` ends the mission. A via point is only a stepping stone, so
a failed one is always skipped. The verdict:

  succeeded        every goal (not counting via points) reached
  partial          the mission went to its end, but skipped some goals
  nav_failed       no goal reached, or one failed with on_failure abort
  canceled         stopped from outside
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class Executive:
    goals: list
    retries: int = 1
    on_failure: str = 'skip'
    index: int = 0
    attempts: int = 0                    # at the current goal
    resent: bool = False                 # the current goal, after a false arrival
    error: str = ''                      # why the current goal is sent again
    statuses: list = field(default_factory=list)
    outcome: str | None = None
    reason: str = ''

    def __post_init__(self) -> None:
        self.statuses = ['pending'] * len(self.goals)

    @property
    def current(self):
        return self.goals[self.index] if self.outcome is None and self.index < len(self.goals) else None

    @property
    def passing(self) -> bool:
        """May the current goal count as reached within its tolerance, without
        waiting for Nav2 to settle on it? A via point, or a goal with no
        heading that another (non-wait) goal follows."""
        nxt = self.goals[self.index + 1] if self.index + 1 < len(self.goals) else None
        return self.current.kind == 'via' or (
            self.current.yaw is None and nxt is not None and nxt.kind != 'wait')

    def begin(self, pose) -> tuple:
        """The next action; ``pose`` is (x, y) of the robot."""
        while g := self.current:
            self.statuses[self.index] = 'active'
            if g.kind == 'wait':
                return ('wait', g.seconds)
            if g.yaw is not None or math.dist((g.x, g.y), pose[:2]) > g.tolerance:
                self.attempts += 1
                return ('send', g)
            self._leave('reached')     # already there
        places = [s for s, g in zip(self.statuses, self.goals) if g.kind == 'goal']
        n, total = places.count('skipped'), len(places)
        if not n:
            return self.end('succeeded', f'all {total} goals reached')
        return self.end('partial' if n < total else 'nav_failed',
                        f'{total - n} of {total} goals reached, {n} skipped')

    def reached(self, pose) -> tuple:
        """Nav2 reports the current goal reached, or its wait is over.

        Nav2 plans once a second. When a goal replaces another one just before
        the robot arrives there, Nav2 can report the new one reached while the
        robot stands at the old one. So the place is checked, and the goal is
        sent once more without counting as a retry.
        """
        g = self.current
        away = math.dist((g.x, g.y), pose[:2])
        if g.kind == 'wait' or away <= g.tolerance:
            self._leave('reached')
            return self.begin(pose)
        if not self.resent:
            self.resent, self.attempts = True, self.attempts - 1
        return self.failed(pose, f'Nav2 stopped {away:.1f} m away')

    def failed(self, pose, error: str) -> tuple:
        """Nav2 aborted or refused the current goal."""
        g, self.error = self.current, error
        if self.attempts > self.retries:
            if g.kind != 'via' and self.on_failure == 'abort':
                self.statuses[self.index] = 'failed'
                return self.end('nav_failed', f'{g.label}: {error}')
            self._leave('skipped')
        return self.begin(pose)

    def end(self, outcome: str, reason: str) -> tuple:
        self.outcome, self.reason = outcome, reason
        return ('done', outcome, reason)

    def _leave(self, status: str) -> None:
        self.statuses[self.index] = status
        self.index, self.attempts, self.resent, self.error = self.index + 1, 0, False, ''
