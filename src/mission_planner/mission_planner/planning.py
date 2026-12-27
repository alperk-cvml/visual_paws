"""From a mission's tasks to the goals Nav2 is given, one after the other.

Pure python, host-testable.

1. **Places are resolved**: ``start`` is where the robot stood when the
   mission began.
2. **Each task becomes stops**: a route in order, a patrol lap by lap, a
   wait where the robot will be.
3. **Long legs get via points.** Nav2 plans inside a rolling costmap window
   and refuses a goal beyond it. A leg longer than ``max_leg`` is split
   along the straight line.

Every goal is reached by Nav2: its global planner and the MPPI local
controller avoid what the costmaps hold. This module never steers.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

from .spec import Mission, Task


@dataclass
class Goal:
    x: float
    y: float
    yaw: float | None
    tolerance: float
    kind: str = 'goal'            # goal | via | wait
    label: str = ''
    seconds: float = 0.0          # wait only

    to_dict = asdict


def split_segment(a, b, max_leg: float) -> list[tuple]:
    """Points strictly between a and b so no piece is longer than ``max_leg``."""
    n = int(math.ceil(math.dist(a, b) / max_leg - 1e-9))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n)]


def _stops(task: Task, start, tolerance: float) -> list[Goal]:
    pts = [start if p.name == 'start' else (p.x, p.y, p.yaw) for p in task.places]
    if task.kind == 'wait':
        return [Goal(0.0, 0.0, None, tolerance, 'wait', f'wait {task.seconds:g} s', task.seconds)]
    if task.kind != 'patrol':
        return [Goal(*p, tolerance, label=f'{task.kind} {k + 1}') for k, p in enumerate(pts)]
    laps = [Goal(*p, tolerance, label=f'lap {lap + 1}, place {k + 1}')
            for lap in range(task.laps) for k, p in enumerate(pts)]
    return laps + [Goal(*pts[0], tolerance, label='loop closed')]


def plan(mission: Mission, start, max_leg: float = 5.0, via_tolerance: float = 0.75) -> list[Goal]:
    """The goals of a mission, in order; ``start`` is (x, y, yaw) of the robot."""
    goals: list[Goal] = []
    prev = tuple(start[:2])
    for g in (g for task in mission.tasks for g in _stops(task, start, mission.tolerance)):
        if g.kind == 'wait':
            g.x, g.y = prev
        for x, y in split_segment(prev, (g.x, g.y), max_leg):
            goals.append(Goal(x, y, None, max(via_tolerance, g.tolerance), 'via', f'via → {g.label}'))
        goals.append(g)
        prev = (g.x, g.y)
    return goals
