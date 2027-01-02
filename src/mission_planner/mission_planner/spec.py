"""The mission language: what a mission asks for, before any planning.

Pure python, no ROS and no numpy, so it is unit-testable on the host.

A mission is a name plus an ordered list of tasks. Each task is a dict with
exactly one *kind* key; its other keys are options of that kind:

  goto      {goto: <place>}                  one goal
  route     {route: [<place>, …]}            the places in this order
  patrol    {patrol: [<place>, …], laps: 2}  round the loop `laps` times,
            ending where the loop starts
  return    {return: start}                  back to where the mission started
  wait      {wait: 5}                        stand still for 5 s

A <place> is ``[x, y]`` or ``[x, y, yaw]`` in the map frame, metres and
radians, or ``start`` (where the mission began).

Mission-level keys: ``name``, ``tolerance`` (metres: how close counts as
there; Nav2 itself settles within 0.25 m), ``on_failure`` (``skip`` the goal or
``abort`` the mission once its retries are spent) and ``retries``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

KINDS = ('goto', 'route', 'patrol', 'return', 'wait')
ON_FAILURE = ('skip', 'abort')

MAX_LAPS = 20
MAX_WAIT_S = 600.0
MAX_COORD = 1e4


class SpecError(ValueError):
    """A mission that cannot be understood; the message says where and why."""


@dataclass(frozen=True)
class Place:
    """Coordinates, or a name to look up when the mission starts."""
    x: float | None = None
    y: float | None = None
    yaw: float | None = None
    name: str | None = None          # 'start'


@dataclass(frozen=True)
class Task:
    kind: str
    places: tuple = ()
    laps: int = 1
    seconds: float = 0.0


@dataclass
class Mission:
    name: str
    tasks: list = field(default_factory=list)
    tolerance: float = 0.5
    on_failure: str = 'skip'
    retries: int = 1


def _finite(v, what: str, lo: float, hi: float) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not lo <= v <= hi:
        raise SpecError(f'{what} must be a number from {lo:g} to {hi:g}, got {v!r}')
    return float(v)


def _int(v, what: str, lo: int, hi: int) -> int:
    if isinstance(v, bool) or not isinstance(v, int) or not lo <= v <= hi:
        raise SpecError(f'{what} must be a whole number from {lo} to {hi}, got {v!r}')
    return v


def _known(item: dict, keys: set, what: str) -> None:
    if unknown := set(item) - keys:
        raise SpecError(f'{what}: unknown keys {sorted(map(str, unknown))}')


def parse_place(item, what: str) -> Place:
    """One place: coordinates or ``start`` (see the module docstring)."""
    if item == 'start':
        return Place(name='start')
    if not isinstance(item, (list, tuple)) or len(item) not in (2, 3):
        raise SpecError(f'{what}: a place is [x, y], [x, y, yaw] or start, got {item!r}')
    x, y = (_finite(v, what, -MAX_COORD, MAX_COORD) for v in item[:2])
    return Place(x, y, _finite(item[2], f'{what}: yaw', -math.tau, math.tau)
                 if len(item) == 3 else None)


def parse_task(item, index: int) -> Task:
    what = f'task {index + 1}'
    kinds = [k for k in item if k in KINDS] if isinstance(item, dict) else []
    if len(kinds) != 1:
        raise SpecError(f'{what}: name exactly one kind ({", ".join(KINDS)}), got {item!r}')
    kind = kinds[0]
    what, v = f'{what} ({kind})', item[kind]
    _known(item, {kind, 'laps'} if kind == 'patrol' else {kind}, what)
    if kind == 'wait':
        return Task(kind, seconds=_finite(v, f'{what}: seconds', 0.0, MAX_WAIT_S))
    if kind in ('goto', 'return'):
        return Task(kind, (parse_place(v, what),))
    if not isinstance(v, (list, tuple)) or not v:
        raise SpecError(f'{what}: give a list of places, [[x, y], …]')
    return Task(kind, tuple(parse_place(p, f'{what}[{i}]') for i, p in enumerate(v)),
                laps=_int(item.get('laps', 1), f'{what}: laps', 1, MAX_LAPS))


def parse_mission(spec) -> Mission:
    """A mission from its dict (JSON command)."""
    if not isinstance(spec, dict):
        raise SpecError('a mission is a JSON object')
    _known(spec, {'name', 'tasks', 'tolerance', 'on_failure', 'retries'}, 'mission')
    items = spec.get('tasks')
    if not isinstance(items, list) or not items:
        raise SpecError('tasks: give at least one task')
    on_failure = spec.get('on_failure', 'skip')
    if on_failure not in ON_FAILURE:
        raise SpecError(f'on_failure is one of {", ".join(ON_FAILURE)}')
    return Mission(
        name=str(spec.get('name') or 'mission'),
        tasks=[parse_task(t, i) for i, t in enumerate(items)],
        tolerance=_finite(spec.get('tolerance', 0.5), 'tolerance', 0.3, 5.0),
        on_failure=on_failure,
        retries=_int(spec.get('retries', 1), 'retries', 0, 5))
