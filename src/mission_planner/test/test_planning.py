"""From tasks to goals: the order of the stops, and via points on long legs."""

import math

import pytest

from mission_planner.planning import plan, split_segment
from mission_planner.spec import parse_mission

START = (0.0, 0.0, 0.3)
A, B, C, D = [1, 0], [4, 0], [4, 3], [1, 3]


def _plan(*tasks, **kwargs):
    return plan(parse_mission({'tasks': list(tasks)}), START, **kwargs)


def _at(goals):
    return [[g.x, g.y] for g in goals]


def test_there_and_back():
    assert _at(_plan({'route': [A, B, C, D, C, B, A]})) == [A, B, C, D, C, B, A]


def test_patrol_goes_round_and_closes_the_loop():
    goals = _plan({'patrol': [A, B, C], 'laps': 2})
    assert _at(goals) == [A, B, C, A, B, C, A]
    assert [g.label for g in goals][2:4] == ['lap 1, place 3', 'lap 2, place 1']
    assert goals[-1].label == 'loop closed'


def test_wait_stays_where_the_robot_will_be_and_return_goes_to_the_start():
    goals = _plan({'goto': A}, {'wait': 5}, {'return': 'start'})
    assert [(g.kind, g.x, g.y, g.seconds) for g in goals] == [
        ('goal', 1, 0, 0), ('wait', 1, 0, 5), ('goal', 0, 0, 0)]
    assert goals[-1].yaw == 0.3             # as it stood
    assert _at(_plan({'wait': 1})) == [[0, 0]]


def test_long_leg_gets_via_points():
    goals = _plan({'route': [A, [16, 0, 1.5]]}, max_leg=5.0)
    assert [(g.kind, g.x) for g in goals] == [
        ('goal', 1), ('via', 6), ('via', 11), ('goal', 16)]
    assert goals[1].yaw is None and goals[-1].yaw == 1.5
    assert goals[1].tolerance == 0.75 and goals[-1].tolerance == 0.5


def test_the_first_leg_is_split_too():
    assert [g.kind for g in _plan({'goto': [12, 0]})] == ['via', 'via', 'goal']


@pytest.mark.parametrize('d, pieces', [(0, 0), (4.9, 1), (5, 1), (5.1, 2), (10, 2), (23, 5)])
def test_split_segment(d, pieces):
    points = split_segment((1, 1), (1, 1 + d), 5.0)
    assert len(points) == max(0, pieces - 1)
    line = [(1, 1), *points, (1, 1 + d)]
    assert all(math.dist(a, b) <= 5.0 + 1e-9 for a, b in zip(line, line[1:]))
