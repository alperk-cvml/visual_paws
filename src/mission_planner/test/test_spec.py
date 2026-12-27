"""The mission language: what parses, what is refused and why."""

import pytest

from mission_planner.spec import (
    KINDS, Mission, Place, SpecError, parse_mission, parse_place, parse_task)


def test_places():
    assert parse_place([1, 2], 'p') == Place(1.0, 2.0)
    assert parse_place([1, 2, 0.5], 'p') == Place(1.0, 2.0, 0.5)
    assert parse_place('start', 'p') == Place(name='start')


@pytest.mark.parametrize('bad, msg', [
    ([1], 'a place is'), ([1, 2, 3, 4], 'a place is'), (3, 'a place is'),
    ('dock', 'a place is'), ({'x': 1, 'y': 2}, 'a place is'),
    ([float('nan'), 0], 'number from'), ([1e5, 0], 'number from'),
    ([True, 0], 'number from'), (['1', 0], 'number from'), ([0, 0, 90], 'yaw'),
])
def test_bad_places(bad, msg):
    with pytest.raises(SpecError, match=msg):
        parse_place(bad, 'p')


def test_every_kind_parses():
    parsed = [parse_task(t, i) for i, t in enumerate([
        {'goto': [1, 0]}, {'route': [[0, 0], [1, 1]]},
        {'patrol': [[0, 0], 'start'], 'laps': 3}, {'return': 'start'}, {'wait': 2.5}])]
    assert [t.kind for t in parsed] == list(KINDS)
    goto, route, patrol, back, wait = parsed
    assert goto.places == (Place(1.0, 0.0),)
    assert route.places == (Place(0.0, 0.0), Place(1.0, 1.0)) and route.laps == 1
    assert patrol.laps == 3 and patrol.places[1] == Place(name='start')
    assert back.places == (Place(name='start'),)
    assert wait.seconds == 2.5


@pytest.mark.parametrize('bad, msg', [
    ({'fly': 1}, 'exactly one kind'), ({'goto': [0, 0], 'wait': 1}, 'exactly one kind'),
    ('stop', 'exactly one kind'), ({'route': []}, 'list of places'),
    ({'route': [1, 2]}, r'\(route\)\[0\]: a place is'),
    ({'route': [[0, 0]], 'laps': 2}, "unknown keys \\['laps'\\]"),
    ({'patrol': [[0, 0]], 'laps': 0}, 'laps must be'),
    ({'patrol': [[0, 0]], 'laps': 1.5}, 'laps must be'),
    ({'wait': -1}, 'seconds must be'), ({'wait': '5'}, 'seconds must be'),
])
def test_bad_tasks_name_the_task(bad, msg):
    with pytest.raises(SpecError, match=msg) as error:
        parse_task(bad, 1)
    assert str(error.value).startswith('task 2')


def test_mission_defaults_and_keys():
    m = parse_mission({'tasks': [{'wait': 1}]})
    assert m == Mission('mission', m.tasks, tolerance=0.5, on_failure='skip', retries=1)
    m = parse_mission({'name': 'n', 'tasks': [{'wait': 1}], 'tolerance': 0.3,
                       'on_failure': 'abort', 'retries': 0})
    assert (m.name, m.tolerance, m.on_failure, m.retries) == ('n', 0.3, 'abort', 0)


@pytest.mark.parametrize('bad, msg', [
    ([], 'JSON object'), ({}, 'at least one task'), ({'tasks': []}, 'at least one task'),
    ({'tasks': [{'wait': 1}], 'speed': 1}, "unknown keys \\['speed'\\]"),
    ({'tasks': [{'wait': 1}], 'on_failure': 'home'}, 'on_failure is one of skip, abort'),
    ({'tasks': [{'wait': 1}], 'retries': 9}, 'retries must be'),
    ({'tasks': [{'wait': 1}], 'tolerance': 0.1}, 'tolerance must be from 0.3|number from 0.3'),
])
def test_bad_missions(bad, msg):
    with pytest.raises(SpecError, match=msg):
        parse_mission(bad)
