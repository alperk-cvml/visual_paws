"""Carrying out a plan: already there, passing, retries, skips, the verdict."""

from mission_planner.executive import Executive
from mission_planner.planning import Goal

FAR = (100.0, 100.0)


def goals(*kinds):
    return [Goal(float(i), 0.0, None, 0.5, k, f'g{i}', 2.0 if k == 'wait' else 0.0)
            for i, k in enumerate(kinds)]


def at(ex):
    """The robot on the current goal."""
    return ex.current.x, ex.current.y


def test_sends_each_goal_in_turn_and_succeeds():
    ex = Executive(goals('goal', 'goal'))
    assert ex.begin(FAR) == ('send', ex.goals[0])
    assert ex.statuses == ['active', 'pending']
    assert ex.reached(at(ex)) == ('send', ex.goals[1])
    assert ex.reached(at(ex)) == ('done', 'succeeded', 'all 2 goals reached')
    assert ex.current is None and ex.statuses == ['reached'] * 2


def test_a_goal_already_within_tolerance_does_not_hide_the_next():
    ex = Executive(goals('goal', 'goal', 'goal'))
    assert ex.begin((0.0, 0.0)) == ('send', ex.goals[1])
    assert ex.statuses[0] == 'reached'


def test_a_heading_is_never_already_there():
    ex = Executive([Goal(0.0, 0.0, 1.5, 0.5)])
    assert ex.begin((0.0, 0.0)) == ('send', ex.goals[0])


def test_a_false_arrival_is_sent_again_without_costing_a_retry():
    ex = Executive(goals('goal', 'goal'), retries=0, on_failure='abort')
    ex.begin(FAR)
    ex.reached(at(ex))                              # stands on goal 0, 1 m from goal 1
    assert ex.reached((0.0, 0.0)) == ('send', ex.goals[1])
    assert ex.statuses == ['reached', 'active'] and ex.error == 'Nav2 stopped 1.0 m away'
    assert ex.reached(at(ex))[1] == 'succeeded'


def test_nav2_that_always_stops_short_is_a_failure():
    ex = Executive(goals('goal'), retries=1, on_failure='abort')
    ex.begin(FAR)
    assert ex.reached((0.7, 0.0))[0] == 'send'      # the free one
    assert ex.reached((0.7, 0.0))[0] == 'send'      # the retry
    assert ex.reached((0.7, 0.0)) == ('done', 'nav_failed', 'g0: Nav2 stopped 0.7 m away')


def test_retry_then_skip():
    ex = Executive(goals('goal', 'goal'), retries=1, on_failure='skip')
    ex.begin(FAR)
    assert ex.failed(FAR, 'aborted') == ('send', ex.goals[0])
    assert ex.failed(FAR, 'aborted') == ('send', ex.goals[1])
    assert ex.failed(FAR, 'aborted') == ('send', ex.goals[1])      # tries of its own
    assert ex.reached(at(ex)) == ('done', 'partial', '1 of 2 goals reached, 1 skipped')
    assert ex.statuses == ['skipped', 'reached']


def test_nothing_reached_is_not_partial():
    ex = Executive(goals('via', 'goal', 'wait', 'goal'), retries=0, on_failure='skip')
    ex.begin(FAR)
    ex.failed(FAR, 'refused')               # the via point
    assert ex.failed(FAR, 'refused') == ('wait', 2.0)
    ex.reached(at(ex))                      # a wait is no place reached
    assert ex.failed(FAR, 'refused') == ('done', 'nav_failed', '0 of 2 goals reached, 2 skipped')


def test_abort():
    ex = Executive(goals('goal', 'goal'), retries=0, on_failure='abort')
    ex.begin(FAR)
    assert ex.failed(FAR, 'Nav2 error 208') == ('done', 'nav_failed', 'g0: Nav2 error 208')
    assert ex.statuses == ['failed', 'pending']


def test_a_failed_via_point_is_always_skipped():
    ex = Executive(goals('via', 'goal'), retries=0, on_failure='abort')
    ex.begin(FAR)
    assert ex.failed(FAR, 'aborted') == ('send', ex.goals[1])
    assert ex.reached(at(ex)) == ('done', 'succeeded', 'all 1 goals reached')


def test_wait():
    ex = Executive(goals('goal', 'wait', 'goal'))
    ex.begin(FAR)
    assert ex.reached((0.0, 0.0)) == ('wait', 2.0)
    assert ex.reached((0.0, 0.0)) == ('send', ex.goals[2])


def test_what_may_be_passed_without_stopping():
    ex = Executive([*goals('via', 'goal', 'goal', 'wait'), Goal(9.0, 0.0, 1.0, 0.5),
                    *goals('goal')])
    passing = []
    while ex.current:
        passing.append(ex.passing)
        ex.reached(at(ex))
    # via, goal before a goal, goal before a wait, the wait, a heading, the last
    assert passing == [True, True, False, True, False, False]
