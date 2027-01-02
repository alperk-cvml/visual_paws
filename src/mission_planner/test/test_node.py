"""The node against a small stand-in for Nav2's navigate_to_pose server.

The stand-in walks the robot's TF straight to each goal. Skipped
automatically outside a ROS environment (no rclpy on the host).
"""

import json
import math
import signal
import subprocess
import sys
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')

from action_msgs.msg import GoalStatus                       # noqa: E402
from geometry_msgs.msg import TransformStamped               # noqa: E402
from nav2_msgs.action import NavigateToPose                  # noqa: E402
from rclpy.action import ActionServer, CancelResponse        # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup     # noqa: E402
from rclpy.executors import (                                # noqa: E402
    MultiThreadedExecutor, SingleThreadedExecutor)
from rclpy.node import Node                                  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile           # noqa: E402
from std_msgs.msg import String                              # noqa: E402
from tf2_ros import TransformBroadcaster                     # noqa: E402

from mission_planner.planner_node import PlannerNode         # noqa: E402

LATCHED = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SPEED = 1.5             # m/s; the planner looks at the position five times a second
WINDOW = 7.5            # m: Nav2 fails goals beyond its costmap


class FakeNav2(Node):
    """Walks straight to the goal; a new goal replaces the old one."""

    def __init__(self):
        super().__init__('fake_nav2')
        self.here = [0.0, 0.0]
        self.goals, self.stood_at, self.ended = [], [], []
        self.broken = set()             # goals that fail with error 208
        self.false_arrivals = set()     # goals reported reached at once, one time
        self._newest = 0
        self._tf = TransformBroadcaster(self)
        self.create_timer(0.02, self._publish)
        self.server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', self._walk,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

    def _publish(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'base_link'
        t.transform.translation.x, t.transform.translation.y = self.here
        t.transform.rotation.w = 1.0
        self._tf.sendTransform(t)

    def _walk(self, handle):
        self._newest += 1
        number = self._newest
        target = handle.request.pose.pose.position
        goal = round(target.x, 1), round(target.y, 1)
        self.goals.append(goal)
        result = NavigateToPose.Result()
        while True:
            left = math.dist(self.here, goal)
            if handle.is_cancel_requested:
                handle.canceled()
                break
            if number != self._newest:
                handle.abort()
                break
            if goal in self.broken or left > WINDOW:
                result.error_code = 208 if goal in self.broken else 204
                handle.abort()
                break
            if goal in self.false_arrivals:
                self.false_arrivals.remove(goal)
                handle.succeed()
                break
            if left < 0.05:
                self.stood_at.append(goal)
                handle.succeed()
                break
            step = min(1.0, SPEED * 0.01 / left)
            self.here = [a + step * (b - a) for a, b in zip(self.here, goal)]
            time.sleep(0.01)
        self.ended.append(handle.status)
        return result


class Bench:
    """The stand-in, and the planner in this process or in one of its own."""

    def __init__(self, own_process=False):
        self.nav2 = FakeNav2()
        self.executors = [MultiThreadedExecutor(4)]
        self.executors[0].add_node(self.nav2)
        if own_process:
            self.process = subprocess.Popen(
                [sys.executable, '-m', 'mission_planner.planner_node'])
        else:
            self.planner = PlannerNode()
            self.executors.append(SingleThreadedExecutor())
            self.executors[1].add_node(self.planner)
        self.threads = [threading.Thread(target=e.spin, daemon=True) for e in self.executors]
        for thread in self.threads:
            thread.start()
        self.states = []
        self.nav2.create_subscription(
            String, '/mission/state', lambda m: self.states.append(json.loads(m.data)), LATCHED)
        self.command = self.nav2.create_publisher(String, '/mission/command', 10)
        until(lambda: self.command.get_subscription_count() and self.states, 20.0)

        def connected():            # both ways: an empty command is refused
            self.send('')
            time.sleep(0.05)
            return self.states[-1]['state'] == 'refused'
        until(connected)
        time.sleep(0.2)
        self.states.clear()

    def send(self, command):
        self.command.publish(String(
            data=command if isinstance(command, str) else json.dumps(command)))

    def end(self):
        until(lambda: self.states and self.states[-1]['state'] == 'done', 30.0)
        return self.states[-1]['outcome'], self.states[-1]['text']


def until(condition, seconds=10.0):
    end = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < end, 'it did not happen in time'
        time.sleep(0.01)


@pytest.fixture
def bench(request):
    rclpy.init()
    bench = Bench(own_process=getattr(request, 'param', False))
    yield bench
    if hasattr(bench, 'process'):
        bench.process.kill()
    for executor, thread in zip(bench.executors, bench.threads):
        nodes = executor.get_nodes()
        executor.shutdown(timeout_sec=5.0)      # does not wait for the thread, and one
        thread.join(5.0)                        # left over can abort Python at its exit
        assert not thread.is_alive()
        for node in nodes:
            node.destroy_node()
    rclpy.shutdown()


def test_there_and_back_with_a_leg_beyond_nav2s_reach(bench, monkeypatch):
    monkeypatch.setattr(sys.modules[__name__], 'WINDOW', 6.5)
    route = [[1, 0], [2, 0], [9, 0], [2, 0], [1, 0]]
    bench.send({'name': 'walk', 'tasks': [{'route': route}]})
    assert bench.end() == ('succeeded', 'all 5 goals reached')
    nav2 = bench.nav2
    assert nav2.stood_at == [(1.0, 0.0)]            # passed the others without a stop
    assert nav2.goals == [(1, 0), (2, 0), (5.5, 0), (9, 0), (5.5, 0), (2, 0), (1, 0)]
    assert all(g['status'] == 'reached' for g in bench.states[-1]['goals'])


def test_patrol_wait_and_return(bench):
    bench.send({'tasks': [{'patrol': [[2, 0], [2, 2]], 'laps': 2}, {'wait': 0.5},
                          {'return': 'start'}]})
    until(lambda: bench.states and bench.states[-1]['text'] == 'wait 0.5 s')
    began = time.monotonic()
    assert bench.end()[0] == 'succeeded'
    assert time.monotonic() - began > 0.5
    assert bench.nav2.goals == [(2, 0), (2, 2), (2, 0), (2, 2), (2, 0), (0, 0)]
    assert bench.nav2.stood_at == [(2, 0), (0, 0)]


def test_nav2_reports_a_goal_reached_that_the_robot_is_not_at(bench):
    bench.nav2.false_arrivals = {(2.0, 2.0)}
    bench.send({'tasks': [{'route': [[2, 0], [2, 2]]}], 'retries': 0})
    assert bench.end() == ('succeeded', 'all 2 goals reached')
    assert bench.nav2.stood_at == [(2, 2)]
    assert bench.nav2.goals == [(2, 0), (2, 2), (2, 2)]
    again = [s['text'] for s in bench.states if 'again' in s['text']]
    assert len(again) == 1 and again[0].startswith('route 2, again: Nav2 stopped 2.')


def test_a_failing_goal_is_tried_twice_and_skipped(bench):
    bench.nav2.broken = {(2.0, 0.0)}
    bench.send({'tasks': [{'route': [[2, 0], [2, 2]]}]})
    assert bench.end() == ('partial', '1 of 2 goals reached, 1 skipped')
    assert bench.nav2.goals == [(2, 0), (2, 0), (2, 2)]


def test_abort_says_why(bench):
    bench.nav2.broken = {(2.0, 0.0)}
    bench.send({'tasks': [{'route': [[2, 0], [2, 2]]}], 'on_failure': 'abort', 'retries': 0})
    assert bench.end() == ('nav_failed', 'route 1: Nav2 error 208')
    assert bench.nav2.goals == [(2, 0)]


def test_stop_stops_the_robot_and_the_next_mission_runs(bench):
    bench.send({'tasks': [{'goto': [5, 0]}]})
    until(lambda: bench.nav2.here[0] > 0.5)
    bench.send({'name': 'second', 'tasks': [{'wait': 1}]})
    until(lambda: 'is running, send stop first' in bench.states[-1]['text'])
    bench.send('stop')
    until(lambda: bench.states[-1]['state'] == 'done')
    assert bench.end() == ('canceled', 'stopped by the operator')
    until(lambda: bench.nav2.ended == [GoalStatus.STATUS_CANCELED])
    here = list(bench.nav2.here)
    bench.states.clear()
    bench.send({'tasks': [{'wait': 0.3}]})
    until(lambda: bench.states)
    assert bench.end()[0] == 'succeeded'
    assert bench.nav2.here == here


def test_a_bad_command_is_refused_with_a_sentence(bench):
    for command, why in ((['x'], 'JSON object'), ('go home', 'Expecting value'),
                         ({'tasks': [{'fly': 1}]}, 'exactly one kind')):
        bench.send(command)
        until(lambda: bench.states and bench.states[-1]['state'] == 'refused'
              and why in bench.states[-1]['text'])
    assert bench.nav2.goals == []


def test_without_a_mission_there_is_no_timer_and_no_tf(bench):
    def idle():
        return not list(bench.planner.timers) and not any(
            s.topic_name == '/tf' for s in bench.planner.subscriptions)
    assert idle()
    bench.send({'tasks': [{'wait': 0.5}]})
    until(lambda: bench.states and bench.states[-1]['state'] == 'running')
    assert not idle()
    assert bench.end()[0] == 'succeeded'
    until(idle)


@pytest.mark.parametrize('bench', [True], indirect=True)
@pytest.mark.parametrize('ending', [signal.SIGINT, signal.SIGTERM])
def test_ending_the_program_stops_the_robot(bench, ending):
    bench.send({'tasks': [{'goto': [7, 0]}]})
    until(lambda: bench.nav2.here[0] > 0.5)
    bench.process.send_signal(ending)
    until(lambda: bench.nav2.ended == [GoalStatus.STATUS_CANCELED], 3.0)
    assert bench.process.wait(5) == 0
    here = list(bench.nav2.here)
    time.sleep(0.3)
    assert bench.nav2.here == here and here[0] < 6
    assert bench.end() == ('canceled', 'the mission planner was ended')


@pytest.mark.parametrize('bench', [True], indirect=True)
def test_the_program_ends_at_once_without_a_mission(bench):
    bench.process.terminate()
    assert bench.process.wait(3) == 0
