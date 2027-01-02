"""Mission planner: missions in, Nav2 goals out, one at a time.

Command (std_msgs/String on ``/mission/command``), JSON — see ``spec.py`` for
the mission language — or the word ``stop``. From a shell:

  ros2 topic pub --once /mission/command std_msgs/msg/String \\
    "{data: '{\\"tasks\\": [{\\"patrol\\": [[2, 0], [5, 0], [5, 3]], \\"laps\\": 2}]}'}"

It waits for its pose (TF ``goal_frame`` → ``robot_frame``) and Nav2's
``navigate_to_pose`` action, plans the goals (``planning.py``), then sends
them one by one (``executive.py``). Nav2 plans each leg and its MPPI
controller avoids obstacles on the costmaps; this node never publishes
``/cmd_vel``. A via point, or a goal without a heading that another goal
follows, counts as reached once the robot is within its tolerance: the next
goal is sent at once instead of stopping there.

Publishes ``/mission/state`` (JSON, latched, on every change): the goals with
their status, the current one, the verdict.

Without a mission the node costs nothing: its timer and its TF listener exist
only while one runs.
"""

from __future__ import annotations

import json
import math
import os
import signal
import threading

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .executive import Executive
from .planning import plan
from .spec import SpecError, parse_mission


class PlannerNode(Node):

    def __init__(self, **kwargs) -> None:
        super().__init__('mission_planner', **kwargs)
        def param(name, default):
            return self.declare_parameter(name, default).value
        self._goal_frame = param('goal_frame', 'map')
        self._robot_frame = param('robot_frame', 'base_link')
        self._max_leg = param('max_leg', 5.0)               # m; Nav2's window is 15 m
        self._via_tolerance = param('via_tolerance', 0.75)  # m
        self._server_timeout = param('server_timeout', 60.0)    # s for Nav2 and the pose

        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._state_pub = self.create_publisher(
            String, '/mission/state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/mission/command', self._on_command, 10)
        self._mission = self._exec = self._handle = self._timer = self._tf_listener = None
        self._until = 0.0           # end of a wait, or of the patience with Nav2
        self._token = None          # of the goal under way; answers to older ones are ignored
        self._here = None           # last known (x, y, yaw)
        self._publish_state('idle')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _pose(self):
        """(x, y, yaw) of the robot in the goal frame, or None."""
        try:
            t = self._tf.lookup_transform(self._goal_frame, self._robot_frame, Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    # ── a mission begins and ends ────────────────────────────────────────
    def _on_command(self, msg: String) -> None:
        if msg.data.strip().lower() == 'stop':
            self.stop('stopped by the operator')
            return
        try:
            if self._mission is not None:
                raise SpecError(f'{self._mission.name} is running, send stop first')
            self._mission = parse_mission(json.loads(msg.data))
        except ValueError as exc:       # JSONDecodeError and SpecError are ValueErrors
            self.get_logger().error(f'mission refused: {exc}')
            self._publish_state('refused' if self._mission is None else 'running', str(exc))
            return
        self._until = self._now() + self._server_timeout
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._timer = self.create_timer(0.2, self._tick)
        self._publish_state('waiting', 'for Nav2 and the robot pose')

    def stop(self, why: str) -> bool:
        """End the mission and cancel its goal; False when none is running."""
        if self._mission is None:
            return False
        self._finish('canceled', why)
        return True

    def _finish(self, outcome: str, reason: str) -> None:
        self._drop_goal()
        self.destroy_timer(self._timer)
        self._tf_listener.unregister()
        if self._exec is not None:
            self._exec.end(outcome, reason)
        self._publish_state('done', reason, outcome)
        self._mission = self._exec = None

    def _tick(self) -> None:
        pose, now, ex = self._pose(), self._now(), self._exec
        self._here = pose or self._here
        if ex is None:
            if pose is not None and self._client.server_is_ready():
                goals = plan(self._mission, pose, self._max_leg, self._via_tolerance)
                self._exec = Executive(goals, self._mission.retries, self._mission.on_failure)
                self._act(self._exec.begin(pose))
            elif now > self._until:
                self._finish('stack_not_ready', 'no navigate_to_pose action server' if pose
                             else f'no TF {self._goal_frame} → {self._robot_frame}')
        elif ex.current.kind == 'wait':
            if now >= self._until:
                self._act(ex.reached(self._here))
        elif self._handle and ex.passing and math.dist(
                self._here[:2], (ex.current.x, ex.current.y)) <= ex.current.tolerance:
            self._act(ex.reached(self._here))

    # ── one goal at a time ───────────────────────────────────────────────
    def _act(self, action) -> None:
        if action[0] == 'done':
            self._finish(*action[1:])
            return
        if action[0] == 'wait':
            self._drop_goal()
            self._until = self._now() + action[1]
        else:
            self._send(action[1])
        ex = self._exec
        self._publish_state('running', ex.current.label + (f', again: {ex.error}' if ex.error else ''))

    def _send(self, goal) -> None:
        """A goal sent while another is under way replaces it without a stop."""
        yaw = goal.yaw
        if yaw is None:
            yaw = math.atan2(goal.y - self._here[1], goal.x - self._here[0])
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = self._goal_frame
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(goal.x), float(goal.y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        token = self._token = object()
        self._handle = None
        self._client.send_goal_async(msg).add_done_callback(
            lambda f: self._on_answer(token, f.result()))

    def _drop_goal(self) -> None:
        self._token = None
        if self._handle:
            self._handle.cancel_goal_async()
            self._handle = None

    def _on_answer(self, token, handle) -> None:
        if token is not self._token:
            if handle.accepted and self._token is None:
                handle.cancel_goal_async()      # the mission has ended meanwhile
        elif handle.accepted:
            self._handle = handle
            handle.get_result_async().add_done_callback(
                lambda f: self._on_result(token, f.result()))
        else:
            self._act(self._exec.failed(self._here, 'Nav2 refused the goal'))

    def _on_result(self, token, answer) -> None:
        if token is not self._token:
            return                              # a goal already moved past
        self._handle = None
        self._here = self._pose() or self._here
        if answer.status == GoalStatus.STATUS_SUCCEEDED:
            self._act(self._exec.reached(self._here))
        else:
            self._act(self._exec.failed(
                self._here, f'Nav2 error {answer.result.error_code} {answer.result.error_msg}'.strip()))

    def _publish_state(self, state: str, text: str = '', outcome: str | None = None) -> None:
        ex = self._exec
        self._state_pub.publish(String(data=json.dumps({
            'name': self._mission and self._mission.name, 'state': state, 'text': text,
            'outcome': outcome, 'index': ex and ex.index,
            'goals': ex and [{**g.to_dict(), 'status': s} for g, s in zip(ex.goals, ex.statuses)]})))
        self.get_logger().info(f'{outcome or state}: {text}')


def main(args=None) -> None:
    # rclpy's own signal handling would cut the connection to Nav2 before the
    # goal can be cancelled, and the robot would walk on. So Ctrl-C and SIGTERM
    # only write to a pipe, and a thread that reads it ends the spinning.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node, ended = PlannerNode(), Future()
    read, write = os.pipe()
    os.set_blocking(write, False)
    signal.set_wakeup_fd(write)
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: None)
    threading.Thread(target=lambda: ended.set_result(os.read(read, 1)), daemon=True).start()
    try:
        rclpy.spin_until_future_complete(node, ended)
    finally:                    # also after an error in this node
        if node.stop('the mission planner was ended'):
            rclpy.spin_until_future_complete(node, Future(), timeout_sec=1.0)   # lets the cancel out
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
