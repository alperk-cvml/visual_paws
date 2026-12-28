"""The robot stands up without a jump, and no command leaves the joint limits.

The ticks are called by hand on a made-up clock. Needs rclpy; skipped where
ROS is not sourced.
"""

import itertools
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

from quadruped_kinematics import JOINT_MAX, JOINT_MIN, JOINT_ORDER, stand_joint_angles  # noqa: E402
from quadruped_gait_controller.gait_node import GaitNode, State  # noqa: E402

STAND = stand_joint_angles(0.16)
SPRAWLED = np.array([0.3, 1.5, -2.6, -0.3, 1.5, -2.6, 0.5, -1.0, -1.2, -0.5, -1.0, -1.2])


class Robot(GaitNode):
    t = 0.0    # s; sim time reads 0 until the first /clock message arrives

    def __init__(self):
        super().__init__()
        self.sent = []
        self._pub.publish = lambda msg: self.sent.append(np.array(msg.data))

    def get_clock(self):
        return SimpleNamespace(now=lambda: Time(nanoseconds=round(self.t * 1e9)))

    def run(self, seconds, joints=None, cmd=None):
        for _ in range(round(seconds * 100)):
            self.t += 0.01
            if joints is not None:
                self._joint_cb(JointState(name=JOINT_ORDER, position=list(joints)))
            if cmd is not None:
                twist = Twist()
                twist.linear.x, twist.linear.y, twist.angular.z = cmd
                self._cmd_vel_cb(twist)
            self._tick()
        return np.array(self.sent)


@pytest.fixture
def robot(request):
    params = [f'{name}:={value}' for name, value in getattr(request, 'param', {}).items()]
    rclpy.init(args=['--ros-args', *(word for p in params for word in ('-p', p))])
    node = Robot()
    node.t = 100.0    # the simulation runs already
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_stands_up_from_the_measured_angles(robot):
    sent = robot.run(2.0, SPRAWLED)
    assert sent[0] == pytest.approx(SPRAWLED, abs=1e-3)
    assert np.abs(np.diff(sent, axis=0)).max() < 0.0191     # stand_up_speed at 100 Hz
    assert sent[-1] == pytest.approx(STAND)
    assert robot._state is State.STANDING


def test_a_standing_robot_does_not_move(robot):
    assert robot.run(2.0, STAND) == pytest.approx(np.tile(STAND, (200, 1)))


def test_starts_from_the_crouch_without_joint_states(robot):
    assert not len(robot.run(1.9))
    sent = robot.run(1.5)
    assert sent[0] == pytest.approx(stand_joint_angles(0.09), abs=1e-3)
    assert sent[-1] == pytest.approx(STAND)


@pytest.mark.parametrize('robot, clipped', [
    ({'gait_type': 'trot'}, False),
    ({'gait_type': 'trot', 'body_height': 0.12}, True),
], indirect=['robot'])
def test_commands_stay_inside_the_joint_limits(robot, clipped):
    robot.run(1.5, STAND)
    for cmd in itertools.product((-0.4, 0.4), (-0.25, 0.25), (-1.2, 1.2)):
        sent = robot.run(3.0, cmd=cmd)
    low, high = np.tile(JOINT_MIN, 4), np.tile(JOINT_MAX, 4)
    assert (sent >= low).all() and (sent <= high).all()
    assert ((sent == low) | (sent == high)).any() == clipped
