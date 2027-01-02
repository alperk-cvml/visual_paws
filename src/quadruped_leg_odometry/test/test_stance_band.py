"""Feet that hop after landing are low but do not stand. Skipped outside ROS."""

import math

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.time import Time                          # noqa: E402
from sensor_msgs.msg import Imu, JointState          # noqa: E402

from quadruped_kinematics import hip_origin, leg_ik  # noqa: E402
from quadruped_leg_odometry.kinematics import JOINT_NAMES, LEG_SIGNS, LEGS     # noqa: E402
from quadruped_leg_odometry.leg_odometry_node import LegOdometryNode           # noqa: E402

# The trot of Gazebo, simplified: the feet lift by 16 mm, and after landing they hop
# by 4 mm, during which they move with the body.
PERIOD, HOP, LIFT_OFF = 0.4, 0.25, 0.75    # s, then shares of the cycle
SPEED, RATE, SECONDS = 0.2, 200, 8


def _foot(leg, t, stone):
    """Foot in base_link."""
    phase = (t / PERIOD + (0.0 if leg in ('FL', 'RR') else 0.5)) % 1.0
    half = SPEED * PERIOD * (LIFT_OFF - HOP) / 2
    if phase < HOP:
        x, z = half, 0.004 * math.sin(math.pi * phase / HOP)
    elif phase < LIFT_OFF:
        x, z = half - SPEED * PERIOD * (phase - HOP), 0.0
    else:
        s = math.pi * (phase - LIFT_OFF) / (1.0 - LIFT_OFF)
        x, z = -half * math.cos(s), 0.016 * math.sin(s) ** 2
    return np.array([LEG_SIGNS[leg][0] * 0.093 + x, LEG_SIGNS[leg][1] * 0.094,
                     -0.145 + z + (stone if leg == 'FL' else 0.0)])


@pytest.mark.parametrize('stone', [0.0, 0.02], ids=['flat', 'one foot always on a stone'])
def test_way_with_hopping_feet(stone):
    rclpy.init()
    try:
        node = LegOdometryNode()
        node._imu_cb(Imu())        # level: the default orientation is the identity
        for i in range(SECONDS * RATE + 1):
            joints = JointState()
            joints.header.stamp = Time(nanoseconds=10**9 + i * 10**9 // RATE).to_msg()
            for leg in LEGS:
                foot = _foot(leg, i / RATE, stone) - hip_origin(leg)
                joints.name.extend(JOINT_NAMES[leg])
                joints.position.extend(leg_ik(foot, LEG_SIGNS[leg][1]))
            node._joint_cb(joints)
        way = node._pos[0]
    finally:
        rclpy.shutdown()
    assert way == pytest.approx(SPEED * SECONDS, rel=0.05)
