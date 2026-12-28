"""The odometry keeps going when a servo driver reports no usable velocities.

The body moves over four standing feet, so every foot tells its true speed.
Skipped outside a ROS environment (no rclpy on the host).
"""

import math

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.time import Time                  # noqa: E402
from sensor_msgs.msg import Imu, JointState  # noqa: E402

from quadruped_kinematics import SPOT_MICRO, body_ik, neutral_feet    # noqa: E402
from quadruped_leg_odometry.imu_attitude import GRAVITY               # noqa: E402
from quadruped_leg_odometry.kinematics import JOINT_NAMES, LEGS       # noqa: E402
from quadruped_leg_odometry.leg_odometry_node import LegOdometryNode  # noqa: E402

NAMES = [name for leg in LEGS for name in JOINT_NAMES[leg]]
FEET = neutral_feet(0.16, SPOT_MICRO)
SPEED = 0.05   # m/s
STEPS = 100    # at 100 Hz


def _angles(step):
    return np.array(body_ik(FEET, (SPEED * step * 0.01, 0.0, 0.0),
                            (0.0, 0.0, 0.0), SPOT_MICRO))


def _way(velocity_of, position_of=_angles):
    """Distance along x that /odom_lko reports for a body that moves 5 cm."""
    rclpy.init()
    try:
        node = LegOdometryNode()
        out = []
        node._odom_pub.publish = out.append
        for step in range(STEPS + 1):
            stamp = Time(nanoseconds=10**9 + step * 10**7).to_msg()
            imu = Imu()
            imu.header.stamp = stamp
            imu.orientation.w = 1.0
            imu.linear_acceleration.z = GRAVITY
            node._imu_cb(imu)
            joints = JointState()
            joints.header.stamp = stamp
            joints.name = NAMES
            joints.position = [float(v) for v in position_of(step)]
            joints.velocity = velocity_of(step)
            node._joint_cb(joints)
        return out[-1].pose.pose.position.x
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('velocity', [
    [],                 # the driver leaves the field empty
    [math.nan] * 12,    # joint_state_broadcaster without a velocity interface
    [0.0] * 12,         # the driver fills the field with zeros
], ids=['empty', 'nan', 'zeros'])
def test_missing_velocities_come_from_the_angles(velocity):
    assert _way(lambda step: velocity) == pytest.approx(0.05, abs=0.002)


def test_reported_velocities_are_used():
    # Twice the true speed, so it shows which source counts.
    def twice(step):
        return (2 * (_angles(step + 1) - _angles(step - 1)) / 0.02).tolist()

    assert _way(twice) == pytest.approx(0.10, abs=0.004)


def test_a_lost_angle_does_not_stay_in_the_pose():
    def one_lost(step):
        q = _angles(step)
        if step == 50:
            q[4] = math.nan
        return q

    assert _way(lambda step: [], one_lost) == pytest.approx(0.05, abs=0.002)
