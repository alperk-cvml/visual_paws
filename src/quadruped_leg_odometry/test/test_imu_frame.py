"""An IMU mounted at an angle gives the same odometry as an aligned one.

Skipped outside a ROS environment (no rclpy on the host).
"""

import math

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.time import Time                     # noqa: E402
from sensor_msgs.msg import Imu                 # noqa: E402

from quadruped_leg_odometry.imu_attitude import GRAVITY, quat_mult, quat_to_rot  # noqa: E402
from quadruped_leg_odometry.leg_odometry_node import LegOdometryNode             # noqa: E402

ALIGNED = np.array([1.0, 0.0, 0.0, 0.0])
TURNED = np.array([0.8, 0.0, 0.6, 0.0])      # 74 degrees of pitch
ROLL = 0.2                                   # rad, attitude of the body
YAW_RATE = 0.5                               # rad/s, about the vertical


def _imu(k, mounting, orientation):
    """What an IMU with this mounting (IMU to base_link) measures on the body."""
    yaw = YAW_RATE * k * 0.005
    body = quat_mult(np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]),
                     np.array([math.cos(ROLL / 2), math.sin(ROLL / 2), 0.0, 0.0]))
    to_imu = (quat_to_rot(body) @ quat_to_rot(mounting)).T
    msg = Imu()
    msg.header.frame_id = 'camera_imu'
    msg.header.stamp = Time(nanoseconds=10**9 + k * 5 * 10**6).to_msg()
    w, a, o = msg.angular_velocity, msg.linear_acceleration, msg.orientation
    w.x, w.y, w.z = (to_imu @ [0.0, 0.0, YAW_RATE]).tolist()
    a.x, a.y, a.z = (to_imu @ [0.0, 0.0, GRAVITY]).tolist()
    if orientation:
        o.w, o.x, o.y, o.z = quat_mult(body, mounting).tolist()
    else:
        msg.orientation_covariance[0] = -1.0
    return msg


def _run(mounting, orientation, tf=True):
    rclpy.init()
    try:
        node = LegOdometryNode()
        if tf:
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = 'base_link', 'camera_imu'
            q = t.transform.rotation
            q.w, q.x, q.y, q.z = mounting.tolist()
            node._tf_buffer.set_transform_static(t, 'test')
        for k in range(1, 2000):
            node._imu_in_base(_imu(k, mounting, orientation))
        return node._have_attitude, quat_to_rot(node._q_ob), node._omega
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('orientation', [True, False], ids=['orientation', 'rates only'])
def test_mounting_does_not_matter(orientation):
    _, attitude, omega = _run(TURNED, orientation)
    _, expected, expected_omega = _run(ALIGNED, orientation)
    assert attitude == pytest.approx(expected, abs=1e-6)
    assert omega == pytest.approx(expected_omega, abs=1e-6)
    assert math.atan2(attitude[2, 1], attitude[2, 2]) == pytest.approx(ROLL, abs=0.02)


def test_not_used_without_tf():
    have_attitude, _, omega = _run(TURNED, True, tf=False)
    assert not have_attitude
    assert not omega.any()
