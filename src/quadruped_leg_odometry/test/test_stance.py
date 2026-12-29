"""Which feet stand: a trot with ideal contacts must integrate to the way the body went."""

import math

import numpy as np
import pytest

from quadruped_kinematics import hip_origin, leg_ik
from quadruped_leg_odometry.kinematics import (
    JOINT_NAMES, LEG_SIGNS, LEGS, StanceVelocity, body_velocity_from_stance,
)

PERIOD, DUTY, LIFT = 0.4, 0.7, 0.02   # default trot of quadruped_gait_controller
RATE = 100                            # Hz, its control_rate
STAND = {leg: np.array([LEG_SIGNS[leg][0] * 0.093, LEG_SIGNS[leg][1] * 0.094, -0.145])
         for leg in LEGS}


def trot_foot(leg: str, t: float, speed: float) -> np.ndarray:
    """Foot in base_link: still on the ground in stance, 20 mm lift in swing."""
    phase = (t / PERIOD + (0.0 if leg in ('FL', 'RR') else 0.5)) % 1.0
    half = speed * PERIOD * DUTY / 2
    if phase < DUTY:
        return STAND[leg] + [half - speed * PERIOD * phase, 0.0, 0.0]
    s = (phase - DUTY) / (1.0 - DUTY)
    return STAND[leg] + [-half * math.cos(math.pi * s), 0.0, LIFT * math.sin(math.pi * s) ** 2]


@pytest.mark.parametrize('slope_deg', [0, 10])
def test_node_integrates_a_trot_to_the_true_pose(slope_deg):
    rclpy = pytest.importorskip('rclpy')
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, JointState
    from quadruped_leg_odometry.leg_odometry_node import LegOdometryNode

    slope, speed, seconds = math.radians(slope_deg), 0.15, 8.0
    rclpy.init()
    try:
        node = LegOdometryNode()
        imu = Imu()
        imu.orientation.w = math.cos(slope / 2)
        imu.orientation.y = -math.sin(slope / 2)   # nose up
        node._imu_cb(imu)
        for i in range(int(seconds * RATE) + 1):
            joints = JointState()                  # no velocities, like hobby servos
            joints.header.stamp = Time(nanoseconds=10**9 + i * 10**9 // RATE).to_msg()
            for leg in LEGS:
                foot = trot_foot(leg, i / RATE, speed)
                joints.name.extend(JOINT_NAMES[leg])
                joints.position.extend(leg_ik(foot - hip_origin(leg), LEG_SIGNS[leg][1]))
            node._joint_cb(joints)
            if i == 1:
                start = node._pos.copy()
        way = node._pos - start
    finally:
        rclpy.shutdown()

    true = speed * seconds * np.array([math.cos(slope), 0.0, math.sin(slope)])
    assert way == pytest.approx(true, abs=0.02 * speed * seconds)


@pytest.mark.parametrize('heading_deg', [0, 90, 180, 270])
def test_wrong_guess_is_gone_after_two_steps(heading_deg):
    est, speed = StanceVelocity(), 0.15
    est.guess[:2] = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    for i in range(1, int(4 * PERIOD * RATE)):
        feet, before = (np.array([trot_foot(leg, k / RATE, speed) for leg in LEGS])
                        for k in (i, i - 1))
        vel = (feet - before) * RATE
        low = feet[:, 2] < feet[:, 2].min() + 0.008    # stance_height_band
        lowest = body_velocity_from_stance(list(feet[low]), list(vel[low]), np.zeros(3))
        v, _ = est.update(feet, vel, np.zeros(3), 1 / RATE, lowest)
        if i > 2 * PERIOD * RATE:
            assert v == pytest.approx([speed, 0.0, 0.0], abs=0.02)


@pytest.mark.parametrize('body', [(0.0, 0.0, 0.07), (0.1, -0.25, 0.0)])
def test_all_feet_planted_measure_standing_up_and_a_push(body):
    feet = list(STAND.values())
    v, _ = StanceVelocity().update(feet, [-np.array(body)] * 4, np.zeros(3), 1 / RATE,
                                   np.array(body))
    assert v == pytest.approx(body)


def test_landing_foot_does_not_lift_the_body():
    est = StanceVelocity()
    est.guess[0] = 0.15
    vel = [np.array([-0.15, 0.0, 0.0])] * 3 + [np.array([-0.15, 0.0, -0.1])]
    v, n = est.update(list(STAND.values()), vel, np.zeros(3), 1 / RATE,
                      np.array([0.15, 0.0, 0.0]))
    assert n == 4
    assert v == pytest.approx([0.15, 0.0, 0.0])
