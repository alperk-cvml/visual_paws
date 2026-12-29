"""The gyro bias is learned at rest, and only there."""

import numpy as np
import pytest

from quadruped_leg_odometry.imu_attitude import GRAVITY, GyroBias

BIAS = np.radians([0.3, -0.2, 0.3])
T = np.arange(0.0, 20.0, 0.005)[:, None]    # s, 200 Hz
STILL = np.zeros((len(T), 3))
LEVEL = np.tile([0.0, 0.0, GRAVITY], (len(T), 1))


def _learn(rate, accel, bias=BIAS, limit=0.02):
    """Largest error of the learned bias in deg/s, or None if none was learned."""
    noise = np.random.default_rng(1)
    gyro = rate + bias + noise.normal(0.0, 0.0012, rate.shape)
    accel = accel + noise.normal(0.0, 0.02, accel.shape)
    learner = GyroBias(limit)
    for g, a in zip(gyro, accel):
        learner.update(g, a, 0.005)
    return np.degrees(np.abs(learner.bias - bias)).max() if learner.bias.any() else None


def _swing(degrees, hertz):
    """Turn rate and measured gravity of a body that rolls to and fro."""
    angle = np.radians(degrees) * np.sin(2 * np.pi * hertz * T)
    rate = np.gradient(angle, 0.005, axis=0) * [1.0, 0.0, 0.0]
    return rate, GRAVITY * np.hstack([0 * T, np.sin(angle), np.cos(angle)])


def test_learned_at_rest():
    assert _learn(STILL, LEVEL) < 0.01


def _engine(degrees_per_second, acceleration):
    """Turn rate and acceleration of a robot that stands on a running engine."""
    shake = np.sin(2 * np.pi * 47.0 * T + [0.0, 1.0, 2.0])
    return np.radians(degrees_per_second) * shake, LEVEL + acceleration * shake


def test_learned_on_a_running_engine():
    assert _learn(*_engine(0.5, 0.3)) < 0.02


def test_not_learned_when_the_engine_shakes_hard():
    assert _learn(*_engine(20.0, 10.0)) is None


def test_somebody_leaning_on_it_does_no_harm():
    angle = np.radians(2.0) * np.clip((T - 8.0) / 0.5, 0.0, 1.0)     # gives way by 2 deg
    rate = np.gradient(angle, 0.005, axis=0) * [1.0, 0.0, 0.0]
    assert _learn(rate, GRAVITY * np.hstack([0 * T, np.sin(angle), np.cos(angle)])) < 0.03


@pytest.mark.parametrize('degrees, hertz', [(5.0, 1.0), (1.0, 0.3), (1.0, 0.05)])
def test_not_learned_while_carried(degrees, hertz):
    assert _learn(*_swing(degrees, hertz)) is None


def test_steady_turn_counts_up_to_the_limit():
    turn = STILL + [0.0, 0.0, np.radians(2.0)]
    assert _learn(turn, LEVEL) is None
    # The price of a higher limit, which a poorer IMU needs.
    assert _learn(turn, LEVEL, limit=0.35) == pytest.approx(2.0, abs=0.05)


def test_rate_comes_back_without_the_bias():
    learner = GyroBias()
    for _ in range(800):
        rate = learner.update(BIAS, LEVEL[0], 0.005)
    assert rate == pytest.approx(np.zeros(3), abs=1e-6)


def test_a_changed_bias_is_learned_again():
    learner = GyroBias()
    for bias in (BIAS, -BIAS):
        for _ in range(3200):      # 16 s
            learner.update(bias, LEVEL[0], 0.005)
    assert learner.bias == pytest.approx(-BIAS, abs=np.radians(0.02))


def test_learns_again_after_the_simulation_clock_was_reset():
    learner = GyroBias()
    learner.update(BIAS, LEVEL[0], -500.0)
    for _ in range(800):
        learner.update(BIAS, LEVEL[0], 0.005)
    assert learner.bias == pytest.approx(BIAS, abs=1e-6)
