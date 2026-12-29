"""Where the body shift heads over the gait cycle (no ROS)."""

import numpy as np
import pytest

from quadruped_kinematics import SPOT_MICRO, neutral_feet
from quadruped_kinematics.geometry import LEGS
from quadruped_gait_controller.gait import BezierGait, GaitParams

DT = 0.01  # s, the node's control period


def _gait(kind, **kw):
    return BezierGait(GaitParams.from_library(kind, **kw), neutral_feet(0.16, SPOT_MICRO))


def _peak_acceleration(gait, target):
    """Largest acceleration of the commanded body shift (m/s²), filtered as gait_node filters it."""
    params, shift, path = gait.params, np.zeros(2), []
    alpha = min(DT / params.body_shift_tau, 1.0)
    for k in range(int(3.0 * params.period / DT)):
        phase = (k * DT / params.period) % 1.0
        shift = shift + alpha * (params.body_shift_gain * target(phase) - shift)
        path.append(shift)
    steady = np.array(path[int(params.period / DT):])
    return np.linalg.norm(np.diff(steady, n=2, axis=0), axis=1).max() / DT ** 2


def test_trot_target_is_the_support_centroid_bit_for_bit():
    gait = _gait('trot')
    for phase in np.linspace(0.0, 1.0, 1001):
        assert np.array_equal(gait.shift_target(phase), gait.support_centroid(phase))


def test_walk_body_is_not_asked_for_more_than_friction_can_give():
    gait = _gait('walk')
    friction_limit = 0.9 * 9.81  # m/s², the Gazebo foot
    assert _peak_acceleration(gait, gait.support_centroid) > friction_limit
    assert _peak_acceleration(gait, gait.shift_target) < 0.5 * friction_limit


def test_walk_target_is_the_weighted_average_of_the_support_centroid():
    gait = _gait('walk')
    u = (np.arange(40) + 0.5) / 40 - 0.5
    weights = 1.0 + np.cos(2.0 * np.pi * u)
    ahead = gait.params.body_shift_tau / gait.params.period
    for phase in np.linspace(0.0, 1.0, 97):
        samples = [gait.support_centroid((phase + ahead + gait.params.body_shift_width * v) % 1.0) for v in u]
        assert gait.shift_target(phase) == pytest.approx(weights @ np.array(samples) / weights.sum(), abs=1e-3)


def test_walk_target_still_leads_away_from_the_swinging_leg():
    gait = _gait('walk')
    for leg in LEGS:
        start = gait.params.swing_start[leg]
        mid = (start + 0.5 * (1.0 - gait.params.duty)) % 1.0
        corner = gait.neutral[leg][:2]
        assert gait.shift_target(mid) @ corner < 0.0
