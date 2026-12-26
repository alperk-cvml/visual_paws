"""Leg forward kinematics in base_link, plus the stance-velocity formula.

The chain itself lives in quadruped_kinematics (shared with the gait
controller and checked against the URDF); this module only moves the
hip-frame result into base_link and adds the odometry-specific maths.
"""

import numpy as np

from quadruped_kinematics import (  # noqa: F401  (re-exported for the node)
    JOINT_NAMES, LEGS, LEG_SIGNS, SPOT_MICRO, QuadrupedGeometry, hip_origin,
    leg_jacobian,
)
from quadruped_kinematics import leg_fk as _leg_fk_hip


def leg_fk(q: np.ndarray, leg: str,
           geom: QuadrupedGeometry = SPOT_MICRO) -> tuple[np.ndarray, np.ndarray]:
    """Foot-centre position and geometric Jacobian in base_link.

    Args:
        q: (hip_roll, hip_pitch, knee) joint angles in radians.
        leg: 'FL' | 'FR' | 'RL' | 'RR'.

    Returns:
        (p, J): foot position (3,) and Jacobian (3, 3) with
        foot_velocity = J @ q_dot, both expressed in base_link. The Jacobian
        is the same as in the hip frame because the two frames differ by a
        pure translation.
    """
    y_sign = LEG_SIGNS[leg][1]
    p = hip_origin(leg, geom) + _leg_fk_hip(q, y_sign, geom)
    return p, leg_jacobian(q, y_sign, geom)


def body_velocity_from_stance(foot_pos: list[np.ndarray],
                              foot_vel: list[np.ndarray],
                              omega: np.ndarray) -> np.ndarray:
    """Body linear velocity in base_link from stance-foot kinematics.

    A stance foot is stationary in the world, so its body-relative motion is
    exactly the negative of the body's own motion at that point:
        0 = v_base + omega × p_foot + v_foot
    Averaging over stance feet gives the least-squares body velocity.

    Args:
        foot_pos: stance-foot positions in base_link.
        foot_vel: matching body-relative foot velocities (J @ q_dot).
        omega: body angular velocity in base_link (rad/s).

    Returns:
        Body linear velocity (3,) in base_link. Zero if no stance feet.
    """
    if not foot_pos:
        return np.zeros(3)
    estimates = [-(np.cross(omega, p) + v) for p, v in zip(foot_pos, foot_vel)]
    return np.mean(estimates, axis=0)


class StanceVelocity:
    """Body velocity from the feet that stand, found by how they move.

    The lowest feet give a first guess of the body velocity. It is noisy,
    because a swinging foot can be low too, but good enough to tell the feet
    apart: every foot implies a body velocity (body_velocity_from_stance),
    and only for a standing foot is it close to the smoothed guess. Close
    means a difference below the guessed speed, at least NEAR. The closest
    foot always counts, so there is always an estimate.

    Landing and lifting feet pass this test too, and their vertical speeds do
    not cancel. The vertical part therefore comes only from standing feet
    that agree with a body moving along its own floor (within FLAT), or from
    all feet when they agree with each other (standing up, crouching).
    """

    TAU = 0.2    # s, low-pass of the guess (horizontal)
    NEAR = 0.05  # m/s
    FLAT = 0.02  # m/s

    def __init__(self):
        self.guess = np.zeros(3)

    def update(self, foot_pos: list[np.ndarray], foot_vel: list[np.ndarray],
               omega: np.ndarray, dt: float, lowest: np.ndarray) -> tuple[np.ndarray, int]:
        """Estimate the body velocity from all feet of the robot.

        Args:
            foot_pos: foot positions in base_link.
            foot_vel: matching body-relative foot velocities (J @ q_dot).
            omega: body angular velocity in base_link (rad/s).
            dt: time since the last call (s).
            lowest: body velocity from the lowest feet, the guess before
                smoothing.

        Returns:
            (v, n): body linear velocity in base_link, number of standing feet.
        """
        self.guess[:2] += min(max(dt / self.TAU, 0.0), 1.0) * (lowest - self.guess)[:2]
        x, y, z = omega
        turn = np.array([[0.0, z, -y], [-z, 0.0, x], [y, -x, 0.0]])
        implied = -(foot_pos @ turn + foot_vel)    # p @ turn = omega × p, without np.cross
        miss = np.linalg.norm(implied - self.guess, axis=1)
        near = max(self.NEAR, np.linalg.norm(self.guess))
        stance = (miss < near) | (miss == miss.min())

        v = implied[stance].mean(axis=0)
        vz = implied[stance, 2]
        vz = vz[np.abs(vz) < self.FLAT]
        if not vz.size and np.ptp(implied[:, 2]) < self.FLAT:
            vz = implied[:, 2]
        v[2] = vz.mean() if vz.size else 0.0
        return v, int(stance.sum())
