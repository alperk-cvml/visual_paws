"""Single-leg forward and inverse kinematics.

Everything here is expressed in the *hip frame*: origin at the hip roll
pivot, axes parallel to base_link. Add `hip_origin(leg)` to move into
base_link.

Conventions match the URDF exactly: hip_roll about +x, hip_pitch and knee
about +y, upper leg along -z at zero pitch, knee negative (folded forward).
"""

import math

import numpy as np

from .geometry import SPOT_MICRO, QuadrupedGeometry


class ReachError(ValueError):
    """Foot target outside the leg workspace."""


def _leg_plane(q, geom: QuadrupedGeometry):
    """(x, z) of the foot from the hip pitch axis and from the knee, in the leg plane."""
    pitch, shank = float(q[1]), float(q[1] + q[2])
    knee_x, knee_z = -geom.lower_leg * math.sin(shank), -geom.lower_leg * math.cos(shank)
    return (knee_x - geom.upper_leg * math.sin(pitch), knee_z - geom.upper_leg * math.cos(pitch),
            knee_x, knee_z)


def leg_fk(q, y_sign: int, geom: QuadrupedGeometry = SPOT_MICRO) -> np.ndarray:
    """Foot centre position (3,) in the hip frame for joint angles q."""
    x, z, _, _ = _leg_plane(q, geom)
    y, c, s = y_sign * geom.hip_link, math.cos(q[0]), math.sin(q[0])
    return np.array([x, y * c - z * s, y * s + z * c])


def leg_jacobian(q, y_sign: int, geom: QuadrupedGeometry = SPOT_MICRO) -> np.ndarray:
    """Geometric Jacobian (3, 3): foot velocity = J @ q_dot, hip frame.

    Written out, because leg odometry needs it at the rate of the joint
    states and numpy products of 3-vectors cost far more than the maths.
    """
    x, z, knee_x, knee_z = _leg_plane(q, geom)
    y, c, s = y_sign * geom.hip_link, math.cos(q[0]), math.sin(q[0])
    return np.array([[0.0, z, knee_z],
                     [-y * s - z * c, s * x, s * knee_x],
                     [y * c - z * s, -c * x, -c * knee_x]])


def leg_ik(p, y_sign: int, geom: QuadrupedGeometry = SPOT_MICRO,
           clamp: bool = True) -> np.ndarray:
    """Closed-form IK: foot centre in the hip frame → (hip_roll, hip_pitch, knee).

    Args:
        p: (x, y, z) foot centre in the hip frame.
        y_sign: +1 left legs, -1 right legs (sets which way the abduction
            link points).
        geom: link lengths.
        clamp: when True an out-of-reach target is projected onto the
            workspace boundary (nearest reachable point along the same ray)
            instead of raising ReachError. Gait code wants clamping so a
            transient overshoot never aborts a control tick.

    Returns:
        np.ndarray of the three joint angles, knee ≤ 0 (folded forward).
    """
    x, y, z = float(p[0]), float(p[1]), float(p[2])

    # ── Coronal plane: hip roll ─────────────────────────────────────────
    # Distance from the roll axis to the foot; the leg plane is offset from
    # the axis by hip_link, so the in-plane vertical reach is the other leg
    # of that right triangle.
    d_sq = y * y + z * z
    d_min = geom.hip_link + 1e-6
    if d_sq < d_min * d_min:
        if not clamp:
            raise ReachError('foot target inside the abduction link radius')
        d_sq = d_min * d_min
    h = math.sqrt(d_sq - geom.hip_link ** 2)
    hip_roll = math.atan2(y, -z) - math.atan2(y_sign * geom.hip_link, h)

    # ── Sagittal plane: hip pitch + knee (2-link) ───────────────────────
    r = math.sqrt(x * x + h * h)
    r_max = geom.max_reach - 1e-6
    r_min = geom.min_reach + 1e-6
    if r > r_max or r < r_min:
        if not clamp:
            raise ReachError(f'foot target at r={r:.4f} m outside '
                             f'[{r_min:.4f}, {r_max:.4f}]')
        scale = (r_max if r > r_max else r_min) / max(r, 1e-9)
        x, h = x * scale, h * scale
        r = math.sqrt(x * x + h * h)

    l2, l3 = geom.upper_leg, geom.lower_leg
    cos_knee = (r * r - l2 * l2 - l3 * l3) / (2.0 * l2 * l3)
    knee = -math.acos(max(-1.0, min(1.0, cos_knee)))

    # Angle of the hip→foot line from straight down (positive = foot behind
    # the hip), plus the interior angle between that line and the upper leg.
    phi = math.atan2(-x, h)
    cos_beta = (l2 * l2 + r * r - l3 * l3) / (2.0 * l2 * r)
    beta = math.acos(max(-1.0, min(1.0, cos_beta)))
    hip_pitch = phi + beta

    return np.array([hip_roll, hip_pitch, knee])
