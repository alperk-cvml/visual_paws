"""IMU attitude sub-component: Mahony-style complementary filter.

The Gazebo IMU conveniently supplies an absolute orientation quaternion, but
the real ICM-42688-class part measures only angular velocity and linear
acceleration. This filter makes the leg-odometry node hardware-ready: it
integrates the gyro and corrects roll/pitch toward the gravity direction
measured by the accelerometer. Yaw is gyro-only and drifts — downstream
consumers must treat heading as odometric, not absolute.

Quaternions are [w, x, y, z], rotating base_link vectors into the odom frame.
"""

import math
from collections import deque

import numpy as np

GRAVITY = 9.80665  # m/s^2 (REP-103)


def quat_mult(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quat_to_rot(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y)],
        [2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y)],
    ])


def _quat_exp(v: np.ndarray) -> np.ndarray:
    """Quaternion for a rotation vector v (axis * angle)."""
    angle = float(np.linalg.norm(v))
    if angle < 1e-12:
        return np.array([1.0, *(0.5 * v)])
    axis = v / angle
    half = 0.5 * angle
    return np.array([math.cos(half), *(math.sin(half) * axis)])


class ComplementaryAttitude:
    """Gyro integration with accelerometer tilt correction (Mahony kP term)."""

    def __init__(self, accel_gain: float = 0.5, accel_reject: float = 0.3,
                 gyro_bias_limit: float = 0.02):
        """
        Args:
            accel_gain: proportional pull (1/s) of roll/pitch toward the
                accelerometer gravity direction. Higher converges faster but
                lets locomotion accelerations disturb the attitude more.
            accel_reject: fractional deviation of |accel| from g beyond which
                the accelerometer correction is skipped for that sample.
            gyro_bias_limit: see GyroBias. The caller takes the bias off.
        """
        self._kp = accel_gain
        self._reject = accel_reject
        self.gyro_bias = GyroBias(gyro_bias_limit)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])

    def update(self, gyro: np.ndarray, accel: np.ndarray, dt: float) -> np.ndarray:
        """Advance the attitude by one IMU sample; returns the new quaternion."""
        omega = np.asarray(gyro, dtype=float)

        accel = np.asarray(accel, dtype=float)
        accel_norm = float(np.linalg.norm(accel))
        if abs(accel_norm - GRAVITY) < self._reject * GRAVITY:
            # Measured vs predicted "up" direction in the body frame. A resting
            # accelerometer reads +g along body-up (specific force).
            up_meas = accel / accel_norm
            up_pred = quat_to_rot(self.q).T @ np.array([0.0, 0.0, 1.0])
            omega = omega + self._kp * np.cross(up_meas, up_pred)

        # q_dot = 0.5 * q ⊗ (0, omega)  →  right-multiply by the body-rate step
        self.q = quat_mult(self.q, _quat_exp(omega * dt))
        self.q /= np.linalg.norm(self.q)
        return self.q


class GyroBias:
    """Gyro bias, learned while the robot is at rest.

    Legs that hold still do not prove that: they also do while somebody
    carries the robot. So the IMU decides. At rest the means of turn rate and
    acceleration over half a second stay the same for two seconds, and the
    rate is small enough to be a bias. The accelerometer sees a slow tilt that
    the gyro alone would take for one.
    """

    BLOCK = 0.5      # s per mean
    BLOCKS = 4
    GYRO = 0.001     # rad/s, largest difference between the means
    ACCEL = 0.03     # m/s^2, the same; 3 mrad of tilt
    MEMORY = 4       # estimates in the average; few, because the bias drifts

    def __init__(self, limit: float = 0.02):
        """
        Args:
            limit: largest rate (rad/s) that can be a bias. A robot on a slow
                turntable looks like one at rest, so keep it close to the
                offset in the data sheet of the IMU.
        """
        self.bias = np.zeros(3)
        self._limit = limit
        self._count = 0
        self._means = deque(maxlen=self.BLOCKS)
        self._sum, self._samples, self._time = np.zeros(6), 0, 0.0

    def update(self, gyro: np.ndarray, accel: np.ndarray, dt: float) -> np.ndarray:
        """Take one IMU sample; returns the turn rate without the bias."""
        self._sum[:3] += gyro
        self._sum[3:] += accel
        self._samples += 1
        self._time += max(dt, 0.0)     # a simulation clock can jump back
        if self._time >= self.BLOCK:
            self._means.append(self._sum / self._samples)
            self._sum, self._samples, self._time = np.zeros(6), 0, 0.0
            self._learn()
        return gyro - self.bias

    def _learn(self):
        rate = np.mean(self._means, axis=0)[:3]
        spread = np.ptp(self._means, axis=0)
        if (len(self._means) == self.BLOCKS and spread[:3].max() < self.GYRO
                and spread[3:].max() < self.ACCEL and np.abs(rate).max() < self._limit):
            self._count = min(self._count + 1, self.MEMORY)
            self.bias = self.bias + (rate - self.bias) / self._count
