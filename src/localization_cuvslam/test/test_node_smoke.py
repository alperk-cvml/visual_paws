"""Smoke test of the real node: a standing camera gives a pose, a dark one gives none.

Feeds a synthetic textured wall as a stereo pair and checks /odom_slam: frames,
place of the body, silence while the pictures are black, and a larger covariance
afterwards. cuVSLAM needs an NVIDIA GPU, so the test is skipped without one, and
outside a ROS environment.
"""

import ctypes
import math
import subprocess
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from ament_index_python.packages import get_package_prefix   # noqa: E402
from geometry_msgs.msg import TransformStamped               # noqa: E402
from nav_msgs.msg import Odometry                            # noqa: E402
from sensor_msgs.msg import CameraInfo, Image                # noqa: E402
from tf2_ros import StaticTransformBroadcaster               # noqa: E402

FX, BASELINE, W, H, DISPARITY = 264.0, 0.12, 640, 360, 16
FRAME = 'zed_left_camera_frame_optical'


def _gpu():
    try:
        return ctypes.CDLL('libcuda.so.1').cuInit(0) == 0
    except OSError:
        return False


def _wall():
    """Left and right view of a flat wall, FX * BASELINE / DISPARITY = 1.98 m away."""
    rng = np.random.default_rng(0)
    coarse = rng.integers(0, 256, (H // 8, (W + DISPARITY) // 8), np.uint8)
    wall = np.kron(coarse, np.ones((8, 8), np.uint8))
    return wall[:, :W], wall[:, DISPARITY:]


def _messages(picture, side, stamp):
    image = Image(height=H, width=W, encoding='mono8', step=W, data=picture.tobytes())
    image.header.stamp, image.header.frame_id = stamp, FRAME
    info = CameraInfo(header=image.header, height=H, width=W)
    tx = -FX * BASELINE if side == 'right' else 0.0
    info.p = [FX, 0.0, 319.5, tx, 0.0, FX, 179.5, 0.0, 0.0, 0.0, 1.0, 0.0]
    return image, info


@pytest.mark.skipif(not _gpu(), reason='cuVSLAM needs an NVIDIA GPU')
def test_the_map_starts_level_when_the_robot_leans():
    rclpy.init()
    executable = get_package_prefix('localization_cuvslam') + '/lib/localization_cuvslam/cuvslam_node'
    process = subprocess.Popen([executable])
    try:
        driver = rclpy.create_node('cuvslam_level_test_driver')
        pubs = {side: (driver.create_publisher(Image, f'/stereo/{side}/image_rect', 10),
                       driver.create_publisher(CameraInfo, f'/stereo/{side}/camera_info', 10))
                for side in ('left', 'right')}
        got = []
        driver.create_subscription(Odometry, '/odom_slam', got.append, 10)
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = 'base_link', FRAME
        mount.transform.translation.x = 0.2
        q = mount.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        leaning = TransformStamped()  # nose down by 0.2 rad
        leaning.header.frame_id, leaning.child_frame_id = 'odom', 'base_link'
        leaning.transform.rotation.y, leaning.transform.rotation.w = math.sin(0.1), math.cos(0.1)
        StaticTransformBroadcaster(driver).sendTransform([mount, leaning])
        left, right = _wall()
        end = time.monotonic() + 10.0
        while time.monotonic() < end and len(got) < 3:
            stamp = driver.get_clock().now().to_msg()
            for side, picture in zip(('left', 'right'), (left, right)):
                for publisher, message in zip(pubs[side], _messages(picture, side, stamp)):
                    publisher.publish(message)
            due = time.monotonic() + 0.1
            while time.monotonic() < due:
                rclpy.spin_once(driver, timeout_sec=0.01)
        assert got, 'no /odom_slam within 10 s'
        o = got[-1].pose.pose.orientation
        assert (o.x, o.y, o.z, o.w) == pytest.approx((0.0, math.sin(0.1), 0.0, math.cos(0.1)), abs=1e-3)
        # The camera stays at the origin of the map, so the body is behind and above it.
        at = got[-1].pose.pose.position
        assert (at.x, at.y, at.z) == pytest.approx((-0.2 * math.cos(0.2), 0.0, 0.2 * math.sin(0.2)), abs=0.01)
    finally:
        process.terminate()
        process.wait(timeout=10)
        rclpy.shutdown()


@pytest.mark.skipif(not _gpu(), reason='cuVSLAM needs an NVIDIA GPU')
def test_pose_then_silence_in_the_dark_then_a_larger_covariance():
    rclpy.init()
    executable = get_package_prefix('localization_cuvslam') + '/lib/localization_cuvslam/cuvslam_node'
    process = subprocess.Popen([executable])
    try:
        driver = rclpy.create_node('cuvslam_test_driver')
        pubs = {side: (driver.create_publisher(Image, f'/stereo/{side}/image_rect', 10),
                       driver.create_publisher(CameraInfo, f'/stereo/{side}/camera_info', 10))
                for side in ('left', 'right')}
        got = []
        driver.create_subscription(Odometry, '/odom_slam', got.append, 10)
        # Camera 0.2 m in front of base_link, optical axes.
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = 'base_link', FRAME
        mount.transform.translation.x = 0.2
        q = mount.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        broadcaster = StaticTransformBroadcaster(driver)
        broadcaster.sendTransform(mount)
        left, right = _wall()

        def play(pair, seconds, enough=lambda: False):
            got.clear()
            end = time.monotonic() + seconds
            while time.monotonic() < end and not enough():
                stamp = driver.get_clock().now().to_msg()
                for side, picture in zip(('left', 'right'), pair):
                    for publisher, message in zip(pubs[side], _messages(picture, side, stamp)):
                        publisher.publish(message)
                due = time.monotonic() + 0.1
                while time.monotonic() < due:
                    rclpy.spin_once(driver, timeout_sec=0.01)
            return list(got)

        seen = play((left, right), 10.0, lambda: len(got) >= 5)
        assert len(seen) >= 5, 'no /odom_slam within 10 s'
        assert (seen[-1].header.frame_id, seen[-1].child_frame_id) == ('map', 'base_link')
        # The map starts at the camera, so the body is 0.2 m behind its origin.
        at = seen[-1].pose.pose.position
        assert (at.x, at.y, at.z) == pytest.approx((-0.2, 0.0, 0.0), abs=0.01)
        assert seen[-1].pose.pose.orientation.w == pytest.approx(1.0, abs=1e-3)
        # The usual covariance, although the camera stands still.
        assert seen[-1].pose.covariance[0] == pytest.approx(0.05)

        dark = play((np.zeros_like(left),) * 2, 1.5)
        assert len(dark) <= 2, 'poses were published in the dark'  # at most what was under way

        again = play((left, right), 10.0, lambda: len(got) >= 5)
        assert len(again) >= 5, 'tracking did not come back'
        # (About 1.5 s at 1 m/s and at 3 rad/s) squared stay in it from now on.
        assert again[-1].pose.covariance[0] > 1.0
        assert again[-1].pose.covariance[35] > 9.0
    finally:
        process.terminate()
        process.wait(timeout=10)
        rclpy.shutdown()
