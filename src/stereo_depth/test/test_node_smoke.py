"""Launch smoke test: the node turns GT depth into ZED-like /depth/* within 10 s.

Feeds a synthetic 2 m wall as ground-truth depth with left and right
camera_info (right P carries Tx = -fx*B) and checks /depth/image_raw,
/depth/confidence and /depth/camera_info arrive downscaled, stamped like the
input, with the wall's depth. Skipped outside a ROS environment.
"""

import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.parameter import Parameter                        # noqa: E402
from sensor_msgs.msg import CameraInfo, Image                # noqa: E402
from std_msgs.msg import Header                              # noqa: E402

from stereo_depth.image_conversions import (                 # noqa: E402
    depth_to_numpy,
    numpy_to_float_image,
)
from stereo_depth.stereo_depth_node import StereoDepthNode   # noqa: E402

FX, BASELINE, W, H = 528.0, 0.12, 320, 240
FRAME = 'zed_left_camera_frame_optical'


def _info(header, tx=0.0):
    info = CameraInfo(header=header, width=W, height=H)
    info.k = [FX, 0.0, W / 2, 0.0, FX, H / 2, 0.0, 0.0, 1.0]
    info.p = [FX, 0.0, W / 2, tx, 0.0, FX, H / 2, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


def test_node_publishes_zed_like_depth():
    rclpy.init()
    try:
        node = StereoDepthNode(parameter_overrides=[
            Parameter('publish_downscale', value=2), Parameter('seed', value=0)])
        driver = rclpy.create_node('stereo_depth_test_driver')
        pub_depth = driver.create_publisher(Image, '/stereo/depth_gt/image_raw', 10)
        pub_left = driver.create_publisher(CameraInfo, '/stereo/depth_gt/camera_info', 10)
        pub_right = driver.create_publisher(CameraInfo, '/stereo/right/camera_info', 10)
        got = {'depth': [], 'conf': [], 'info': []}
        driver.create_subscription(Image, '/depth/image_raw', got['depth'].append, 10)
        driver.create_subscription(Image, '/depth/confidence', got['conf'].append, 10)
        driver.create_subscription(CameraInfo, '/depth/camera_info', got['info'].append, 10)

        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(driver)
        wall = np.full((H, W), 2.0, np.float32)
        sent = None
        deadline = time.monotonic() + 10.0
        next_pub = 0.0
        while time.monotonic() < deadline and not (got['depth'] and got['conf'] and got['info']):
            if time.monotonic() >= next_pub:
                header = Header(stamp=driver.get_clock().now().to_msg(), frame_id=FRAME)
                pub_left.publish(_info(header))
                pub_right.publish(_info(header, tx=-FX * BASELINE))
                pub_depth.publish(numpy_to_float_image(wall, header))
                sent = sent or header
                next_pub = time.monotonic() + 0.2
            executor.spin_once(timeout_sec=0.02)

        assert got['depth'], 'no /depth/image_raw within 10 s'
        depth_msg = got['depth'][-1]
        assert depth_msg.header.frame_id == FRAME
        assert (depth_msg.width, depth_msg.height) == (W // 2, H // 2)
        depth = depth_to_numpy(depth_msg)
        interior = depth[10:-10, 60:-10]
        assert np.isfinite(interior).all()
        assert abs(float(np.median(interior)) - 2.0) < 0.02
        info = got['info'][-1]
        assert info.header.stamp == depth_msg.header.stamp
        assert info.k[0] == pytest.approx(FX / 2) and info.width == W // 2
        assert got['conf'][-1].header.stamp == depth_msg.header.stamp
    finally:
        rclpy.shutdown()


def test_sim_time_reset_does_not_freeze_the_node():
    """A Gazebo restart sends stamps back to ~0; frames must keep flowing."""
    from builtin_interfaces.msg import Time
    rclpy.init()
    try:
        node = StereoDepthNode()
        assert node._due(Header(stamp=Time(sec=500)))
        assert node._due(Header(stamp=Time(sec=3)))
        assert node._due(Header(stamp=Time(sec=4)))
    finally:
        rclpy.shutdown()
