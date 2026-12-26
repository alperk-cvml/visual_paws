"""The global filter keeps its 30 Hz and follows a correction of the SLAM pose.

Runs robot_localization's ekf_node with ekf_global.yaml on two made-up inputs
of a robot that walks along +x: /odom at 50 Hz, and /odom_slam at 10 Hz, which
moves 0.5 m to the side after 3 s, as after a loop closure.
"""

import os
import subprocess
import time

import pytest

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'ekf_global.yaml')
SPEED = 0.3      # m/s along +x
STEP = 0.5       # m along +y
STEP_AT = 3.0    # s
DURATION = 8.0   # s


def test_global_filter_rate_and_correction():
    rclpy = pytest.importorskip('rclpy')
    packages = pytest.importorskip('ament_index_python.packages')
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from tf2_ros import TransformBroadcaster

    try:
        prefix = packages.get_package_prefix('robot_localization')
    except packages.PackageNotFoundError:
        pytest.skip('robot_localization is not installed')

    rclpy.init()
    ekf = subprocess.Popen([
        os.path.join(prefix, 'lib', 'robot_localization', 'ekf_node'),
        '--ros-args', '--params-file', CONFIG,
        '-r', 'odometry/filtered:=/odometry/global'])
    try:
        node = rclpy.create_node('ekf_global_test_driver')
        pubs = {'odom': node.create_publisher(Odometry, '/odom', 10),
                'map': node.create_publisher(Odometry, '/odom_slam', 10)}
        tf = TransformBroadcaster(node)
        received: list[Odometry] = []
        node.create_subscription(Odometry, '/odometry/global', received.append, 100)

        def send(frame: str, x: float, y: float, variance: float) -> None:
            msg = Odometry()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = frame
            msg.child_frame_id = 'base_link'
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = y
            msg.pose.pose.orientation.w = 1.0
            msg.pose.covariance = [variance if i % 7 == 0 else 0.0 for i in range(36)]
            pubs[frame].publish(msg)
            if frame == 'odom':
                # The local filter sends odom -> base_link along with /odom.
                transform = TransformStamped(header=msg.header, child_frame_id='base_link')
                transform.transform.translation.x = x
                transform.transform.translation.y = y
                transform.transform.rotation.w = 1.0
                tf.sendTransform(transform)

        deadline = time.monotonic() + 10.0
        while (any(p.get_subscription_count() == 0 for p in pubs.values())
               and time.monotonic() < deadline):
            time.sleep(0.05)

        start = time.monotonic()
        for tick in range(int(DURATION * 50)):
            t = tick / 50
            send('odom', SPEED * t, 0.0, 1e-4)
            if tick % 5 == 0:
                send('map', SPEED * t, STEP if t >= STEP_AT else 0.0, 0.05)
            while (left := start + t + 0.02 - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=left)
    finally:
        ekf.terminate()
        ekf.wait(timeout=10)
        rclpy.shutdown()

    rate = len(received) / DURATION
    assert rate > 25.0, f'/odometry/global comes at {rate:.1f} Hz'
    side = received[-1].pose.pose.position.y
    assert abs(side - STEP) < 0.1, f'{side:.2f} m of the {STEP} m correction arrived'
