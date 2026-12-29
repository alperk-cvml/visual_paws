"""The collision monitor stops the robot soon after the point cloud ends.

Runs collision_monitor with this package's parameters, feeds it a drive command
and a cloud with nothing in the stop box, then ends the cloud. Skipped outside
a ROS environment.
"""

import struct
import subprocess
import time
from pathlib import Path

import pytest
import yaml

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_common')

from ament_index_python.packages import get_package_prefix   # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist        # noqa: E402
from lifecycle_msgs.srv import ChangeState                   # noqa: E402
from sensor_msgs.msg import PointCloud2, PointField          # noqa: E402
from tf2_ros import TransformBroadcaster                     # noqa: E402

PARAMS = Path(__file__).parents[1] / 'config' / 'nav2_mppi_params.yaml'
# not through `ros2 run`: that leaves the monitor alive when it is terminated
MONITOR = str(Path(get_package_prefix('nav2_collision_monitor'), 'lib',
                   'nav2_collision_monitor', 'collision_monitor'))
SPEED = 0.3   # m/s, vx_max of the planner


def _params(path):
    text = PARAMS.read_text()
    for name, value in (('<base_frame>', 'base_link'), ('<odom_frame>', 'odom'),
                        ('<pointcloud_topic>', '/depth/points')):
        text = text.replace(name, value)
    monitor = {'collision_monitor': yaml.safe_load(text)['collision_monitor']}
    path.write_text(yaml.safe_dump(monitor))
    return str(path)


def _cloud(stamp):
    cloud = PointCloud2(height=1, width=1, point_step=12, row_step=12)
    cloud.header.stamp, cloud.header.frame_id = stamp, 'base_link'
    cloud.fields = [PointField(name=name, offset=4 * i, count=1,
                               datatype=PointField.FLOAT32)
                    for i, name in enumerate('xyz')]
    cloud.data = struct.pack('<3f', 1.5, 0.0, 0.0)
    return cloud


def test_robot_stops_soon_after_the_cloud_ends(tmp_path):
    rclpy.init()
    monitor = subprocess.Popen(
        [MONITOR, '--ros-args', '--params-file',
         _params(tmp_path / 'params.yaml')])
    try:
        node = rclpy.create_node('cloud_timeout_test')
        change = node.create_client(
            ChangeState, '/collision_monitor/change_state')
        assert change.wait_for_service(timeout_sec=20.0)
        for transition in (1, 3):   # configure, activate
            request = ChangeState.Request()
            request.transition.id = transition
            done = change.call_async(request)
            rclpy.spin_until_future_complete(node, done, timeout_sec=10.0)
            assert done.result().success

        speeds = []
        node.create_subscription(
            Twist, 'cmd_vel',
            lambda msg: speeds.append((time.monotonic(), msg.linear.x)), 10)
        drive = node.create_publisher(Twist, 'cmd_vel_smoothed', 10)
        clouds = node.create_publisher(PointCloud2, '/depth/points', 10)
        frames = TransformBroadcaster(node)

        def step(cloud):
            stamp = node.get_clock().now().to_msg()
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id, tf.child_frame_id = 'odom', 'base_link'
            tf.transform.rotation.w = 1.0
            frames.sendTransform(tf)
            if cloud:
                clouds.publish(_cloud(stamp))
            command = Twist()
            command.linear.x = SPEED
            drive.publish(command)
            until = time.monotonic() + 1 / 15
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.01)

        for _ in range(45):
            step(cloud=True)
        end = time.monotonic()
        assert speeds[-1][1] == pytest.approx(SPEED), 'never drove'
        while time.monotonic() < end + 4.0:
            step(cloud=False)
        driving = [t for t, speed in speeds if speed > 0.0]
        assert driving[-1] - end < 1.5
        assert speeds[-1][0] - end > 1.5, 'no command to judge at the end'
    finally:
        monitor.terminate()
        monitor.wait()
        rclpy.shutdown()
