"""The collision monitor stops the robot at a wall the camera can still see.

Runs collision_monitor with this package's parameters. The camera measures
nothing nearer than 0.45 m ahead of base_link, so the wall is put there.
Skipped outside a ROS environment.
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
GROUND = -0.16                  # base_link z of the ground
NEAREST = 0.46                  # m ahead of base_link, the camera's nearest point


def _params(path):
    text = PARAMS.read_text()
    for name, value in (('<base_frame>', 'base_link'), ('<odom_frame>', 'odom'),
                        ('<pointcloud_topic>', '/depth/points')):
        text = text.replace(name, value)
    monitor = {'collision_monitor': yaml.safe_load(text)['collision_monitor']}
    path.write_text(yaml.safe_dump(monitor))
    return str(path)


def _wall(stamp, height, ahead=NEAREST):
    """Points every 2 cm on a front 0.4 m wide that is `height` tall."""
    points = [(ahead, 0.02 * y, GROUND + 0.02 * z)
              for y in range(-10, 11) for z in range(int(height / 0.02) + 1)]
    cloud = PointCloud2(height=1, width=len(points), point_step=12,
                        row_step=12 * len(points))
    cloud.header.stamp, cloud.header.frame_id = stamp, 'base_link'
    cloud.fields = [PointField(name=name, offset=4 * i, count=1,
                               datatype=PointField.FLOAT32)
                    for i, name in enumerate('xyz')]
    cloud.data = b''.join(struct.pack('<3f', *p) for p in points)
    return cloud


@pytest.fixture
def let_through(tmp_path):
    """Return what comes out of the monitor for a command and a wall."""
    rclpy.init()
    monitor = subprocess.Popen(
        [MONITOR, '--ros-args', '--params-file',
         _params(tmp_path / 'params.yaml')])
    try:
        node = rclpy.create_node('stop_box_test')
        change = node.create_client(
            ChangeState, '/collision_monitor/change_state')
        assert change.wait_for_service(timeout_sec=20.0)
        for transition in (1, 3):   # configure, activate
            request = ChangeState.Request()
            request.transition.id = transition
            done = change.call_async(request)
            rclpy.spin_until_future_complete(node, done, timeout_sec=10.0)
            assert done.result().success

        out = []
        node.create_subscription(Twist, 'cmd_vel', out.append, 10)
        drive = node.create_publisher(Twist, 'cmd_vel_smoothed', 10)
        clouds = node.create_publisher(PointCloud2, '/depth/points', 10)
        frames = TransformBroadcaster(node)

        def run(linear, angular, **wall):
            for _ in range(20):
                stamp = node.get_clock().now().to_msg()
                tf = TransformStamped()
                tf.header.stamp = stamp
                tf.header.frame_id, tf.child_frame_id = 'odom', 'base_link'
                tf.transform.rotation.w = 1.0
                frames.sendTransform(tf)
                clouds.publish(_wall(stamp, **wall))
                command = Twist()
                command.linear.x, command.angular.z = linear, angular
                drive.publish(command)
                until = time.monotonic() + 1 / 15
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.01)
            return out[-1].linear.x, out[-1].angular.z

        yield run
    finally:
        monitor.terminate()
        monitor.wait()
        rclpy.shutdown()


def test_stop_box(let_through):
    # the wall of the easy lane's passage
    assert let_through(0.3, 0.0, height=0.30) == (0.0, 0.0)
    # away from it
    assert let_through(0.0, 0.5, height=0.30) == pytest.approx((0.0, 0.5))
    assert let_through(-0.1, 0.0, height=0.30) == pytest.approx((-0.1, 0.0))
    # rough ground, and a wall that is still far
    assert let_through(0.3, 0.0, height=0.10) == pytest.approx((0.3, 0.0))
    assert let_through(0.3, 0.0, height=0.30, ahead=0.8) == pytest.approx(
        (0.3, 0.0))
