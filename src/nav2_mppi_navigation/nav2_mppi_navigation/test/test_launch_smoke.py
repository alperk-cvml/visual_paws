"""Launch smoke test: the Nav2 servers come up active and end without a crash.

Starts nav2_mppi.launch.py with an empty /occupancy_grid and a standing robot
and waits until the lifecycle manager reports every server active, then ends it
with SIGINT. Once with one process for all and once with one each. Skipped
outside a ROS environment.
"""

import os
import signal
import subprocess
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_common')

from geometry_msgs.msg import TransformStamped               # noqa: E402
from nav_msgs.msg import OccupancyGrid                       # noqa: E402
from std_srvs.srv import Trigger                             # noqa: E402
from tf2_ros import StaticTransformBroadcaster               # noqa: E402

SERVERS = {'controller_server', 'smoother_server', 'planner_server',
           'behavior_server', 'bt_navigator', 'velocity_smoother',
           'collision_monitor'}


def _server_processes(group):
    """Processes of the launch's process group that run Nav2 code."""
    out = subprocess.run(['ps', '-eo', 'pgid=,args='], capture_output=True,
                         text=True, check=True).stdout
    rows = [line.split(None, 1) for line in out.splitlines()]
    return [args for pgid, args in rows if int(pgid) == group
            and ('/nav2_' in args or '/opennav_' in args
                 or 'component_container' in args) and 'launch' not in args]


@pytest.mark.parametrize('arguments, one_process', [
    ([], True), (['use_composition:=False'], False)])
def test_servers_become_active_and_end_cleanly(arguments, one_process, tmp_path):
    rclpy.init()
    log = tmp_path / 'launch.log'
    launch = subprocess.Popen(
        ['ros2', 'launch', 'nav2_mppi_navigation', 'nav2_mppi.launch.py',
         'use_sim_time:=false', *arguments], start_new_session=True,
        stdout=log.open('w'), stderr=subprocess.STDOUT)
    try:
        node = rclpy.create_node('nav2_launch_test_driver')
        frames = []
        for parent, child in (('map', 'odom'), ('odom', 'base_link')):
            tf = TransformStamped()
            tf.header.stamp = node.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = parent, child
            tf.transform.rotation.w = 1.0
            frames.append(tf)
        StaticTransformBroadcaster(node).sendTransform(frames)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.1
        grid.info.width = grid.info.height = 200
        grid.info.origin.position.x = grid.info.origin.position.y = -10.0
        grid.data = [0] * (200 * 200)
        pub = node.create_publisher(OccupancyGrid, '/occupancy_grid', 1)
        node.create_timer(0.2, lambda: pub.publish(grid))
        client = node.create_client(
            Trigger, '/lifecycle_manager_navigation/is_active')

        active = False
        deadline = time.monotonic() + 60.0
        while not active and time.monotonic() < deadline:
            assert launch.poll() is None, 'the launch ended early'
            if client.wait_for_service(timeout_sec=0.0):
                future = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
                active = future.done() and future.result().success
            rclpy.spin_once(node, timeout_sec=0.1)

        assert active, 'Nav2 did not become active within 60 s'
        assert SERVERS <= set(node.get_node_names())
        processes = _server_processes(launch.pid)
        assert (len(processes) == 1) == one_process, processes
        node.destroy_node()
    finally:
        launch.send_signal(signal.SIGINT)
        try:
            launch.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
        rclpy.shutdown()
        print(log.read_text())          # pytest shows it when the test fails
    assert 'process has died' not in log.read_text()
