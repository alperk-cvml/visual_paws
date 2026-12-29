"""The occupancy grid is made from the layer and thresholds of our config file.

grid_map_visualization ignores a key in the wrong place without a word and
takes its default. So start it with the file, give it a map, read the grid.
Needs the ROS environment of the elevation mapping container, but no GPU.
Skipped elsewhere.
"""

import os
from pathlib import Path
import subprocess
import time

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('grid_map_msgs')
packages = pytest.importorskip('ament_index_python.packages')

import rclpy                                                 # noqa: E402
import yaml                                                  # noqa: E402
from grid_map_msgs.msg import GridMap                        # noqa: E402
from nav_msgs.msg import OccupancyGrid                       # noqa: E402
from rclpy.executors import SingleThreadedExecutor           # noqa: E402
from std_msgs.msg import Float32MultiArray, MultiArrayDimension  # noqa: E402

CONFIG = (Path(__file__).resolve().parents[1]
          / 'config' / 'grid_map_visualization.yaml')
PARAMETERS = yaml.safe_load(CONFIG.read_text())[
    'grid_map_visualization']['ros__parameters']
DOMAIN = 97  # not the robot's: its Nav2 must not read this grid


def _layer(values):
    """One row along x, so that the grid's cells come in reverse order."""
    msg = Float32MultiArray(data=values)
    msg.layout.dim = [
        MultiArrayDimension(label='column_index', size=1, stride=len(values)),
        MultiArrayDimension(label='row_index', size=len(values),
                            stride=len(values)),
    ]
    return msg


@pytest.fixture
def visualizer():
    try:
        prefix = packages.get_package_prefix('grid_map_visualization')
    except packages.PackageNotFoundError:
        pytest.skip('grid_map_visualization is not installed')
    process = subprocess.Popen([
        f'{prefix}/lib/grid_map_visualization/grid_map_visualization',
        '--ros-args', '-r', '__node:=grid_map_visualization',
        '--params-file', str(CONFIG), '-p', 'use_sim_time:=false',
    ], env={**os.environ, 'ROS_DOMAIN_ID': str(DOMAIN)})
    yield process
    process.terminate()
    process.wait(timeout=10)


def _grid_of(layers):
    """The grid that comes out for a map with these layers."""
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=DOMAIN)
    node = rclpy.create_node('occupancy_grid_config_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    grids = []
    node.create_subscription(
        OccupancyGrid, '/occupancy_grid', grids.append, 1)
    publisher = node.create_publisher(GridMap, PARAMETERS['grid_map_topic'], 1)
    count = len(next(iter(layers.values())))
    msg = GridMap(layers=list(layers), data=[_layer(v) for v in
                                             layers.values()])
    msg.header.frame_id = 'map'
    msg.info.resolution = 0.1
    msg.info.length_x, msg.info.length_y = 0.1 * count, 0.1
    msg.info.pose.orientation.w = 1.0
    try:
        end = time.monotonic() + 20.0
        while not grids and time.monotonic() < end:
            publisher.publish(msg)
            executor.spin_once(timeout_sec=0.2)
        assert grids, 'no occupancy grid within 20 s'
        return list(grids[0].data)[::-1]
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_grid_follows_the_layer_and_thresholds_of_the_file(visualizer):
    entry = PARAMETERS['occupancy_grid']
    wanted = entry.get('params', entry)
    free, lethal = wanted['data_min'], wanted['data_max']
    cells = [free, (free + lethal) / 2, lethal, float('nan')]
    # The ground is level: whatever this grid shows comes from the layer.
    grid = _grid_of({'elevation': [0.0] * len(cells),
                     wanted['layer']: cells})
    assert grid[0] == 0 and grid[2] == 100 and grid[3] == -1
    assert grid[1] == pytest.approx(50, abs=1)
