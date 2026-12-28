"""Cells the camera has only looked across do not count as ground.

Needs the ROS environment of the elevation mapping container, but no GPU: the
map is a stand-in on numpy with the layers and calls the wrapper uses.
Skipped elsewhere.
"""

import threading
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('cupy')

from simple_elevation_mapping_cupy.simple_elevation_mapping_node import (  # noqa: E402
    SimpleElevationMappingNode,
)

N = 20
SEEN = 10       # columns with a measured height, the rest only a camera ray
HEIGHT, VALID, TRAVERSABILITY, UPPER, IS_UPPER = 0, 2, 3, 5, 6


def _dilate(height, valid, out, _mask, size):
    """Fill cells that are not valid from the nearest valid column."""
    assert size == N * N
    out[...] = height
    for row, col in np.argwhere(valid <= 0.5):
        near = np.flatnonzero(valid[row] > 0.5)
        out[row, col] = height[row, near[np.argmin(abs(near - col))]]


def _rate(ground):
    """Return 1 for flat ground, less with a step within 3 cells."""
    windows = np.lib.stride_tricks.sliding_window_view(ground, (7, 7))
    return np.exp(-np.ptp(windows, axis=(2, 3)))[None, None]


@pytest.fixture
def layers():
    layers = np.zeros((7, N, N), np.float32)
    layers[VALID, :, :SEEN] = 1.0
    layers[UPPER, :, SEEN:] = 0.3
    layers[IS_UPPER, :, SEEN:] = 1.0
    return layers


def _run(layers):
    node = SimpleElevationMappingNode.__new__(SimpleElevationMappingNode)
    node._map = SimpleNamespace(
        elevation_map=layers, cell_n=N, map_lock=threading.Lock(),
        traversability_input=np.full((N, N), 9.0, np.float32),
        traversability_mask_dummy=np.zeros((N, N), np.float32),
        dilation_filter_kernel=_dilate, traversability_filter=_rate)
    node._rate_measured_cells()
    return layers[TRAVERSABILITY, 3:-3, 3:SEEN]


def test_flat_floor_is_free_up_to_the_edge_of_the_view(layers):
    assert (_run(layers) == 1.0).all()


def test_cells_without_a_height_stay_unknown(layers):
    _run(layers)
    assert not layers[IS_UPPER].any()    # the map publishes NaN for them


def test_a_measured_step_still_counts(layers):
    layers[HEIGHT, :, SEEN - 2:SEEN] = 0.3
    assert (_run(layers)[:, -1] < 0.8).all()
