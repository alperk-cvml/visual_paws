"""The wrapper packs a map layer into the same message as its parent class.

Needs the ROS environment of the elevation mapping container, but no GPU.
Skipped elsewhere.
"""

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('cupy')

from rclpy.serialization import serialize_message            # noqa: E402

from elevation_mapping_cupy.elevation_mapping_node import (  # noqa: E402
    ElevationMappingNode,
)
from simple_elevation_mapping_cupy.simple_elevation_mapping_node import (  # noqa: E402
    SimpleElevationMappingNode,
)

# More rows than columns, so that swapped axes show.
LAYER = np.random.default_rng(0).normal(size=(7, 5)).astype(np.float32)
WITH_NAN = np.where(LAYER > 0.5, np.float32(np.nan), LAYER)
LAYERS = {
    'float32': LAYER,
    'nan': WITH_NAN,
    'float64': LAYER.astype(np.float64),
    'int32': (LAYER * 10).astype(np.int32),
    'bool': LAYER > 0.0,
    'flipped': WITH_NAN[::-1, ::-1],
    'transposed': WITH_NAN.T,
    'empty': LAYER[:0, :0],
}


@pytest.fixture
def node():
    """The node without its __init__, which needs a GPU."""
    return SimpleElevationMappingNode.__new__(SimpleElevationMappingNode)


@pytest.mark.parametrize('layout', ['gridmap_column', 'row_major'])
@pytest.mark.parametrize('name', LAYERS)
def test_same_bytes_as_the_parent(node, name, layout):
    parent = ElevationMappingNode._numpy_to_multiarray(
        node, LAYERS[name], layout)
    ours = node._numpy_to_multiarray(LAYERS[name], layout)
    assert serialize_message(ours) == serialize_message(parent)


def test_message_keeps_its_own_copy(node):
    layer = LAYER.copy()
    msg = node._numpy_to_multiarray(layer)
    layer[:] = 0.0  # the node reuses its buffer for the next layer
    assert list(msg.data) == LAYER.flatten(order='F').tolist()


def test_unknown_layout_is_refused(node):
    with pytest.raises(ValueError):
        node._numpy_to_multiarray(LAYER, 'diagonal')
