"""publish_map sleeps until the card is done before it reads the map.

Needs the ROS environment of the elevation mapping container, but no GPU.
Skipped elsewhere.
"""

from unittest.mock import MagicMock

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('cupy')

from simple_elevation_mapping_cupy import (                  # noqa: E402
    simple_elevation_mapping_node as wrapper,
)


def test_sleeps_before_the_first_read(monkeypatch):
    calls = []

    class Event:
        def __init__(self, block=False):
            calls.append(f'event, block={block}')

        def record(self):
            calls.append('record')

        def synchronize(self):
            calls.append('synchronize')

    def read(node):
        calls.append('read')
        raise RuntimeError('the rest of publish_map is not needed here')

    node_class = wrapper.SimpleElevationMappingNode
    monkeypatch.setattr(wrapper.cp.cuda, 'Event', Event)
    monkeypatch.setattr(node_class, '_get_map_center', read)
    monkeypatch.setattr(node_class, 'get_logger', MagicMock())
    node = node_class.__new__(node_class)  # __init__ needs a GPU
    node._map_q = object()

    node.publish_map('elevation_map')

    assert calls == ['event, block=True', 'record', 'synchronize', 'read']
