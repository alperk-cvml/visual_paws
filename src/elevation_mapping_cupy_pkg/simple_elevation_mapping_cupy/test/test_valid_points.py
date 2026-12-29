"""The wrapper hands the card the same points as the CPU filter it replaces.

Needs the ROS environment of the elevation mapping container, but no GPU:
NumPy stands in for CuPy. Skipped elsewhere.
"""

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('cupy')

from sensor_msgs.msg import PointCloud2, PointField          # noqa: E402

from elevation_mapping_cupy.elevation_mapping_node import (  # noqa: E402
    _pointcloud2_xyz_f32,
)
from simple_elevation_mapping_cupy import (                  # noqa: E402
    simple_elevation_mapping_node as wrapper,
)


def _cloud(names='xyz', step=16, dense=False, datatype=PointField.FLOAT32):
    """A 6x5 cloud with NaN and infinity in single coordinates."""
    size = 8 if datatype == PointField.FLOAT64 else 4
    values = np.random.default_rng(0).normal(size=(30, step // size))
    values[3] = np.nan
    values[7, 1], values[11, 2], values[12, 0] = np.nan, np.inf, -np.inf
    msg = PointCloud2(height=6, width=5, point_step=step, row_step=5 * step,
                      is_dense=dense)
    msg.fields = [PointField(name=name, offset=size * i, datatype=datatype,
                             count=1) for i, name in enumerate(names)]
    msg.data = values.astype(f'f{size}').tobytes()
    return msg


@pytest.fixture(autouse=True)
def numpy_for_cupy(monkeypatch):
    monkeypatch.setattr(wrapper, 'cp', np)


@pytest.mark.parametrize('cloud', [
    {}, {'step': 12}, {'step': 32}, {'dense': True}, {'names': 'zyx'},
    {'names': 'ixyz'}], ids=str)
def test_same_points_as_before(cloud):
    msg = _cloud(**cloud)
    points, before = wrapper._valid_points(msg), _pointcloud2_xyz_f32(msg)
    assert points.dtype == np.float32
    assert points.shape == before.shape
    assert points.tobytes() == before.tobytes()


def test_invalid_points_are_dropped():
    assert len(wrapper._valid_points(_cloud())) == 30 - 4


@pytest.mark.parametrize('cloud', [
    {'names': 'xy'}, {'datatype': PointField.FLOAT64, 'step': 24}], ids=str)
def test_unusable_cloud_is_refused(cloud):
    with pytest.raises(ValueError):
        wrapper._valid_points(_cloud(**cloud))
