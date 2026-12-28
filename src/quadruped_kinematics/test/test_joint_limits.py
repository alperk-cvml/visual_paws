"""The joint limits must agree with the xacro properties in the URDF."""

import re
from pathlib import Path

import pytest

from quadruped_kinematics import JOINT_MAX, JOINT_MIN

URDF = Path(__file__).resolve().parents[2] / 'quadruped_gazebo' / 'urdf' / 'quadruped.urdf.xacro'


@pytest.mark.skipif(not URDF.exists(), reason='source tree layout required')
def test_urdf_joint_limits_match_python():
    found = dict(re.findall(r'name="(\w+_(?:min|max))"\s+value="([^"]+)"', URDF.read_text()))
    for i, joint in enumerate(('hip_roll', 'hip_pitch', 'knee')):
        assert float(found[f'{joint}_min']) == JOINT_MIN[i]
        assert float(found[f'{joint}_max']) == JOINT_MAX[i]
