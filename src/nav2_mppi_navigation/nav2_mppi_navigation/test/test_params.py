"""nav2_mppi_params.yaml leaves use_sim_time to the launch argument."""

from pathlib import Path

import yaml

PARAMS = Path(__file__).parents[1] / 'config' / 'nav2_mppi_params.yaml'


def _keys(node):
    if isinstance(node, dict):
        for key, value in node.items():
            yield key
            yield from _keys(value)


def test_params_do_not_set_use_sim_time():
    # A value in this file wins over the launch argument.
    assert 'use_sim_time' not in _keys(yaml.safe_load(PARAMS.read_text()))
