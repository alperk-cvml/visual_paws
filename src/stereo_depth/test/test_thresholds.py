"""Per-backend limits: the shipped file is usable and check() cannot pass vacuously."""

import math
from pathlib import Path

import pytest

from stereo_depth.thresholds import check, load_thresholds

THRESHOLDS = Path(__file__).parents[1] / 'config' / 'thresholds.json'
LIMITS = [{'range': [1.0, 2.0], 'completeness_min': 0.9, 'rmse_max': 0.02, 'abs_bias_max': 0.01}]


def _row(**kwargs):
    row = {'range': [1.0, 2.0], 'n_ref': 100, 'completeness': 0.95, 'bias': 0.0,
           'mae': 0.01, 'rmse': 0.01, 'abs_rel': 0.01}
    row.update(kwargs)
    return [row]


def test_shipped_file_has_separate_limits_for_each_backend():
    thresholds = load_thresholds(THRESHOLDS)
    assert set(thresholds) == {'gt_noise', 'sgbm'}
    assert thresholds['gt_noise'] != thresholds['sgbm']


def test_within_limits_passes():
    assert check(_row(), LIMITS) == {'passed': True, 'failures': []}


@pytest.mark.parametrize('bad, word', [
    ({'completeness': 0.8}, 'completeness'),
    ({'rmse': 0.03}, 'rmse'),
    ({'bias': -0.02}, 'bias'),
    ({'n_ref': 0, 'completeness': math.nan}, 'not scored'),
    ({'completeness': 0.0, 'rmse': math.nan, 'bias': math.nan}, 'no valid depth'),
])
def test_each_broken_limit_fails(bad, word):
    result = check(_row(**bad), LIMITS)
    assert not result['passed']
    assert any(word in failure for failure in result['failures'])


def test_missing_bin_fails():
    assert not check([], LIMITS)['passed']


def test_malformed_entry_is_rejected(tmp_path):
    path = tmp_path / 'thresholds.json'
    path.write_text('{"sgbm": [{"range": [1.0, 2.0], "rmse_mx": 0.1}]}')
    with pytest.raises(ValueError):
        load_thresholds(path)
