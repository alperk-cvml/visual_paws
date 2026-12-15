"""Per-range-bin depth error accounting."""

import math

import numpy as np
import pytest

from stereo_depth.metrics import RangeBinErrors, match_resolution


def _ref():
    ref = np.empty((4, 6), np.float32)
    ref[:2] = 0.5   # bin 0
    ref[2:] = 2.5   # bin 1
    return ref


def test_perfect_estimate():
    errors = RangeBinErrors([0.3, 1.0, 3.0])
    errors.add(_ref(), _ref())
    for row in errors.summary():
        assert row['completeness'] == 1.0
        assert row['bias'] == 0.0 and row['rmse'] == 0.0


def test_bias_and_completeness():
    est = _ref() + 0.1
    est[3, :3] = np.nan       # 3 of 12 far pixels unmeasured
    est[2, 0] = np.inf        # and one marked too far
    errors = RangeBinErrors([0.3, 1.0, 3.0])
    errors.add(_ref(), est)
    near, far = errors.summary()
    assert near['bias'] == pytest.approx(0.1)
    assert far['completeness'] == pytest.approx(8 / 12)
    assert far['rmse'] == pytest.approx(0.1, abs=1e-6)
    assert far['abs_rel'] == pytest.approx(0.1 / 2.5, rel=1e-5)


def test_out_of_range_reference_is_ignored_and_empty_bins_are_nan():
    ref = np.full((2, 2), 50.0, np.float32)
    errors = RangeBinErrors([0.3, 1.0])
    errors.add(ref, ref)
    row = errors.summary()[0]
    assert row['n_ref'] == 0 and math.isnan(row['completeness'])


def test_downscaled_estimate_is_matched_by_subsampling():
    ref = np.arange(16, dtype=np.float32).reshape(4, 4)
    est = ref[::2, ::2].copy()
    np.testing.assert_array_equal(match_resolution(ref, est), est)
    with pytest.raises(ValueError):
        match_resolution(ref, np.zeros((3, 3), np.float32))
