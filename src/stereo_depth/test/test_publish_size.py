"""The sgbm backend hands over the published size without changing a value."""

import numpy as np
import pytest

from stereo_depth.sgbm import SgbmMatcher, SgbmParams

FX = 264.0
BASELINE = 0.12
WIDTH, HEIGHT, DISPARITY = 320, 240, 20


def _pair():
    """A random texture seen by a rectified pair, constant disparity."""
    rng = np.random.default_rng(0)
    texture = rng.integers(0, 256, (HEIGHT, WIDTH + DISPARITY), dtype=np.uint8)
    rgb = np.repeat(texture[..., None], 3, axis=2)
    return rgb[:, :WIDTH], rgb[:, DISPARITY:]


@pytest.mark.parametrize('matching', [1, 2])
@pytest.mark.parametrize('publishing', [2, 4])
def test_publish_downscale_keeps_the_same_pixels(matching, publishing):
    """The smaller output is the subsampled full-size one."""
    left, right = _pair()
    matcher = SgbmMatcher(SgbmParams(downscale=matching))
    full = matcher.compute(left, right, FX, BASELINE)
    small = matcher.compute(left, right, FX, BASELINE, publish_downscale=publishing)
    assert np.isfinite(small[0]).mean() > 0.5
    for a, b in zip(full, small):
        assert a.shape == (HEIGHT, WIDTH) and b.dtype == np.float32
        # NaN and inf must match too; rtol because cv2.magnitude of OpenCV 5
        # does not repeat itself to the last bit.
        np.testing.assert_allclose(a[::publishing, ::publishing], b, rtol=1e-6)
