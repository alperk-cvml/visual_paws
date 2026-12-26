"""SGBM recovers a textured plane's depth and refuses textureless input."""

import numpy as np
import pytest

from stereo_depth.sgbm import SgbmMatcher, SgbmParams, num_disparities

FX = 264.0
BASELINE = 0.12
WIDTH, HEIGHT = 320, 240


def _pair(disparity: int, textured: bool = True):
    rng = np.random.default_rng(0)
    if textured:
        texture = rng.integers(0, 256, (HEIGHT, WIDTH + disparity), dtype=np.uint8)
        texture = np.repeat(np.repeat(texture[:, ::2], 2, axis=1), 1, axis=0)[:, :WIDTH + disparity]
    else:
        texture = np.full((HEIGHT, WIDTH + disparity), 128, np.uint8)
    # Rectified pair: a left pixel at x appears at x - d in the right image.
    left = texture[:, :WIDTH]
    right = texture[:, disparity:disparity + WIDTH]
    rgb = lambda g: np.repeat(g[..., None], 3, axis=2)  # noqa: E731
    return rgb(left), rgb(right)


def test_num_disparities_covers_min_depth():
    n = num_disparities(528.0, 0.12, 0.3)
    assert n % 16 == 0 and n >= 528.0 * 0.12 / 0.3


def test_textured_plane_depth_is_recovered():
    disparity = 20
    depth = FX * BASELINE / disparity  # 1.584 m
    left, right = _pair(disparity)
    matcher = SgbmMatcher(SgbmParams(downscale=1))
    out, confidence = matcher.compute(left, right, FX, BASELINE)
    region = out[20:-20, 120:-20]
    valid = np.isfinite(region)
    assert valid.mean() > 0.9
    assert np.median(region[valid]) == pytest.approx(depth, rel=0.02)
    assert np.median(confidence[20:-20, 120:-20]) < 50.0


def test_textureless_input_is_not_measured():
    left, right = _pair(20, textured=False)
    out, confidence = SgbmMatcher(SgbmParams(downscale=1)).compute(left, right, FX, BASELINE)
    assert np.isfinite(out).mean() < 0.05
    assert (confidence[~np.isfinite(out)] == 100.0).all()


def test_left_border_is_measured_up_to_the_disparity():
    """Only pixels whose match lies outside the right image are unmeasured.

    OpenCV itself leaves the whole disparity search range (here 112 px)
    empty at the left border, at every depth.
    """
    disparity = 20
    left, right = _pair(disparity)
    out, _ = SgbmMatcher(SgbmParams(downscale=1)).compute(left, right, FX, BASELINE)
    strip = out[20:-20, disparity + 5:num_disparities(FX, BASELINE, 0.3)]
    assert np.isfinite(strip).mean() > 0.9
    assert np.nanmedian(strip) == pytest.approx(FX * BASELINE / disparity, rel=0.02)
    assert np.isfinite(out[20:-20, :disparity]).mean() < 0.05
