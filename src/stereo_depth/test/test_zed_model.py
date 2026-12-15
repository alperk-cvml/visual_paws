"""The ZED-like error model: noise statistics, invalid regions, output contract."""

import numpy as np
import pytest

from stereo_depth.zed_model import (
    ZedModelParams,
    disparity_from_depth,
    occlusion_mask,
    simulate,
)

FX = 528.0
BASELINE = 0.12
SHAPE = (240, 320)


def _wall(depth: float) -> np.ndarray:
    return np.full(SHAPE, depth, np.float32)


def _interior(array: np.ndarray, margin: int = 80) -> np.ndarray:
    # Skip the left border, which has no right-image match.
    return array[20:-20, margin:-20]


@pytest.mark.parametrize('depth', [1.0, 3.0, 6.0])
def test_depth_noise_follows_the_stereo_model(depth):
    params = ZedModelParams(noise_correlation_px=0.0, edge_noise_gain=1.0)
    rng = np.random.default_rng(0)
    out, _ = simulate(_wall(depth), FX, BASELINE, params, rng)
    values = _interior(out)
    assert np.isfinite(values).all()
    expected = depth ** 2 * params.disparity_noise_px / (FX * BASELINE)
    assert values.std() == pytest.approx(expected, rel=0.1)
    assert abs(values.mean() - depth) < 3 * expected


def test_correlated_noise_keeps_its_std_and_is_smooth():
    depth = 3.0
    expected = depth ** 2 * 0.25 / (FX * BASELINE)
    white, _ = simulate(_wall(depth), FX, BASELINE,
                        ZedModelParams(noise_correlation_px=0.0, edge_noise_gain=1.0),
                        np.random.default_rng(1))
    smooth, _ = simulate(_wall(depth), FX, BASELINE,
                         ZedModelParams(noise_correlation_px=3.0, edge_noise_gain=1.0),
                         np.random.default_rng(1))
    # Correlated noise averages over fewer independent samples, so its sample
    # std over one frame is a looser estimate.
    assert _interior(smooth).std() == pytest.approx(expected, rel=0.3)

    def neighbour_corr(a):
        a = _interior(a) - _interior(a).mean()
        return float((a[:, 1:] * a[:, :-1]).mean() / a.var())

    assert neighbour_corr(white) < 0.1
    assert neighbour_corr(smooth) > 0.8


def test_occlusion_strip_left_of_a_foreground_box():
    depth = _wall(4.0)
    depth[:, 200:260] = 1.0  # a nearer box
    disparity = disparity_from_depth(depth, FX, BASELINE)
    occluded = occlusion_mask(disparity)
    jump = disparity[0, 200] - disparity[0, 199]  # ≈ 47.5 px
    row = occluded[100]
    strip = np.flatnonzero(row[100:200]) + 100
    assert strip.max() == 199
    assert abs(len(strip) - jump) <= 1.5
    assert not row[200:].any()
    # Left border: no match in the right image.
    assert row[: int(disparity[0, 0]) - 1].all()


def test_output_contract_nan_and_inf():
    depth = _wall(3.0)
    depth[:, :40] = np.inf          # sky
    depth[:20, :] = 0.1             # too close
    depth[-20:, :] = 25.0           # too far
    out, confidence = simulate(depth, FX, BASELINE, ZedModelParams(),
                               np.random.default_rng(2))
    assert np.isposinf(out[-10, 200])
    assert np.isneginf(out[10, 200])
    assert np.isposinf(out[100, 10])
    # Invalid pixels are maximally unconfident.
    assert (confidence[~np.isfinite(out)] == 100.0).all()
    assert (confidence >= 1.0).all() and (confidence <= 100.0).all()


def test_edges_are_dropped_and_less_confident():
    depth = _wall(4.0)
    depth[:, 200:] = 2.0
    params = ZedModelParams()
    out, confidence = simulate(depth, FX, BASELINE, params, np.random.default_rng(3))
    assert np.isnan(out[100, 200:202]).all()
    near = confidence[100, 205]
    far = confidence[100, 300]
    assert far == pytest.approx(params.confidence_base, rel=0.05)
    assert near > 1.5 * far


def test_grazing_ground_is_not_an_edge():
    """Flat ground seen by a level camera 0.205 m up: no discontinuities.

    Its relative depth step per row exceeds 5% beyond ~3.5 m, which a
    relative-depth edge test mistook for edges; its disparity step is a
    constant B/h ≈ 0.59 px per row at every range.
    """
    height = 0.205
    rows = np.arange(SHAPE[0], dtype=np.float32)[:, None] - SHAPE[0] / 2
    with np.errstate(divide='ignore'):
        ground = np.where(rows > 0, FX * height / rows, np.inf)
    depth = np.broadcast_to(ground, SHAPE).astype(np.float32)
    out, _ = simulate(depth, FX, BASELINE, ZedModelParams(), np.random.default_rng(5))
    far = (depth > 3.0) & (depth < 10.0)
    far[:, :80] = False  # left border has no right-image match
    assert far.sum() > 1000
    assert np.isfinite(out[far]).mean() > 0.95


def test_downscaled_model_keeps_depth_statistics():
    depth = 3.0
    params = ZedModelParams(noise_correlation_px=0.0, edge_noise_gain=1.0)
    big = np.full((480, 640), depth, np.float32)
    out, confidence = simulate(big, FX, BASELINE, params, np.random.default_rng(4),
                               downscale=2)
    assert out.shape == (240, 320) and confidence.shape == (240, 320)
    expected = depth ** 2 * params.disparity_noise_px / (FX * BASELINE)
    assert _interior(out).std() == pytest.approx(expected, rel=0.1)
    # The invalid left border scales with the image: d/2 px at half resolution.
    border = FX * BASELINE / depth / 2
    assert np.isnan(out[100, : int(border) - 1]).all()
    assert np.isfinite(out[100, int(border) + 2:]).all()


def test_seeded_runs_are_identical():
    a, _ = simulate(_wall(2.0), FX, BASELINE, ZedModelParams(), np.random.default_rng(7))
    b, _ = simulate(_wall(2.0), FX, BASELINE, ZedModelParams(), np.random.default_rng(7))
    np.testing.assert_array_equal(a, b)
