"""ZED-like stereo depth from ground-truth depth (the ``gt_noise`` backend).

The ZED SDK cannot ingest Gazebo images, so the simulation reproduces the
ZED's *output contract* rather than its algorithm:

* depth in metres, registered to the left camera;
* the ZED's invalid-pixel conventions: ``NaN`` where no depth was measured
  (occlusions, left border, discontinuities), ``-inf`` closer than the minimum
  depth, ``+inf`` beyond the maximum depth;
* a confidence map on the ZED's scale, 1..100, where **higher means less
  confident** (the SDK's ``confidence_threshold`` drops pixels above it).

Errors are generated where stereo produces them, in disparity space:

``d = f·B / Z``
    Disparity (px). Additive disparity noise of std ``σ_d`` becomes depth
    noise ``σ_Z ≈ Z²·σ_d / (f·B)``: error grows with the square of range.
Spatial correlation
    Neural / SGM depth is smooth, not per-pixel white. The noise is low-pass
    filtered (Gaussian, ``noise_correlation_px``) and renormalised so the
    per-pixel std stays ``σ_d``.
Occlusion
    A left-image pixel whose right-image projection is hidden behind a nearer
    surface has no match: ``d(u+k) − d(u) ≥ k`` for some ``k > 0``. Pixels
    whose match falls left of the right image (``u − d < 0``) have none either.
Discontinuities
    Matching windows straddling a depth edge produce "flying pixels". An edge
    is a disparity jump above ``edge_disparity_jump_px`` between neighbours:
    disparity, not relative depth, because flat ground has a constant
    disparity gradient (B/h px per row) at every range while its depth
    gradient grows with distance. Pixels within ``edge_invalid_px`` of an
    edge are dropped, and the noise rises towards edges over ``edge_band_px``
    by up to ``edge_noise_gain``.

All parameters are assumptions until fitted to real ZED recordings (stereo
pipeline Step 5). Confidence is tied to the local noise scale:
``confidence = confidence_base · s`` with ``σ_d(u, v) = σ_d · s``, so a
consumer can recover the per-pixel disparity std as
``σ_d · confidence / confidence_base``.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class ZedModelParams:
    min_depth: float = 0.3            # m, ZED 2i 2.1 mm rated minimum
    max_depth: float = 15.0           # m, zed-ros2-wrapper default for zed2i
    disparity_noise_px: float = 0.25  # σ_d, px (assumption; fit in Step 5)
    noise_correlation_px: float = 3.0  # Gaussian σ of the noise low-pass, px (0 = white)
    edge_disparity_jump_px: float = 2.0  # neighbour disparity jump marking a depth edge, px
    edge_invalid_px: int = 2          # pixels dropped on each side of an edge
    edge_band_px: float = 8.0         # distance over which edge noise decays, px
    edge_noise_gain: float = 3.0      # noise multiplier right at an edge
    confidence_base: float = 10.0     # confidence value where s = 1
    confidence_threshold: float = 100.0  # drop pixels with confidence above this (ZED semantics)

    def validate(self) -> None:
        if not 0.0 < self.min_depth < self.max_depth:
            raise ValueError('need 0 < min_depth < max_depth')
        if self.disparity_noise_px < 0.0 or self.noise_correlation_px < 0.0:
            raise ValueError('noise parameters must be non-negative')
        if self.edge_noise_gain < 1.0:
            raise ValueError('edge_noise_gain must be >= 1')
        if not 1.0 <= self.confidence_base <= 100.0:
            raise ValueError('confidence_base must be in [1, 100]')


def disparity_from_depth(depth: np.ndarray, fx: float, baseline: float) -> np.ndarray:
    """Disparity in px; 0 where depth is not a positive finite number."""
    disparity = np.zeros(depth.shape, np.float32)
    good = np.isfinite(depth) & (depth > 0.0)
    disparity[good] = fx * baseline / depth[good]
    return disparity


def occlusion_mask(disparity: np.ndarray) -> np.ndarray:
    """Left-image pixels with no visible match in the right image.

    Left pixel ``u`` projects to ``u − d(u)`` in the right image. It is hidden
    if a pixel ``u' > u`` projects at or left of it with larger disparity,
    i.e. ``max_{u'>u} (d(u') − u') ≥ d(u) − u``. A reverse running maximum
    evaluates that for every pixel in O(width).
    """
    height, width = disparity.shape
    columns = np.arange(width, dtype=np.float32)
    shifted = disparity - columns  # d(u) − u
    # Strictly-right running max: reverse cumulative max, then shift by one.
    reverse_max = np.maximum.accumulate(shifted[:, ::-1], axis=1)[:, ::-1]
    right_max = np.full_like(shifted, -np.inf)
    right_max[:, :-1] = reverse_max[:, 1:]
    occluded = (right_max >= shifted) & (disparity > 0.0)
    # The match falls outside the right image.
    occluded |= (columns - disparity < 0.0) & (disparity > 0.0)
    return occluded


def depth_edges(disparity: np.ndarray, jump_px: float) -> np.ndarray:
    """Pixels on either side of a disparity discontinuity (4-neighbourhood).

    ``disparity`` is 0 where depth was not measurable; a measurable pixel
    next to an unmeasurable one (e.g. ground against sky) is an edge too.
    """
    finite = disparity > 0.0
    safe = np.asarray(disparity, np.float32)
    edges = np.zeros(safe.shape, bool)
    # (first, second) neighbour views along rows, then along columns; views,
    # not copies, so this stays cheap at 1280x720.
    pairs = (
        (np.s_[:-1, :], np.s_[1:, :]),
        (np.s_[:, :-1], np.s_[:, 1:]),
    )
    for first, second in pairs:
        a, b = safe[first], safe[second]
        fa, fb = finite[first], finite[second]
        jump = np.abs(a - b) > jump_px
        jump &= fa & fb
        jump |= fa ^ fb
        edges[first] |= jump
        edges[second] |= jump
    return edges


def _correlated_noise(shape, sigma_px: float, rng: np.random.Generator) -> np.ndarray:
    """Zero-mean, unit-std noise with Gaussian spatial correlation."""
    white = rng.standard_normal(shape, dtype=np.float32)
    if sigma_px <= 0.0:
        return white
    # Same explicit kernel for the blur and its variance correction.
    size = int(2 * np.ceil(3 * sigma_px) + 1)
    blurred = cv2.GaussianBlur(white, (size, size), sigmaX=sigma_px, sigmaY=sigma_px,
                               borderType=cv2.BORDER_REFLECT)
    # Variance after filtering is sum(k²) for a normalised kernel k.
    kernel = cv2.getGaussianKernel(size, sigma_px).astype(np.float64)
    gain = float(np.sqrt(np.sum(np.outer(kernel, kernel) ** 2)))
    return blurred / gain


def simulate(
    depth_gt: np.ndarray,
    fx: float,
    baseline: float,
    params: ZedModelParams,
    rng: np.random.Generator,
    downscale: int = 1,
) -> tuple[np.ndarray, np.ndarray]:
    """Return ``(depth, confidence)``, float32.

    With ``downscale`` k > 1 the model runs on ``depth_gt[::k, ::k]`` with
    ``fx / k`` and returns that shape: the same pixels a publish-time
    subsample would keep, at ~1/k² of the cost. Pixel-denominated parameters
    stay in full-resolution pixels and are scaled here, so depth statistics
    do not change (σ_Z = Z²·σ_d/(f·B) is invariant when σ_d and f both scale).
    """
    if downscale < 1:
        raise ValueError('downscale must be >= 1')
    if downscale > 1:
        k = float(downscale)
        scaled = ZedModelParams(**vars(params))
        scaled.disparity_noise_px = params.disparity_noise_px / k
        scaled.noise_correlation_px = params.noise_correlation_px / k
        scaled.edge_band_px = params.edge_band_px / k
        if params.edge_invalid_px > 0:
            scaled.edge_invalid_px = max(1, int(round(params.edge_invalid_px / k)))
        return simulate(np.asarray(depth_gt)[::downscale, ::downscale],
                        fx / k, baseline, scaled, rng)
    gt = np.asarray(depth_gt, np.float32)
    focal_baseline = fx * baseline
    too_far_gt = np.isposinf(gt) | (np.isfinite(gt) & (gt > params.max_depth))
    too_close_gt = np.isneginf(gt) | (np.isfinite(gt) & (gt > 0.0) & (gt < params.min_depth))
    measurable = np.isfinite(gt) & (gt > 0.0)

    disparity = disparity_from_depth(gt, fx, baseline)
    edges = depth_edges(disparity, params.edge_disparity_jump_px)

    # Distance (px) to the nearest edge drives both dropout and noise scale.
    if edges.any():
        distance = cv2.distanceTransform((~edges).astype(np.uint8), cv2.DIST_L2, 3)
    else:
        distance = np.full(gt.shape, np.inf, np.float32)
    scale = 1.0 + (params.edge_noise_gain - 1.0) * np.exp(
        -distance / max(params.edge_band_px, 1e-6))

    noise = _correlated_noise(gt.shape, params.noise_correlation_px, rng)
    noisy_disparity = disparity + params.disparity_noise_px * scale * noise
    with np.errstate(divide='ignore', invalid='ignore'):
        depth = np.where(noisy_disparity > 0.0, focal_baseline / noisy_disparity, np.inf)
    depth = depth.astype(np.float32)

    confidence = np.clip(params.confidence_base * scale, 1.0, 100.0).astype(np.float32)

    invalid = occlusion_mask(disparity) | (distance <= params.edge_invalid_px)
    invalid |= confidence > params.confidence_threshold
    # Out-of-range surfaces report their range class (±inf), not "invalid":
    # a too-close surface's disparity also overruns the image, but the ZED
    # labels it too close.
    invalid &= measurable & ~too_close_gt & ~too_far_gt

    # Range classes follow the measured value, as the ZED's do, but a
    # surface the GT puts out of range stays out of range.
    depth[measurable & (depth < params.min_depth)] = -np.inf
    depth[measurable & (depth > params.max_depth)] = np.inf
    depth[too_far_gt | (~measurable & ~too_close_gt)] = np.inf
    depth[too_close_gt] = -np.inf
    depth[invalid] = np.nan
    confidence[~np.isfinite(depth)] = 100.0
    return depth, confidence


def expected_depth_std(depth: np.ndarray, fx: float, baseline: float,
                       disparity_noise_px: float) -> np.ndarray:
    """First-order σ_Z = Z²·σ_d / (f·B), the model's per-pixel depth std."""
    return depth ** 2 * disparity_noise_px / (fx * baseline)
