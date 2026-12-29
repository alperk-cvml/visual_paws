"""OpenCV semi-global block matching on a rectified pair (the ``sgbm`` backend).

The pessimistic counterpart to ``gt_noise``: a classical matcher on rendered
images has holes on low-texture surfaces, edge bleeding and no learned fill,
so real ZED neural depth should fall between the two. Output follows the
same contract as :mod:`stereo_depth.zed_model` (NaN / ±inf, ZED-scale
confidence where higher means less confident).

Confidence here comes from local image texture, the main driver of a block
matcher's reliability: ``confidence = confidence_base · texture_ref / texture``,
clipped to 1..100, where ``texture`` is the mean Sobel gradient magnitude over
the matching block.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class SgbmParams:
    min_depth: float = 0.3
    max_depth: float = 15.0
    downscale: int = 2              # match at 1/downscale resolution (speed)
    block_size: int = 5             # odd, px at the working resolution
    uniqueness_ratio: int = 10
    speckle_window_size: int = 100
    speckle_range: int = 2
    disp12_max_diff: int = 1
    confidence_base: float = 10.0
    texture_ref: float = 20.0       # grey levels / px treated as "well textured"
    confidence_threshold: float = 100.0

    def validate(self) -> None:
        if not 0.0 < self.min_depth < self.max_depth:
            raise ValueError('need 0 < min_depth < max_depth')
        if self.downscale < 1:
            raise ValueError('downscale must be >= 1')
        if self.block_size < 1 or self.block_size % 2 == 0:
            raise ValueError('block_size must be a positive odd number')


def num_disparities(fx: float, baseline: float, min_depth: float) -> int:
    """Disparity search range covering ``min_depth``, a multiple of 16."""
    return max(16, int(math.ceil(fx * baseline / min_depth / 16.0)) * 16)


class SgbmMatcher:
    def __init__(self, params: SgbmParams):
        params.validate()
        self.params = params
        self._matcher = None
        self._key = None

    def _get(self, n_disp: int):
        if self._key != n_disp:
            p = self.params
            area = p.block_size * p.block_size
            self._matcher = cv2.StereoSGBM_create(
                minDisparity=0,
                numDisparities=n_disp,
                blockSize=p.block_size,
                P1=8 * area,
                P2=32 * area,
                disp12MaxDiff=p.disp12_max_diff,
                uniquenessRatio=p.uniqueness_ratio,
                mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
            )
            self._key = n_disp
        return self._matcher

    def compute(self, left: np.ndarray, right: np.ndarray, fx: float, baseline: float,
                publish_downscale: int = 1) -> tuple[np.ndarray, np.ndarray]:
        """Depth and confidence registered to ``left``, float32.

        With ``publish_downscale`` k > 1 they have 1/k of the input size: the
        same pixels a publish-time ``[::k, ::k]`` would keep.
        """
        p = self.params
        height, width = left.shape[:2]
        grey = [cv2.cvtColor(img, cv2.COLOR_RGB2GRAY) if img.ndim == 3 else img
                for img in (left, right)]
        if p.downscale > 1:
            size = (width // p.downscale, height // p.downscale)
            grey = [cv2.resize(g, size, interpolation=cv2.INTER_AREA) for g in grey]
        fx_work = fx / p.downscale
        n_disp = num_disparities(fx_work, baseline, p.min_depth)
        # OpenCV leaves the first n_disp columns empty at every depth; padding
        # moves them out of the image. A block that matches into the padding
        # has no match in the right image: not measured. Speckles are filtered
        # after that, so that no small islands of such matches stay behind.
        padded = [cv2.copyMakeBorder(g, 0, 0, n_disp, 0, cv2.BORDER_REPLICATE)
                  for g in grey]
        raw = self._get(n_disp).compute(*padded)[:, n_disp:].copy()  # 1/16 px
        match_x = 16 * np.arange(raw.shape[1]) - raw
        raw[match_x < 16 * (p.block_size // 2)] = -16
        cv2.filterSpeckles(raw, -16, p.speckle_window_size, 16 * p.speckle_range)
        raw = raw.astype(np.float32) / 16.0

        # Texture: mean gradient magnitude over the matching block.
        gx = cv2.Sobel(grey[0], cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(grey[0], cv2.CV_32F, 0, 1, ksize=3)
        texture = cv2.blur(cv2.magnitude(gx, gy), (p.block_size, p.block_size))
        confidence = np.clip(
            p.confidence_base * p.texture_ref / np.maximum(texture, 1e-3), 1.0, 100.0)

        disparity = raw * p.downscale  # back to full-resolution pixels
        valid = raw > 0.0
        depth = np.full(disparity.shape, np.nan, np.float32)
        depth[valid] = fx * baseline / disparity[valid]
        depth[valid & (depth < p.min_depth)] = -np.inf
        depth[valid & (depth > p.max_depth)] = np.inf
        depth[confidence > p.confidence_threshold] = np.nan
        confidence = confidence.astype(np.float32)
        confidence[~np.isfinite(depth)] = 100.0

        # Everything above is per matched pixel, so only the result is resized.
        size = (width // publish_downscale, height // publish_downscale)
        if size != depth.shape[::-1]:
            depth, confidence = (cv2.resize(a, size, interpolation=cv2.INTER_NEAREST)
                                 for a in (depth, confidence))
        return depth, confidence
