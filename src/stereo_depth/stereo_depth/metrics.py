"""Depth error against ground truth, accumulated per range bin.

Generic: any metric depth image can be scored against any reference depth
image of the same view (the reference may be an integer multiple larger, as
when the estimate is published downscaled). Pixels are binned by their
*reference* range, so "error at 3 m" means error on surfaces that really are
3 m away.

Per bin, over all frames:
  completeness  fraction of in-range reference pixels the estimate measured
  bias          mean(est − ref), m       (scale/offset errors show here)
  mae           mean|est − ref|, m
  rmse          sqrt(mean (est − ref)²), m
  abs_rel       mean |est − ref| / ref
Non-finite estimates (NaN / ±inf, the ZED's invalid markers) count against
completeness and are excluded from the error terms.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

import numpy as np


def match_resolution(reference: np.ndarray, estimate: np.ndarray) -> np.ndarray:
    """Subsample ``reference`` to ``estimate``'s shape (integer factor only)."""
    if reference.shape == estimate.shape:
        return reference
    fy = reference.shape[0] / estimate.shape[0]
    fx = reference.shape[1] / estimate.shape[1]
    if fy != fx or fy != int(fy) or fy < 1:
        raise ValueError(
            f'reference {reference.shape} is not an integer multiple of '
            f'estimate {estimate.shape}')
    step = int(fy)
    return reference[::step, ::step]


@dataclass
class BinStats:
    n_ref: int = 0
    n_valid: int = 0
    sum_err: float = 0.0
    sum_abs: float = 0.0
    sum_sq: float = 0.0
    sum_rel: float = 0.0

    def summary(self) -> dict:
        n = self.n_valid
        return {
            'n_ref': self.n_ref,
            'completeness': self.n_valid / self.n_ref if self.n_ref else math.nan,
            'bias': self.sum_err / n if n else math.nan,
            'mae': self.sum_abs / n if n else math.nan,
            'rmse': math.sqrt(self.sum_sq / n) if n else math.nan,
            'abs_rel': self.sum_rel / n if n else math.nan,
        }


@dataclass
class RangeBinErrors:
    edges: list[float]
    bins: list[BinStats] = field(default_factory=list)
    frames: int = 0

    def __post_init__(self):
        if len(self.edges) < 2 or any(b <= a for a, b in zip(self.edges, self.edges[1:])):
            raise ValueError('bin edges must be at least two increasing values')
        self.bins = [BinStats() for _ in range(len(self.edges) - 1)]

    def add(self, reference: np.ndarray, estimate: np.ndarray) -> None:
        reference = match_resolution(np.asarray(reference, np.float32), estimate)
        estimate = np.asarray(estimate, np.float32)
        ref_ok = np.isfinite(reference) & (reference >= self.edges[0]) & (
            reference < self.edges[-1])
        index = np.digitize(reference, self.edges) - 1
        est_ok = np.isfinite(estimate) & (estimate > 0.0)
        err = estimate - reference
        for i, stats in enumerate(self.bins):
            in_bin = ref_ok & (index == i)
            both = in_bin & est_ok
            stats.n_ref += int(in_bin.sum())
            stats.n_valid += int(both.sum())
            e = err[both].astype(np.float64)
            stats.sum_err += float(e.sum())
            stats.sum_abs += float(np.abs(e).sum())
            stats.sum_sq += float((e * e).sum())
            stats.sum_rel += float((np.abs(e) / reference[both]).sum())
        self.frames += 1

    def summary(self) -> list[dict]:
        out = []
        for lo, hi, stats in zip(self.edges, self.edges[1:], self.bins):
            row = {'range': [lo, hi]}
            row.update(stats.summary())
            out.append(row)
        return out

    def table(self) -> str:
        lines = [f'{"range m":>11} {"n_ref":>10} {"compl":>6} {"bias m":>8} '
                 f'{"mae m":>8} {"rmse m":>8} {"absrel":>7}']
        for row in self.summary():
            lo, hi = row['range']
            lines.append(
                f'{lo:>5.1f}-{hi:<5.1f} {row["n_ref"]:>10d} {row["completeness"]:>6.3f} '
                f'{row["bias"]:>8.4f} {row["mae"]:>8.4f} {row["rmse"]:>8.4f} '
                f'{row["abs_rel"]:>7.4f}')
        return '\n'.join(lines)
