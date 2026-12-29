"""Pass/fail limits for the depth score, one set per backend.

``gt_noise`` and ``sgbm`` fail in different ways, so each is held to its own
limits (``config/thresholds.json``); a shared set would either hide a
regression in one or always fail the other. A limit entry names a range bin
and any of ``completeness_min``, ``rmse_max`` (m) and ``abs_bias_max`` (m).
"""

from __future__ import annotations

import json
from pathlib import Path

LIMITS = ('completeness_min', 'rmse_max', 'abs_bias_max')


def load_thresholds(path: str | Path) -> dict[str, list[dict]]:
    """``{backend: [limit entries]}``; raises ValueError on a malformed file."""
    data = json.loads(Path(path).read_text())
    if not isinstance(data, dict):
        raise ValueError(f'{path}: expected a mapping of backend to limits')
    for backend, entries in data.items():
        for entry in entries:
            unknown = set(entry) - {'range', *LIMITS}
            if 'range' not in entry or len(entry['range']) != 2 or unknown:
                raise ValueError(f'{path}: bad {backend} entry {entry}')
    return data


def check(bins: list[dict], limits: list[dict]) -> dict:
    """Compare ``RangeBinErrors.summary()`` rows with one backend's limits.

    ``passed`` is False when any limit is broken, and also when a limited bin
    was never scored: a run that saw nothing there has shown nothing.
    """
    rows = {tuple(float(v) for v in row['range']): row for row in bins}
    failures = []
    for entry in limits:
        key = tuple(float(v) for v in entry['range'])
        row = rows.get(key)
        label = f'{key[0]:g}-{key[1]:g} m'
        if row is None or not row['n_ref']:
            failures.append(f'{label}: not scored')
            continue
        completeness = row['completeness']
        if 'completeness_min' in entry and completeness < entry['completeness_min']:
            failures.append(
                f'{label}: completeness {completeness:.3f} < {entry["completeness_min"]:g}')
        if completeness == 0.0:
            # No valid pixel, so rmse and bias are NaN and compare False.
            failures.append(f'{label}: no valid depth')
            continue
        if 'rmse_max' in entry and row['rmse'] > entry['rmse_max']:
            failures.append(f'{label}: rmse {row["rmse"]:.4f} m > {entry["rmse_max"]:g} m')
        if 'abs_bias_max' in entry and abs(row['bias']) > entry['abs_bias_max']:
            failures.append(
                f'{label}: |bias| {abs(row["bias"]):.4f} m > {entry["abs_bias_max"]:g} m')
    return {'passed': not failures, 'failures': failures}
