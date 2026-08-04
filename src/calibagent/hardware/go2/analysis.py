"""Pre-registered paired statistical primitives for P8 confirmatory analysis."""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from calibagent.hardware.go2.handoff import HandoffIntegrityError


@dataclass(frozen=True)
class NavFixedEffectRow:
    block_id: str
    map_id: str
    method_id: str
    value: float


@dataclass(frozen=True)
class TwoMapFixedEffectResult:
    left_method_id: str
    right_method_id: str
    map_ids: tuple[str, str]
    block_count: int
    observation_count: int
    left_minus_right: float
    standard_error: float
    residual_degrees_of_freedom: int
    design_rank: int


def fit_two_map_block_fixed_effect(
    rows: Sequence[NavFixedEffectRow],
    *,
    left_method_id: str,
    right_method_id: str,
) -> TwoMapFixedEffectResult:
    """Fit value ~ method + map + block on an exact paired two-map design."""

    if left_method_id == right_method_id:
        raise ValueError("fixed-effect contrast requires two distinct methods")
    maps = tuple(sorted({row.map_id for row in rows}))
    blocks = tuple(sorted({row.block_id for row in rows}))
    methods = {row.method_id for row in rows}
    if len(maps) != 2 or not blocks or methods != {left_method_id, right_method_id}:
        raise HandoffIntegrityError("fixed-effect input is not an exact two-map/two-method design")
    observed: dict[tuple[str, str, str], float] = {}
    for row in rows:
        if not math.isfinite(row.value):
            raise HandoffIntegrityError("fixed-effect outcome is non-finite")
        key = (row.block_id, row.map_id, row.method_id)
        if key in observed:
            raise HandoffIntegrityError("fixed-effect cell is duplicated")
        observed[key] = row.value
    expected = {
        (block_id, map_id, method_id)
        for block_id in blocks
        for map_id in maps
        for method_id in (left_method_id, right_method_id)
    }
    if set(observed) != expected:
        raise HandoffIntegrityError("fixed-effect design has a missing or extra paired cell")

    ordered = sorted(observed)
    # Intercept, left-vs-right indicator, second-map indicator, then block dummies.
    design = np.asarray(
        [
            [
                1.0,
                1.0 if method_id == left_method_id else 0.0,
                1.0 if map_id == maps[1] else 0.0,
                *(1.0 if block_id == candidate else 0.0 for candidate in blocks[1:]),
            ]
            for block_id, map_id, method_id in ordered
        ],
        dtype=np.float64,
    )
    outcome = np.asarray([observed[key] for key in ordered], dtype=np.float64)
    coefficients, _, rank, _ = np.linalg.lstsq(design, outcome, rcond=None)
    if rank != design.shape[1]:
        raise HandoffIntegrityError("fixed-effect design matrix is rank deficient")
    residual = outcome - design @ coefficients
    residual_df = len(outcome) - int(rank)
    if residual_df <= 0:
        raise HandoffIntegrityError("fixed-effect design has no residual degrees of freedom")
    residual_variance = float(residual @ residual / residual_df)
    covariance = residual_variance * np.linalg.inv(design.T @ design)
    standard_error = math.sqrt(max(0.0, float(covariance[1, 1])))
    return TwoMapFixedEffectResult(
        left_method_id,
        right_method_id,
        (maps[0], maps[1]),
        len(blocks),
        len(rows),
        float(coefficients[1]),
        standard_error,
        residual_df,
        int(rank),
    )


@dataclass(frozen=True)
class PairedBootstrapResult:
    estimate: float
    ci_low: float
    ci_high: float
    block_count: int
    replicates: int
    seed: int


def paired_block_bootstrap(
    differences: Sequence[tuple[str, float]],
    *,
    replicates: int = 10_000,
    seed: int,
    confidence_level: float = 0.95,
) -> PairedBootstrapResult:
    """PCG64 percentile bootstrap over complete paired block differences."""

    if replicates < 1 or not 0.0 < confidence_level < 1.0:
        raise ValueError("bootstrap settings are outside their frozen domains")
    if not differences:
        raise HandoffIntegrityError("paired bootstrap has no complete blocks")
    block_ids = [block_id for block_id, _ in differences]
    values = np.asarray([value for _, value in differences], dtype=np.float64)
    if block_ids != sorted(block_ids) or len(set(block_ids)) != len(block_ids):
        raise HandoffIntegrityError("paired bootstrap block IDs are duplicated or unsorted")
    if not np.all(np.isfinite(values)):
        raise HandoffIntegrityError("paired bootstrap contains non-finite effects")
    generator = np.random.Generator(np.random.PCG64(seed))
    indices = generator.integers(0, len(values), size=(replicates, len(values)))
    samples: NDArray[np.float64] = np.mean(values[indices], axis=1)
    alpha = 1.0 - confidence_level
    low, high = np.quantile(samples, [alpha / 2.0, 1.0 - alpha / 2.0], method="linear")
    return PairedBootstrapResult(
        float(np.mean(values)),
        float(low),
        float(high),
        len(values),
        replicates,
        seed,
    )


def complete_paired_differences(
    rows: Sequence[NavFixedEffectRow],
    *,
    left_method_id: str,
    right_method_id: str,
) -> tuple[tuple[str, float], ...]:
    """Average per-map paired differences while preserving the block resampling unit."""

    cells: dict[tuple[str, str], dict[str, float]] = defaultdict(dict)
    for row in rows:
        cell = cells[(row.block_id, row.map_id)]
        if row.method_id in cell or not math.isfinite(row.value):
            raise HandoffIntegrityError("paired analysis cell is duplicate or non-finite")
        cell[row.method_id] = row.value
    by_block: dict[str, list[float]] = defaultdict(list)
    for (block_id, _), methods in cells.items():
        if set(methods) != {left_method_id, right_method_id}:
            raise HandoffIntegrityError("paired analysis cell is method-incomplete")
        by_block[block_id].append(methods[left_method_id] - methods[right_method_id])
    if any(len(values) != 2 for values in by_block.values()):
        raise HandoffIntegrityError("paired NAV block does not contain exactly two maps")
    return tuple((block, float(np.mean(by_block[block]))) for block in sorted(by_block))
