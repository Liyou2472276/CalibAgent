from __future__ import annotations

import pytest

from calibagent.hardware.go2 import analysis
from calibagent.hardware.go2.analysis import (
    NavFixedEffectRow,
    complete_paired_differences,
    fit_two_map_block_fixed_effect,
    paired_block_bootstrap,
)
from calibagent.hardware.go2.handoff import HandoffIntegrityError


def design_rows():
    rows = []
    for block_index, block in enumerate(("B01", "B02", "B03")):
        for map_index, map_id in enumerate(("map_a", "map_b")):
            nuisance = block_index * 0.3 + map_index * 0.2
            rows.append(NavFixedEffectRow(block, map_id, "full", nuisance - 0.4))
            rows.append(NavFixedEffectRow(block, map_id, "raw", nuisance))
    return tuple(rows)


def test_two_map_block_fixed_effect_recovers_method_contrast() -> None:
    result = fit_two_map_block_fixed_effect(
        design_rows(), left_method_id="full", right_method_id="raw"
    )

    assert result.map_ids == ("map_a", "map_b")
    assert result.block_count == 3
    assert result.observation_count == 12
    assert result.left_minus_right == pytest.approx(-0.4)
    assert result.standard_error == pytest.approx(0.0, abs=1e-14)


def test_two_map_fixed_effect_rejects_missing_duplicate_and_nonfinite_cells() -> None:
    rows = design_rows()
    with pytest.raises(HandoffIntegrityError, match="missing"):
        fit_two_map_block_fixed_effect(rows[:-1], left_method_id="full", right_method_id="raw")
    with pytest.raises(HandoffIntegrityError, match="duplicated"):
        fit_two_map_block_fixed_effect((*rows, rows[0]), left_method_id="full", right_method_id="raw")
    nonfinite = (*rows[:-1], NavFixedEffectRow("B03", "map_b", "raw", float("inf")))
    with pytest.raises(HandoffIntegrityError, match="non-finite"):
        fit_two_map_block_fixed_effect(nonfinite, left_method_id="full", right_method_id="raw")


def test_paired_bootstrap_preserves_block_and_is_seed_deterministic() -> None:
    differences = complete_paired_differences(
        design_rows(), left_method_id="full", right_method_id="raw"
    )
    first = paired_block_bootstrap(differences, replicates=200, seed=8006)
    second = paired_block_bootstrap(differences, replicates=200, seed=8006)

    assert differences == (("B01", -0.4), ("B02", -0.4), ("B03", -0.4))
    assert first == second
    assert first.estimate == pytest.approx(-0.4)


def test_analysis_primitives_reject_every_invalid_design_class(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    rows = design_rows()
    with pytest.raises(ValueError, match="distinct"):
        fit_two_map_block_fixed_effect(rows, left_method_id="full", right_method_id="full")
    with pytest.raises(HandoffIntegrityError, match="exact two-map"):
        fit_two_map_block_fixed_effect((), left_method_id="full", right_method_id="raw")

    real_lstsq = analysis.np.linalg.lstsq

    def rank_deficient(*args: object, **kwargs: object):
        coefficients, residuals, _rank, singular = real_lstsq(*args, **kwargs)
        return coefficients, residuals, 0, singular

    monkeypatch.setattr(analysis.np.linalg, "lstsq", rank_deficient)
    with pytest.raises(HandoffIntegrityError, match="rank deficient"):
        fit_two_map_block_fixed_effect(rows, left_method_id="full", right_method_id="raw")

    for kwargs in ({"replicates": 0}, {"confidence_level": 1.0}):
        with pytest.raises(ValueError, match="settings"):
            paired_block_bootstrap((('B01', 1.0),), seed=1, **kwargs)
    with pytest.raises(HandoffIntegrityError, match="no complete"):
        paired_block_bootstrap((), seed=1)
    with pytest.raises(HandoffIntegrityError, match="duplicated or unsorted"):
        paired_block_bootstrap((('B02', 1.0), ('B01', 2.0)), seed=1)
    with pytest.raises(HandoffIntegrityError, match="duplicated or unsorted"):
        paired_block_bootstrap((('B01', 1.0), ('B01', 2.0)), seed=1)
    with pytest.raises(HandoffIntegrityError, match="non-finite"):
        paired_block_bootstrap((('B01', float("nan")),), seed=1)


def test_complete_pairs_reject_duplicate_nonfinite_incomplete_and_one_map() -> None:
    row = NavFixedEffectRow("B01", "map_a", "full", 1.0)
    for invalid in (
        (row, row),
        (NavFixedEffectRow("B01", "map_a", "full", float("inf")),),
    ):
        with pytest.raises(HandoffIntegrityError, match="duplicate or non-finite"):
            complete_paired_differences(invalid, left_method_id="full", right_method_id="raw")
    with pytest.raises(HandoffIntegrityError, match="method-incomplete"):
        complete_paired_differences((row,), left_method_id="full", right_method_id="raw")
    with pytest.raises(HandoffIntegrityError, match="exactly two maps"):
        complete_paired_differences(
            (row, NavFixedEffectRow("B01", "map_a", "raw", 2.0)),
            left_method_id="full",
            right_method_id="raw",
        )
