from __future__ import annotations

import json
from pathlib import Path

import pytest

from calibagent.hardware.go2.analysis import (
    NavFixedEffectRow,
    complete_paired_differences,
    fit_two_map_block_fixed_effect,
    paired_block_bootstrap,
)
from calibagent.hardware.go2.export import (
    INCLUDED_ROOTS,
    build_input_lock_manifest,
    export_tables,
    write_input_lock_manifest,
)
from calibagent.hardware.go2.handoff import HandoffIntegrityError
from calibagent.hardware.go2.replay import load_raw_trial, observation_sha256, replay_raw_trial
from calibagent.hardware.go2.table_contracts import TABLE_CONTRACTS
from calibagent.hardware.go2.validate_delivery import validate_delivery
from calibagent.measurement.pipeline import MeasurementConfig, MeasurementPipeline

FIXTURE_ROOT = Path(__file__).with_name("fixtures")
SCHEMA_ROOT = Path("schemas/p8/exported_tables")


def _analysis_rows():
    rows = []
    for block_index, block in enumerate(("B01", "B02", "B03")):
        for map_index, map_id in enumerate(("real_offset_slalom", "real_weighted_arc")):
            nuisance = block_index * 0.25 + map_index * 0.1
            rows.append(NavFixedEffectRow(block, map_id, "B8_full", nuisance - 0.4))
            rows.append(NavFixedEffectRow(block, map_id, "B0_raw", nuisance))
    return tuple(rows)


def _build_delivery(root: Path) -> None:
    export_tables(root, SCHEMA_ROOT, {contract.filename: () for contract in TABLE_CONTRACTS})
    for included in INCLUDED_ROOTS:
        directory = root / included
        directory.mkdir(parents=True, exist_ok=True)
        if included != "exported":
            (directory / "fixture.bin").write_bytes(included.encode())
    manifest = build_input_lock_manifest(
        root,
        dataset_role="TEST_FIXTURE",
        run_id="P8-GOLDEN-MINI",
        release_manifest_sha256="a" * 64,
        analysis_plan_sha256="b" * 64,
        tools_manifest_sha256="c" * 64,
        environment_lock_sha256="d" * 64,
    )
    write_input_lock_manifest(root, manifest)


def test_golden_pipeline_replay_export_validate_analyze(tmp_path) -> None:
    expected = json.loads((FIXTURE_ROOT / "golden_expected.json").read_bytes())
    raw = load_raw_trial(FIXTURE_ROOT / "mini_raw_trial.json")
    config = MeasurementConfig(
        min_samples=10,
        max_timestamp_gap_s=0.11,
        min_steady_ratio=0.0,
    )
    direct = MeasurementPipeline(config).process(raw.to_raw())
    replayed = replay_raw_trial(
        raw,
        expected_observation_sha256=expected["observation_sha256"],
        measurement_config=config,
    )
    assert observation_sha256(direct) == observation_sha256(replayed)

    delivery = tmp_path / "delivery"
    delivery.mkdir()
    _build_delivery(delivery)
    validation = validate_delivery(delivery, SCHEMA_ROOT, fixture_profile="mini")

    rows = _analysis_rows()
    fixed = fit_two_map_block_fixed_effect(
        rows,
        left_method_id="B8_full",
        right_method_id="B0_raw",
    )
    differences = complete_paired_differences(
        rows,
        left_method_id="B8_full",
        right_method_id="B0_raw",
    )
    bootstrap = paired_block_bootstrap(differences, replicates=1_000, seed=8006)

    actual = {
        "dataset_role": validation.dataset_role,
        "run_id": validation.run_id,
        "table_count": len(validation.tables),
        "observation_sha256": observation_sha256(replayed),
        "fixed_effect": fixed.left_minus_right,
        "bootstrap_estimate": bootstrap.estimate,
        "bootstrap_ci": [bootstrap.ci_low, bootstrap.ci_high],
    }
    assert set(expected) == {
        "atol",
        "bootstrap_ci",
        "bootstrap_estimate",
        "dataset_role",
        "fixed_effect",
        "observation_sha256",
        "rtol",
        "run_id",
        "table_count",
    }
    for key in ("dataset_role", "observation_sha256", "run_id", "table_count"):
        assert actual[key] == expected[key]
    tolerance = {"rel": float(expected["rtol"]), "abs": float(expected["atol"])}
    for key in ("fixed_effect", "bootstrap_estimate", "bootstrap_ci"):
        assert actual[key] == pytest.approx(expected[key], **tolerance)


@pytest.mark.parametrize("missing_index", [0, 5, 11])
def test_golden_two_map_analysis_rejects_missing_cells(missing_index) -> None:
    rows = _analysis_rows()
    with pytest.raises(HandoffIntegrityError, match="missing"):
        fit_two_map_block_fixed_effect(
            rows[:missing_index] + rows[missing_index + 1 :],
            left_method_id="B8_full",
            right_method_id="B0_raw",
        )
