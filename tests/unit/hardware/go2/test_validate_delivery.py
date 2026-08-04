from __future__ import annotations

from pathlib import Path

import pytest

import calibagent.hardware.go2.validate_delivery as validator
from calibagent.hardware.go2.export import (
    INCLUDED_ROOTS,
    build_input_lock_manifest,
    export_tables,
    write_input_lock_manifest,
)
from calibagent.hardware.go2.table_contracts import TABLE_CONTRACTS
from calibagent.hardware.go2.validate_delivery import (
    DeliveryValidationError,
    validate_delivery,
    validate_exported_tables,
    validate_input_lock_manifest,
)

SCHEMA_ROOT = Path("schemas/p8/exported_tables")
SHA = "a" * 64


def common_attempt_row(filename: str, *, uid: str = "attempt-1") -> dict[str, str]:
    contract = next(item for item in TABLE_CONTRACTS if item.filename == filename)
    row = {column: "" for column in contract.columns}
    row.update(
        dataset_role="TEST_FIXTURE",
        attempt_role="PRIMARY",
        run_id="run",
        session_id="session",
        block_id="block",
        shift_id="NOT_APPLICABLE",
        map_id="NOT_APPLICABLE",
        method_id="B8_full",
        scientific_unit_id=f"unit-{uid}",
        unit_type="nav_calibration",
        attempt_uid=uid,
        attempt_index="1",
        retry_of_attempt_uid="",
        selected_for_export="true",
        protocol_complete="true",
        valid="true",
        invalid_reason="",
        observation_available="true",
        observation_valid="true",
        prediction_available="true",
    )
    return row


def build_fixture(root: Path) -> bytes:
    export_tables(root, SCHEMA_ROOT, {contract.filename: () for contract in TABLE_CONTRACTS})
    for included in INCLUDED_ROOTS:
        directory = root / included
        directory.mkdir(parents=True, exist_ok=True)
        if included != "exported":
            if included == "metadata":
                (directory / "fixture.json").write_text(
                    '{"schema_version":"p8.fixture-object.v1"}'
                )
            else:
                (directory / "fixture.bin").write_bytes(included.encode())
    post_lock = root / "protocol_artifacts/P8-GOLDEN-MINI/post_lock"
    post_lock.mkdir(parents=True)
    (post_lock / "excluded.json").write_text("{}")
    manifest = build_input_lock_manifest(
        root,
        dataset_role="TEST_FIXTURE",
        run_id="P8-GOLDEN-MINI",
        release_manifest_sha256=SHA,
        analysis_plan_sha256="b" * 64,
        tools_manifest_sha256="c" * 64,
        environment_lock_sha256="d" * 64,
    )
    path = write_input_lock_manifest(root, manifest)
    return path.read_bytes()


def test_input_lock_and_all_eighteen_tables_validate_and_rebuild_byte_exact(tmp_path) -> None:
    first = tmp_path / "first"
    second = tmp_path / "second"
    first.mkdir()
    second.mkdir()

    first_lock = build_fixture(first)
    second_lock = build_fixture(second)

    assert first_lock == second_lock
    result = validate_delivery(first, SCHEMA_ROOT, fixture_profile="mini")
    assert result.dataset_role == "TEST_FIXTURE"
    assert result.run_id == "P8-GOLDEN-MINI"
    assert len(result.tables) == 18


def test_input_lock_detects_byte_change_added_file_and_symlink(tmp_path) -> None:
    changed = tmp_path / "changed"
    changed.mkdir()
    build_fixture(changed)
    (changed / "raw/fixture.bin").write_bytes(b"changed")
    with pytest.raises(DeliveryValidationError, match="differ"):
        validate_input_lock_manifest(changed)

    added = tmp_path / "added"
    added.mkdir()
    build_fixture(added)
    (added / "posterior/orphan.bin").write_bytes(b"orphan")
    with pytest.raises(DeliveryValidationError, match="differ"):
        validate_input_lock_manifest(added)

    linked = tmp_path / "linked"
    linked.mkdir()
    build_fixture(linked)
    (linked / "raw/link").symlink_to(linked / "raw/fixture.bin")
    with pytest.raises(DeliveryValidationError, match="rescan"):
        validate_input_lock_manifest(linked)


def test_validator_rejects_missing_table_and_fixture_profile_on_production(tmp_path) -> None:
    delivery = tmp_path / "delivery"
    delivery.mkdir()
    build_fixture(delivery)
    (delivery / "exported/posterior_index.csv").unlink()
    with pytest.raises(DeliveryValidationError, match="allowlist"):
        validate_exported_tables(delivery, SCHEMA_ROOT)

    fixture = tmp_path / "profile"
    fixture.mkdir()
    build_fixture(fixture)
    lock_path = fixture / "manifests/input_lock_manifest.json"
    value = lock_path.read_text()
    assert "TEST_FIXTURE" in value


@pytest.mark.parametrize(
    ("change", "message"),
    [
        ({"valid": "false"}, "lacks invalid_reason"),
        ({"valid": "true", "invalid_reason": "REFERENCE_INVALID"}, "has an invalid_reason"),
        ({"observation_available": "false", "observation_valid": "true"}, "claims validity"),
        ({"valid": "maybe"}, "canonical CSV boolean"),
        ({"shift_id": "R1_command_gain_coupling", "map_id": "real_map"}, "SHIFT row carries"),
        ({"map_id": "real_map"}, "non-episode NAV row carries"),
    ],
)
def test_attempt_common_conditional_nullability_fails_closed(change, message) -> None:
    row = common_attempt_row("calibration_trials.csv")
    row.update(change)
    with pytest.raises(DeliveryValidationError, match=message):
        validator._validate_table_semantics("calibration_trials.csv", [row])


def test_validation_trials_require_held_out_source_and_no_update() -> None:
    row = common_attempt_row("validation_trials.csv")
    row.update(source="held_out_validation", posterior_transition_kind="NONE")
    validator._validate_table_semantics("validation_trials.csv", [row])

    for change in ({"source": "calibration"}, {"posterior_transition_kind": "MODEL_UPDATE"}, {"posterior_transition_factor": "8.0"}):
        bad = dict(row)
        bad.update(change)
        with pytest.raises(DeliveryValidationError, match="leaks"):
            validator._validate_table_semantics("validation_trials.csv", [bad])


def ledger_row(*, uid="attempt-1", unit="unit-1", role="PRIMARY") -> dict[str, str]:
    contract = next(item for item in TABLE_CONTRACTS if item.filename == "attempt_ledger.csv")
    row = {column: "" for column in contract.columns}
    row.update(
        dataset_role="TEST_FIXTURE",
        attempt_role=role,
        run_id="run",
        session_id="session",
        block_id="block",
        shift_id="NOT_APPLICABLE",
        map_id="NOT_APPLICABLE",
        method_id="B8_full",
        scientific_unit_id=unit,
        unit_type="nav_calibration",
        attempt_uid=uid,
        attempt_index="1",
        selected_for_export="true",
        protocol_complete="true",
        valid="true",
        observation_available="true",
        observation_valid="true",
        prediction_available="true",
        reference_valid="true",
        command_log_valid="true",
        safety_abort="false",
        collision="false",
        online_serious_safety_event="false",
        serious_safety_event="false",
    )
    return row


def test_attempt_ledger_retry_and_selection_rules() -> None:
    primary = ledger_row()
    validator._validate_table_semantics("attempt_ledger.csv", [primary])

    retry = ledger_row(uid="attempt-2", unit="unit-2", role="RERUN_TECH")
    retry.update(retry_of_attempt_uid="attempt-old", retry_request_uuid="request-1")
    validator._validate_table_semantics("attempt_ledger.csv", [retry])

    bad_retry = dict(retry)
    bad_retry["retry_request_uuid"] = ""
    with pytest.raises(DeliveryValidationError, match="lacks immutable lineage"):
        validator._validate_table_semantics("attempt_ledger.csv", [bad_retry])
    bad_primary = dict(primary)
    bad_primary["retry_of_attempt_uid"] = "attempt-old"
    with pytest.raises(DeliveryValidationError, match="PRIMARY"):
        validator._validate_table_semantics("attempt_ledger.csv", [bad_primary])
    incomplete = dict(primary)
    incomplete["protocol_complete"] = "false"
    with pytest.raises(DeliveryValidationError, match="not protocol complete"):
        validator._validate_table_semantics("attempt_ledger.csv", [incomplete])
    duplicate = ledger_row(uid="attempt-2")
    with pytest.raises(DeliveryValidationError, match="multiple selected"):
        validator._validate_table_semantics("attempt_ledger.csv", [primary, duplicate])


def test_sentinel_recovery_and_posterior_cross_row_rules() -> None:
    sentinel_a = common_attempt_row("nominal_restore_sentinel_metrics.csv", uid="sentinel-a")
    sentinel_a.update(verification_set_id="set-1", sentinel_id="A", set_passed="true")
    sentinel_b = common_attempt_row("nominal_restore_sentinel_metrics.csv", uid="sentinel-b")
    sentinel_b.update(verification_set_id="set-1", sentinel_id="B", set_passed="true")
    validator._validate_table_semantics(
        "nominal_restore_sentinel_metrics.csv", [sentinel_a, sentinel_b]
    )
    bad_sentinel = dict(sentinel_b)
    bad_sentinel["set_passed"] = "false"
    with pytest.raises(DeliveryValidationError, match="inconsistent"):
        validator._validate_table_semantics(
            "nominal_restore_sentinel_metrics.csv", [sentinel_a, bad_sentinel]
        )
    with pytest.raises(DeliveryValidationError, match="two sentinels"):
        validator._validate_table_semantics(
            "nominal_restore_sentinel_metrics.csv", [sentinel_a]
        )

    recovery = common_attempt_row("shift_recovery_metrics.csv", uid="recovery")
    recovery.update(recovery_trial="1", phase="recovery", posterior_transition_kind="MODEL_UPDATE")
    validation = common_attempt_row("shift_recovery_metrics.csv", uid="validation")
    validation.update(
        recovery_trial="1", phase="validation", posterior_transition_kind="NONE", rolling_rmse="0.1"
    )
    validator._validate_table_semantics("shift_recovery_metrics.csv", [recovery, validation])
    bad_recovery = dict(recovery)
    bad_recovery["rolling_rmse"] = "0.1"
    with pytest.raises(DeliveryValidationError, match="validation-only"):
        validator._validate_table_semantics("shift_recovery_metrics.csv", [bad_recovery])
    bad_validation = dict(validation)
    bad_validation["posterior_transition_kind"] = "MODEL_UPDATE"
    with pytest.raises(DeliveryValidationError, match="updates"):
        validator._validate_table_semantics("shift_recovery_metrics.csv", [bad_validation])
    with pytest.raises(DeliveryValidationError, match="duplicated"):
        validator._validate_table_semantics("shift_recovery_metrics.csv", [recovery, recovery])


def test_safety_timing_and_posterior_chain_rules() -> None:
    safety = {column: "" for column in next(item for item in TABLE_CONTRACTS if item.filename == "safety_events.csv").columns}
    safety.update(
        decision_available="true",
        zero_publish_available="true",
        decision_timestamp_ns="1000000",
        zero_command_timestamp_ns="2500000",
        zero_command_latency_ms="1.5",
    )
    validator._validate_table_semantics("safety_events.csv", [safety])
    for change, message in (
        ({"decision_available": "false"}, "without a decision"),
        ({"decision_timestamp_ns": ""}, "timestamp is missing"),
        ({"zero_command_latency_ms": "1.4"}, "inconsistent"),
        ({"zero_publish_available": "false"}, "invented timing"),
    ):
        bad = dict(safety)
        bad.update(change)
        with pytest.raises(DeliveryValidationError, match=message):
            validator._validate_table_semantics("safety_events.csv", [bad])

    contract = next(item for item in TABLE_CONTRACTS if item.filename == "posterior_index.csv")
    initial = {column: "" for column in contract.columns}
    initial.update(
        run_id="run",
        session_id="session",
        method_id="B8_full",
        shift_id="NOT_APPLICABLE",
        posterior_version="0",
        posterior_transition_kind="INITIAL",
        validation_leakage_check="true",
    )
    update = dict(initial)
    update.update(posterior_version="1", posterior_transition_kind="MODEL_UPDATE")
    validator._validate_table_semantics("posterior_index.csv", [initial, update])
    gap = dict(update)
    gap["posterior_version"] = "2"
    with pytest.raises(DeliveryValidationError, match="gap"):
        validator._validate_table_semantics("posterior_index.csv", [initial, gap])
    wrong_initial = dict(initial)
    wrong_initial["posterior_transition_kind"] = "MODEL_UPDATE"
    with pytest.raises(DeliveryValidationError, match="INITIAL"):
        validator._validate_table_semantics("posterior_index.csv", [wrong_initial])
    leakage = dict(initial)
    leakage["validation_leakage_check"] = "false"
    with pytest.raises(DeliveryValidationError, match="leakage"):
        validator._validate_table_semantics("posterior_index.csv", [leakage])


def test_table_reader_primary_key_and_finite_guards(tmp_path) -> None:
    missing = tmp_path / "missing.csv"
    with pytest.raises(DeliveryValidationError, match="missing or unsafe"):
        validator._read_table(missing)
    malformed = tmp_path / "bad.csv.gz"
    malformed.write_bytes(b"not-gzip")
    with pytest.raises(DeliveryValidationError, match="cannot decode"):
        validator._read_table(malformed)
    no_lf = tmp_path / "no_lf.csv"
    no_lf.write_bytes(b"a,b")
    with pytest.raises(DeliveryValidationError, match="UTF-8/LF"):
        validator._read_table(no_lf)

    contract = next(item for item in TABLE_CONTRACTS if item.filename == "session_metadata.csv")
    row_a = {column: "x" for column in contract.columns}
    row_b = dict(row_a)
    with pytest.raises(DeliveryValidationError, match="duplicate"):
        validator._validate_primary_keys(contract, [row_a, row_b])
    row_b["session_id"] = "a"
    row_a["session_id"] = "z"
    with pytest.raises(DeliveryValidationError, match="sorted"):
        validator._validate_primary_keys(contract, [row_a, row_b])
    with pytest.raises(DeliveryValidationError, match="non-finite"):
        validator._require_finite_cells({"metric": "NaN"})
