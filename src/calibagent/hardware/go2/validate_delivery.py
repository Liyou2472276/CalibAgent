"""Offline validation for P8 exported tables and the immutable input lock."""

from __future__ import annotations

import csv
import gzip
import hashlib
import io
import json
import math
from collections import Counter, defaultdict
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.export import (
    ExportIntegrityError,
    build_input_lock_manifest,
)
from calibagent.hardware.go2.table_contracts import TableContract, load_schema_contracts


class DeliveryValidationError(RuntimeError):
    """The delivery is incomplete, inconsistent, or not reproducible."""


TRUE = "true"
FALSE = "false"


@dataclass(frozen=True)
class TableValidation:
    filename: str
    row_count: int
    raw_sha256: str


@dataclass(frozen=True)
class DeliveryValidation:
    dataset_role: str
    run_id: str
    tables: tuple[TableValidation, ...]
    input_tree_sha256: str


def _read_table(path: Path) -> tuple[bytes, tuple[str, ...], list[dict[str, str]]]:
    if path.is_symlink() or not path.is_file():
        raise DeliveryValidationError(f"required exported table is missing or unsafe: {path.name}")
    raw = path.read_bytes()
    try:
        plain = gzip.decompress(raw) if path.name.endswith(".gz") else raw
        text = plain.decode("utf-8")
    except (OSError, UnicodeDecodeError) as error:
        raise DeliveryValidationError(f"cannot decode exported table {path.name}") from error
    if not text.endswith("\n") or "\r" in text:
        raise DeliveryValidationError(f"{path.name} does not use frozen UTF-8/LF encoding")
    reader = csv.DictReader(io.StringIO(text, newline=""))
    if reader.fieldnames is None:
        raise DeliveryValidationError(f"{path.name} has no header")
    rows = list(reader)
    if reader.restkey is not None and any(reader.restkey in row for row in rows):
        raise DeliveryValidationError(f"{path.name} has over-wide rows")
    return raw, tuple(reader.fieldnames), rows


def _require_boolean(row: Mapping[str, str], key: str, *, nullable: bool = False) -> None:
    allowed = {TRUE, FALSE, ""} if nullable else {TRUE, FALSE}
    if row[key] not in allowed:
        raise DeliveryValidationError(f"field {key} is not a canonical CSV boolean")


def _require_finite_cells(row: Mapping[str, str]) -> None:
    for key, value in row.items():
        if value.strip().lower() in {"nan", "+nan", "-nan", "inf", "+inf", "-inf", "infinity", "+infinity", "-infinity"}:
            raise DeliveryValidationError(f"field {key} contains a non-finite numeric token")


def _validate_primary_keys(contract: TableContract, rows: Sequence[Mapping[str, str]]) -> None:
    seen: set[tuple[str, ...]] = set()
    previous: tuple[bytes, ...] | None = None
    for row in rows:
        key = tuple(row[column] for column in contract.primary_key)
        if any(not value for value in key) or key in seen:
            raise DeliveryValidationError(f"{contract.filename} has an empty or duplicate primary key")
        seen.add(key)
        sort_key = tuple(value.encode("utf-8") for value in key)
        if previous is not None and sort_key < previous:
            raise DeliveryValidationError(f"{contract.filename} rows are not deterministically sorted")
        previous = sort_key


def _validate_attempt_common(filename: str, rows: Sequence[Mapping[str, str]]) -> None:
    for row in rows:
        for key in (
            "selected_for_export",
            "protocol_complete",
            "valid",
            "observation_available",
            "observation_valid",
            "prediction_available",
        ):
            _require_boolean(row, key, nullable=key in {"observation_valid"})
        if row["valid"] == TRUE and row["invalid_reason"]:
            raise DeliveryValidationError(f"{filename} valid row has an invalid_reason")
        if row["valid"] == FALSE and not row["invalid_reason"]:
            raise DeliveryValidationError(f"{filename} invalid row lacks invalid_reason")
        if row["observation_available"] == FALSE and row["observation_valid"]:
            raise DeliveryValidationError(f"{filename} unavailable observation claims validity")
        shift = row["shift_id"] != "NOT_APPLICABLE"
        nav_episode = row["unit_type"] in {"nav_episode", "context_return"}
        if shift and row["map_id"] != "NOT_APPLICABLE":
            raise DeliveryValidationError(f"{filename} SHIFT row carries a map")
        if not shift and not nav_episode and row["map_id"] != "NOT_APPLICABLE":
            raise DeliveryValidationError(f"{filename} non-episode NAV row carries a map")


def _validate_table_semantics(filename: str, rows: Sequence[dict[str, str]]) -> None:
    if (
        filename != "safety_events.csv"
        and rows
        and all(column in rows[0] for column in ("attempt_uid", "valid", "unit_type"))
    ):
        _validate_attempt_common(filename, rows)
    for row in rows:
        _require_finite_cells(row)
    if filename == "validation_trials.csv":
        for row in rows:
            if row["source"] != "held_out_validation" or row["posterior_transition_kind"] != "NONE" or row["posterior_transition_factor"]:
                raise DeliveryValidationError("validation row leaks into a posterior transition")
    elif filename == "attempt_ledger.csv":
        selected: set[tuple[str, str]] = set()
        for row in rows:
            for key in (
                "selected_for_export",
                "protocol_complete",
                "valid",
                "observation_available",
                "reference_valid",
                "command_log_valid",
                "safety_abort",
                "collision",
                "online_serious_safety_event",
                "serious_safety_event",
            ):
                _require_boolean(row, key, nullable=key == "observation_available")
            if row["attempt_role"] == "RERUN_TECH":
                if not row["retry_of_attempt_uid"] or not row["retry_request_uuid"]:
                    raise DeliveryValidationError("technical retry lacks immutable lineage")
            elif row["retry_of_attempt_uid"] or row["retry_request_uuid"]:
                raise DeliveryValidationError("PRIMARY attempt claims technical retry lineage")
            if row["selected_for_export"] == TRUE:
                if row["protocol_complete"] != TRUE:
                    raise DeliveryValidationError("selected attempt is not protocol complete")
                selected_key = (row["dataset_role"], row["scientific_unit_id"])
                if selected_key in selected:
                    raise DeliveryValidationError("scientific unit has multiple selected attempts")
                selected.add(selected_key)
    elif filename == "nominal_restore_sentinel_metrics.csv":
        sentinel_groups: dict[str, list[dict[str, str]]] = defaultdict(list)
        for row in rows:
            sentinel_groups[row["verification_set_id"]].append(row)
        for group in sentinel_groups.values():
            if len(group) != 2 or len({row["sentinel_id"] for row in group}) != 2:
                raise DeliveryValidationError("sentinel verification set does not contain two sentinels")
            if len({row["set_passed"] for row in group}) != 1:
                raise DeliveryValidationError("sentinel verification set has inconsistent verdicts")
    elif filename == "shift_recovery_metrics.csv":
        phases: Counter[tuple[str, str, str]] = Counter()
        for row in rows:
            phases[(row["session_id"], row["method_id"], row["recovery_trial"] + ":" + row["phase"])] += 1
            if row["phase"] == "recovery" and row["rolling_rmse"]:
                raise DeliveryValidationError("recovery row defines validation-only rolling RMSE")
            if row["phase"] == "validation" and row["posterior_transition_kind"] != "NONE":
                raise DeliveryValidationError("SHIFT validation row updates the model")
        if any(count != 1 for count in phases.values()):
            raise DeliveryValidationError("SHIFT recovery phase row is duplicated")
    elif filename == "safety_events.csv":
        for row in rows:
            _require_boolean(row, "decision_available")
            _require_boolean(row, "zero_publish_available")
            if row["zero_publish_available"] == TRUE and row["decision_available"] != TRUE:
                raise DeliveryValidationError("zero publication exists without a decision")
            if row["decision_available"] == TRUE and not row["decision_timestamp_ns"]:
                raise DeliveryValidationError("safety decision timestamp is missing")
            if row["zero_publish_available"] == TRUE:
                if not row["zero_command_timestamp_ns"] or not row["zero_command_latency_ms"]:
                    raise DeliveryValidationError("zero publication timing is incomplete")
                decision = int(row["decision_timestamp_ns"])
                zero = int(row["zero_command_timestamp_ns"])
                expected = (zero - decision) / 1e6
                if expected < 0 or not math.isclose(float(row["zero_command_latency_ms"]), expected, abs_tol=1e-12):
                    raise DeliveryValidationError("zero-command latency is inconsistent")
            elif row["zero_command_timestamp_ns"] or row["zero_command_latency_ms"]:
                raise DeliveryValidationError("missing zero publication has invented timing")
    elif filename == "posterior_index.csv":
        posterior_groups: dict[tuple[str, str, str, str], list[dict[str, str]]] = defaultdict(list)
        for row in rows:
            posterior_key = (row["run_id"], row["session_id"], row["method_id"], row["shift_id"])
            posterior_groups[posterior_key].append(row)
        for group in posterior_groups.values():
            versions = [int(row["posterior_version"]) for row in group]
            if versions != list(range(len(group))):
                raise DeliveryValidationError("posterior version chain has a gap or is unsorted")
            if group[0]["posterior_transition_kind"] != "INITIAL":
                raise DeliveryValidationError("posterior chain does not start at INITIAL")
            if any(row["validation_leakage_check"] != TRUE for row in group):
                raise DeliveryValidationError("posterior validation leakage check failed")


def validate_exported_tables(
    delivery_root: Path, schema_root: Path
) -> tuple[TableValidation, ...]:
    contracts = load_schema_contracts(schema_root)
    exported = delivery_root / "exported"
    if exported.is_symlink() or not exported.is_dir():
        raise DeliveryValidationError("delivery exported directory is missing or unsafe")
    actual = {path.name for path in exported.iterdir()}
    if actual != set(contracts):
        raise DeliveryValidationError("exported file allowlist differs from the required eighteen")
    results = []
    for filename, contract in contracts.items():
        raw, header, rows = _read_table(exported / filename)
        if header != contract.columns or any(set(row) != set(contract.columns) for row in rows):
            raise DeliveryValidationError(f"{filename} header/row fields differ from its schema")
        _validate_primary_keys(contract, rows)
        _validate_table_semantics(filename, rows)
        results.append(TableValidation(filename, len(rows), hashlib.sha256(raw).hexdigest()))
    return tuple(results)


def validate_input_lock_manifest(delivery_root: Path) -> dict[str, object]:
    path = delivery_root / "manifests/input_lock_manifest.json"
    if path.is_symlink() or not path.is_file():
        raise DeliveryValidationError("input lock manifest is missing or unsafe")
    raw = path.read_bytes()
    try:
        value = json.loads(raw)
    except json.JSONDecodeError as error:
        raise DeliveryValidationError("input lock manifest is malformed") from error
    if not isinstance(value, dict) or canonical_json(value) != raw:
        raise DeliveryValidationError("input lock manifest is not canonical JSON")
    expected_fields = {
        "schema_version", "lock_id", "dataset_role", "run_id",
        "release_manifest_sha256", "analysis_plan_sha256", "tools_manifest_sha256",
        "environment_lock_sha256", "included_roots", "excluded_paths", "files",
        "class_indices", "total_file_count", "total_bytes", "input_tree_sha256",
        "input_lock_manifest_sha256",
    }
    if set(value) != expected_fields or value["schema_version"] != "p8.input-lock-manifest.v1":
        raise DeliveryValidationError("input lock manifest fields/schema differ")
    recorded_hash = value["input_lock_manifest_sha256"]
    if recorded_hash != semantic_sha256(value, exclude_fields=frozenset({"input_lock_manifest_sha256"})):
        raise DeliveryValidationError("input lock semantic self-hash differs")
    try:
        recomputed = build_input_lock_manifest(
            delivery_root,
            dataset_role=str(value["dataset_role"]),
            run_id=str(value["run_id"]),
            release_manifest_sha256=str(value["release_manifest_sha256"]),
            analysis_plan_sha256=str(value["analysis_plan_sha256"]),
            tools_manifest_sha256=str(value["tools_manifest_sha256"]),
            environment_lock_sha256=str(value["environment_lock_sha256"]),
        )
    except (ExportIntegrityError, TypeError, ValueError) as error:
        raise DeliveryValidationError("input tree cannot be safely rescanned") from error
    if canonical_json(recomputed) != raw:
        raise DeliveryValidationError("input tree bytes differ from the immutable lock")
    return value


def validate_delivery(
    delivery_root: Path,
    schema_root: Path,
    *,
    fixture_profile: str | None = None,
) -> DeliveryValidation:
    tables = validate_exported_tables(delivery_root, schema_root)
    lock = validate_input_lock_manifest(delivery_root)
    role = str(lock["dataset_role"])
    if fixture_profile is not None and (fixture_profile != "mini" or role != "TEST_FIXTURE"):
        raise DeliveryValidationError("mini fixture profile is restricted to TEST_FIXTURE")
    if role != "TEST_FIXTURE":
        expected = {
            "DEV": {"calibration_trials.csv": 510, "validation_trials.csv": 320, "episode_metrics.csv": 80},
            "CONFIRM": {"calibration_trials.csv": 3060, "validation_trials.csv": 1920, "episode_metrics.csv": 480},
        }.get(role)
        if expected is None:
            raise DeliveryValidationError("delivery dataset role is unsupported")
        observed = {table.filename: table.row_count for table in tables}
        for filename, count in expected.items():
            if observed[filename] != count:
                raise DeliveryValidationError(f"{filename} cardinality differs from {role} protocol")
    return DeliveryValidation(role, str(lock["run_id"]), tables, str(lock["input_tree_sha256"]))
