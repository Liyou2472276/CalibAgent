from __future__ import annotations

import gzip
import json
from pathlib import Path

import pytest

import calibagent.hardware.go2.export as exporter
from calibagent.hardware.go2.export import ExportIntegrityError, export_tables
from calibagent.hardware.go2.table_contracts import (
    CONTRACT_BY_FILENAME,
    TABLE_CONTRACTS,
    load_schema_contracts,
    schema_document,
    write_schema_documents,
)

SCHEMA_ROOT = Path("schemas/p8/exported_tables")


def empty_tables():
    return {contract.filename: () for contract in TABLE_CONTRACTS}


def test_eighteen_handoff_schemas_are_closed_and_share_the_normative_columns() -> None:
    loaded = load_schema_contracts(SCHEMA_ROOT)

    assert len(loaded) == 18
    assert set(loaded) == set(CONTRACT_BY_FILENAME)
    samples = loaded["calibration_samples.csv.gz"]
    assert "model_input_wz" in samples.columns
    assert "post_transform_wz" in samples.columns


def test_schema_materializer_is_idempotent_and_loader_rejects_drift(tmp_path) -> None:
    root = tmp_path / "schemas"
    write_schema_documents(root)
    first = {path.name: path.read_bytes() for path in root.iterdir()}
    write_schema_documents(root)
    assert {path.name: path.read_bytes() for path in root.iterdir()} == first
    assert schema_document(TABLE_CONTRACTS[0])["additionalProperties"] is False

    extra = root / "extra.schema.json"
    extra.write_text("{}")
    with pytest.raises(ValueError, match="allowlist"):
        load_schema_contracts(root)
    extra.unlink()

    target = root / "session_metadata.schema.json"
    value = json.loads(target.read_bytes())
    value["additionalProperties"] = True
    target.write_text(json.dumps(value))
    with pytest.raises(ValueError, match="closed"):
        load_schema_contracts(root)

    write_schema_documents(root)
    value = json.loads(target.read_bytes())
    value["x-p8-primary-key"] = ["run_id"]
    target.write_text(json.dumps(value))
    with pytest.raises(ValueError, match="normative"):
        load_schema_contracts(root)


def test_export_is_byte_deterministic_including_gzip_header(tmp_path) -> None:
    first = tmp_path / "first"
    second = tmp_path / "second"
    first.mkdir()
    second.mkdir()

    export_tables(first, SCHEMA_ROOT, empty_tables())
    export_tables(second, SCHEMA_ROOT, empty_tables())

    for contract in TABLE_CONTRACTS:
        left = (first / "exported" / contract.filename).read_bytes()
        right = (second / "exported" / contract.filename).read_bytes()
        assert left == right
        if contract.filename.endswith(".gz"):
            assert gzip.decompress(left).decode().splitlines()[0] == ",".join(contract.columns)


def test_export_rejects_missing_table_unknown_column_nonfinite_and_overwrite(tmp_path) -> None:
    missing = empty_tables()
    missing.pop("posterior_index.csv")
    with pytest.raises(ExportIntegrityError, match="eighteen"):
        export_tables(tmp_path / "missing", SCHEMA_ROOT, missing)

    bad = empty_tables()
    contract = CONTRACT_BY_FILENAME["session_metadata.csv"]
    row = {column: "x" for column in contract.columns}
    row["time_offset_ms"] = float("nan")
    bad[contract.filename] = (row,)
    (tmp_path / "nonfinite").mkdir()
    with pytest.raises(ExportIntegrityError, match="NaN"):
        export_tables(tmp_path / "nonfinite", SCHEMA_ROOT, bad)

    root = tmp_path / "overwrite"
    root.mkdir()
    export_tables(root, SCHEMA_ROOT, empty_tables())
    with pytest.raises(FileExistsError, match="must be new"):
        export_tables(root, SCHEMA_ROOT, empty_tables())


def test_csv_encoding_and_primary_key_guards_cover_closed_value_domain() -> None:
    assert exporter._csv_cell(None) == ""
    assert exporter._csv_cell(True) == "true"
    assert exporter._csv_cell(False) == "false"
    assert exporter._csv_cell(3) == "3"
    assert exporter._csv_cell(0.5) == "0.5"
    assert exporter._csv_cell({"b": 2, "a": 1}) == '{"a":1,"b":2}'
    with pytest.raises(ExportIntegrityError, match="unsupported"):
        exporter._csv_cell(b"bytes")

    contract = CONTRACT_BY_FILENAME["session_metadata.csv"]
    missing = {column: "x" for column in contract.columns[:-1]}
    with pytest.raises(ExportIntegrityError, match="fields differ"):
        exporter._table_bytes(contract, [missing])
    empty_key = {column: "x" for column in contract.columns}
    empty_key["session_id"] = ""
    with pytest.raises(ExportIntegrityError, match="primary key"):
        exporter._table_bytes(contract, [empty_key])
    duplicate = {column: "x" for column in contract.columns}
    with pytest.raises(ExportIntegrityError, match="primary key"):
        exporter._table_bytes(contract, [duplicate, duplicate])


def test_input_lock_rejects_bad_identity_hash_root_and_atomic_symlink(tmp_path) -> None:
    kwargs = dict(
        dataset_role="TEST_FIXTURE",
        run_id="run",
        release_manifest_sha256="a" * 64,
        analysis_plan_sha256="b" * 64,
        tools_manifest_sha256="c" * 64,
        environment_lock_sha256="d" * 64,
    )
    with pytest.raises(ValueError, match="role"):
        exporter.build_input_lock_manifest(tmp_path, **{**kwargs, "dataset_role": "OTHER"})
    with pytest.raises(ValueError, match="SHA-256"):
        exporter.build_input_lock_manifest(
            tmp_path, **{**kwargs, "release_manifest_sha256": "NOT-A-HASH"}
        )
    with pytest.raises(ExportIntegrityError, match="unavailable"):
        exporter.build_input_lock_manifest(tmp_path, **kwargs)

    target = tmp_path / "target"
    target.mkdir()
    parent_link = tmp_path / "parent-link"
    parent_link.symlink_to(target, target_is_directory=True)
    with pytest.raises(ExportIntegrityError, match="symlink"):
        exporter._write_atomic(parent_link / "artifact", b"content")
    existing = target / "artifact"
    existing.write_bytes(b"old")
    with pytest.raises(FileExistsError, match="overwrite"):
        exporter._write_atomic(existing, b"new")


def test_artifact_class_and_exclusion_are_not_glob_guesses() -> None:
    assert exporter._is_excluded("analysis/result.json")
    assert exporter._is_excluded("checksums.sha256")
    assert exporter._is_excluded("protocol_artifacts/run/post_lock/data.json")
    assert not exporter._is_excluded("protocol_artifacts/run/journal/event_journal.jsonl")
    assert exporter._artifact_class("exported/a.csv") == ("exported_table", "exported")
    assert exporter._artifact_class("manifests/bag_metadata/a.json") == (
        "manifests:bag_metadata",
        "manifests/bag_metadata",
    )
    assert exporter._artifact_class("protocol_artifacts/run/journal/a.json") == (
        "protocol:journal",
        "protocol_artifacts/run/journal",
    )
