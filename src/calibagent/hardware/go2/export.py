"""Deterministic P8 handoff-table export and immutable input locking."""

from __future__ import annotations

import csv
import gzip
import hashlib
import io
import json
import math
import os
import tempfile
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from typing import Any

from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.table_contracts import TableContract, load_schema_contracts

INCLUDED_ROOTS = (
    "exported",
    "frozen_release",
    "manifests/bag_metadata",
    "manifests/run_manifests",
    "maps",
    "metadata",
    "posterior",
    "protocol_artifacts",
    "raw",
    "reference",
)
EXCLUDED_PATHS = (
    "analysis",
    "checksums.sha256",
    "manifests/delivery_manifest.json",
    "manifests/input_lock_manifest.json",
    "protocol_artifacts/*/post_lock",
)


class ExportIntegrityError(RuntimeError):
    """The sealed source cannot be exported without losing protocol integrity."""


def _utf8_key(value: str) -> bytes:
    return value.encode("utf-8")


def _csv_cell(value: object) -> str:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ExportIntegrityError("P8 export cannot encode NaN or infinity")
        return canonical_json(value).decode("utf-8")
    if isinstance(value, str):
        value.encode("utf-8")
        return value
    if isinstance(value, (Mapping, Sequence)) and not isinstance(value, (bytes, bytearray)):
        return canonical_json(value).decode("utf-8")
    raise ExportIntegrityError(f"unsupported P8 CSV value type: {type(value).__name__}")


def _table_bytes(contract: TableContract, rows: Sequence[Mapping[str, object]]) -> bytes:
    prepared: list[tuple[tuple[str, ...], tuple[str, ...]]] = []
    seen: set[tuple[str, ...]] = set()
    required = set(contract.columns)
    for row in rows:
        if set(row) != required:
            missing = sorted(required - set(row))
            extra = sorted(set(row) - required)
            raise ExportIntegrityError(
                f"{contract.filename} row fields differ: missing={missing}, extra={extra}"
            )
        cells = tuple(_csv_cell(row[column]) for column in contract.columns)
        by_name = dict(zip(contract.columns, cells, strict=True))
        key = tuple(by_name[column] for column in contract.primary_key)
        if any(not component for component in key) or key in seen:
            raise ExportIntegrityError(f"{contract.filename} has an empty or duplicate primary key")
        seen.add(key)
        prepared.append((key, cells))
    prepared.sort(key=lambda item: tuple(_utf8_key(value) for value in item[0]))
    stream = io.StringIO(newline="")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(contract.columns)
    writer.writerows(cells for _, cells in prepared)
    return stream.getvalue().encode("utf-8")


def _gzip_bytes(raw: bytes) -> bytes:
    destination = io.BytesIO()
    with gzip.GzipFile(filename="", fileobj=destination, mode="wb", mtime=0) as stream:
        stream.write(raw)
    return destination.getvalue()


def _write_atomic(path: Path, raw: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_symlink() or path.parent.is_symlink():
        raise ExportIntegrityError("P8 export destination cannot be a symlink")
    if path.exists():
        raise FileExistsError(f"P8 export refuses to overwrite {path}")
    descriptor, temporary_name = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    temporary = Path(temporary_name)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        directory_fd = os.open(path.parent, os.O_RDONLY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        if temporary.exists():
            temporary.unlink()


@dataclass(frozen=True)
class ExportedTable:
    relative_path: str
    raw_sha256: str
    row_count: int
    size_bytes: int


def export_tables(
    delivery_root: Path,
    schema_root: Path,
    tables: Mapping[str, Sequence[Mapping[str, object]]],
) -> tuple[ExportedTable, ...]:
    """Write all and only the eighteen tables with deterministic row and gzip bytes."""

    contracts = load_schema_contracts(schema_root)
    if set(tables) != set(contracts):
        raise ExportIntegrityError("export input does not contain the exact eighteen-table allowlist")
    exported_root = delivery_root / "exported"
    if exported_root.exists():
        raise FileExistsError("P8 exported directory must be new")
    exported_root.mkdir(parents=True)
    results: list[ExportedTable] = []
    for filename in contracts:
        contract = contracts[filename]
        plain = _table_bytes(contract, tables[filename])
        raw = _gzip_bytes(plain) if filename.endswith(".gz") else plain
        path = exported_root / filename
        _write_atomic(path, raw)
        results.append(
            ExportedTable(
                path.relative_to(delivery_root).as_posix(),
                hashlib.sha256(raw).hexdigest(),
                len(tables[filename]),
                len(raw),
            )
        )
    return tuple(results)


def _safe_relative_file(root: Path, path: Path) -> str:
    if path.is_symlink() or not path.is_file():
        raise ExportIntegrityError("input lock encountered a symlink or non-regular leaf")
    relative = path.relative_to(root).as_posix()
    pure = PurePosixPath(relative)
    if pure.is_absolute() or not pure.parts or any(part in {"", ".", ".."} for part in pure.parts):
        raise ExportIntegrityError("input lock encountered an unsafe relative path")
    return relative


def _is_excluded(relative: str) -> bool:
    if relative in EXCLUDED_PATHS[:-1] or relative.startswith("analysis/"):
        return True
    parts = PurePosixPath(relative).parts
    return len(parts) >= 3 and parts[0] == "protocol_artifacts" and "post_lock" in parts[2:]


def _artifact_class(relative: str) -> tuple[str, str]:
    parts = PurePosixPath(relative).parts
    if parts[0] == "protocol_artifacts" and len(parts) >= 3:
        return f"protocol:{parts[2]}", "/".join(parts[:3])
    if parts[0] == "exported":
        return "exported_table", "exported"
    if len(parts) >= 2 and f"{parts[0]}/{parts[1]}" in INCLUDED_ROOTS:
        root_path = f"{parts[0]}/{parts[1]}"
        return root_path.replace("/", ":"), root_path
    return parts[0], parts[0]


def _class_index_sha256(files: Sequence[Mapping[str, object]]) -> str:
    refs = [
        {
            "relative_path": row["relative_path"],
            "semantic_sha256": row["semantic_sha256"],
            "raw_sha256": row["raw_sha256"],
            "size_bytes": row["size_bytes"],
            "schema_version": row["schema_version"],
        }
        for row in files
    ]
    refs.sort(key=lambda row: (str(row["semantic_sha256"]), str(row["relative_path"])))
    return hashlib.sha256(canonical_json(refs)).hexdigest()


def _recorded_size(row: Mapping[str, object]) -> int:
    value = row["size_bytes"]
    if not isinstance(value, int):
        raise ExportIntegrityError("input-lock size is not an integer")
    return value


def build_input_lock_manifest(
    delivery_root: Path,
    *,
    dataset_role: str,
    run_id: str,
    release_manifest_sha256: str,
    analysis_plan_sha256: str,
    tools_manifest_sha256: str,
    environment_lock_sha256: str,
) -> dict[str, Any]:
    """Scan frozen inputs and build the exact deterministic pre-analysis lock object."""

    if dataset_role not in {"DEV", "CONFIRM", "TEST_FIXTURE"} or not run_id:
        raise ValueError("input lock role or run ID is invalid")
    provenance = (
        release_manifest_sha256,
        analysis_plan_sha256,
        tools_manifest_sha256,
        environment_lock_sha256,
    )
    if any(len(value) != 64 or any(character not in "0123456789abcdef" for character in value) for value in provenance):
        raise ValueError("input lock provenance requires lowercase SHA-256 values")
    files: list[dict[str, object]] = []
    seen_relative: set[str] = set()
    for included in INCLUDED_ROOTS:
        included_path = delivery_root / included
        if included_path.is_symlink() or not included_path.is_dir():
            raise ExportIntegrityError(f"required input-lock root is unavailable: {included}")
        for path in sorted(included_path.rglob("*")):
            if path.is_dir():
                if path.is_symlink():
                    raise ExportIntegrityError("input lock cannot traverse symlink directories")
                continue
            relative = _safe_relative_file(delivery_root, path)
            if _is_excluded(relative):
                continue
            if relative in seen_relative:
                raise ExportIntegrityError("normalized input-lock path is duplicated")
            seen_relative.add(relative)
            raw = path.read_bytes()
            digest = hashlib.sha256(raw).hexdigest()
            artifact_class, _ = _artifact_class(relative)
            schema_version = "p8.raw-bytes.v1"
            if path.suffix == ".json":
                try:
                    value = json.loads(raw)
                except json.JSONDecodeError:
                    pass
                else:
                    if isinstance(value, dict) and isinstance(value.get("schema_version"), str):
                        schema_version = value["schema_version"]
            files.append(
                {
                    "relative_path": relative,
                    "artifact_class": artifact_class,
                    "schema_version": schema_version,
                    "semantic_sha256": digest,
                    "raw_sha256": digest,
                    "size_bytes": len(raw),
                }
            )
    files.sort(key=lambda row: _utf8_key(str(row["relative_path"])))
    groups: dict[tuple[str, str], list[dict[str, object]]] = {}
    for row in files:
        artifact_class, root_path = _artifact_class(str(row["relative_path"]))
        groups.setdefault((artifact_class, root_path), []).append(row)
    class_indices = []
    for (artifact_class, root_path), group in sorted(groups.items()):
        class_indices.append(
            {
                "artifact_class": artifact_class,
                "root_path": root_path,
                "expected_logical_ref_count": len(group),
                "actual_logical_ref_count": len(group),
                "unique_object_count": len(group),
                "total_bytes": sum(_recorded_size(row) for row in group),
                "class_index_sha256": _class_index_sha256(group),
                "journal_event_count": 0,
            }
        )
    total_bytes = sum(_recorded_size(row) for row in files)
    tree = {
        "dataset_role": dataset_role,
        "run_id": run_id,
        "release_manifest_sha256": release_manifest_sha256,
        "analysis_plan_sha256": analysis_plan_sha256,
        "tools_manifest_sha256": tools_manifest_sha256,
        "environment_lock_sha256": environment_lock_sha256,
        "included_roots": list(INCLUDED_ROOTS),
        "excluded_paths": list(EXCLUDED_PATHS),
        "files": files,
        "class_indices": class_indices,
        "total_file_count": len(files),
        "total_bytes": total_bytes,
    }
    input_tree_sha256 = hashlib.sha256(canonical_json(tree)).hexdigest()
    manifest: dict[str, Any] = {
        "schema_version": "p8.input-lock-manifest.v1",
        "lock_id": f"P8-INPUT-{input_tree_sha256[:16]}",
        **tree,
        "input_tree_sha256": input_tree_sha256,
    }
    manifest["input_lock_manifest_sha256"] = semantic_sha256(manifest)
    return manifest


def write_input_lock_manifest(delivery_root: Path, manifest: Mapping[str, object]) -> Path:
    path = delivery_root / "manifests/input_lock_manifest.json"
    _write_atomic(path, canonical_json(manifest))
    return path
