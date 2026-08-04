"""Generate or validate the frozen P8 NAV and SHIFT schedules."""

from __future__ import annotations

import argparse
import csv
import hashlib
import io
import os
from dataclasses import asdict
from pathlib import Path
from typing import Any

import yaml

from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.schedule import (
    ScheduleRow,
    ShiftDateOrderRow,
    generate_nav_schedule,
    generate_shift_date_order,
    generate_shift_schedule,
)

BLOCK_COLUMNS = (
    "dataset_role",
    "run_id",
    "block_id",
    "shift_id",
    "robot_id",
    "date_slot",
    "method_position",
    "method_id",
    "map_order",
    "planned_unit_ids",
    "conditional_sentinel_unit_ids",
    "conditional_context_return_unit_ids",
    "planned_changeover_unit_ids",
    "conditional_changeover_recovery_unit_ids",
    "schedule_seed",
)
DATE_COLUMNS = (
    "dataset_role",
    "run_id",
    "date_slot",
    "date_id",
    "in_day_ordinal",
    "shift_id",
    "schedule_seed",
)


class ScheduleCliError(ValueError):
    """A schedule input or immutable output contract failed."""


def _raw_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _new_path(path: Path) -> Path:
    parent = path.parent.resolve(strict=True)
    target = parent / path.name
    if target.exists() or target.is_symlink():
        raise ScheduleCliError(f"output already exists: {target}")
    return target


def _write_new(path: Path, raw: bytes) -> None:
    target = _new_path(path)
    descriptor = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
    except BaseException:
        target.unlink(missing_ok=True)
        raise


def _load_template(path: Path, protocol: str, role: str, run_id: str) -> dict[str, Any]:
    if path.is_symlink():
        raise ScheduleCliError(f"template must not be a symlink: {path}")
    resolved = path.resolve(strict=True)
    if not resolved.is_file():
        raise ScheduleCliError(f"template is not a regular file: {path}")
    value = yaml.safe_load(resolved.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ScheduleCliError(f"template is not an object: {path}")
    expected_schema = f"p8.{protocol.lower()}-template.v1"
    if value.get("schema_version") != expected_schema:
        raise ScheduleCliError(f"wrong schema_version in {path}")
    if value.get("dataset_role") != role or value.get("run_id") != run_id:
        raise ScheduleCliError(f"role/run mismatch in {path}")
    if value.get("protocol_version") != "p8.real.v1":
        raise ScheduleCliError(f"wrong protocol_version in {path}")
    if value.get("release_root") is not None or value.get("schedule") is not None:
        raise ScheduleCliError(f"materialized config is not a template: {path}")
    return value


def _seed(path: Path, protocol: str, role: str) -> int:
    # The immutable template bytes are the seed preimage.  Twelve hex digits fit
    # exactly in IEEE-754 and keep independently frozen role/protocol streams.
    digest = _raw_sha256(path.resolve(strict=True))
    return int(hashlib.sha256(f"P8-SCHEDULE-v1\0{protocol}\0{role}\0{digest}".encode()).hexdigest()[:12], 16)


def _csv_bytes(columns: tuple[str, ...], rows: list[dict[str, object]]) -> bytes:
    stream = io.StringIO(newline="")
    writer = csv.DictWriter(stream, fieldnames=columns, lineterminator="\n")
    writer.writeheader()
    for row in rows:
        writer.writerow(row)
    return stream.getvalue().encode("utf-8")


def _block_rows(rows: tuple[ScheduleRow, ...]) -> list[dict[str, object]]:
    array_fields = {
        "map_order",
        "planned_unit_ids",
        "conditional_sentinel_unit_ids",
        "conditional_context_return_unit_ids",
        "planned_changeover_unit_ids",
        "conditional_changeover_recovery_unit_ids",
    }
    rendered: list[dict[str, object]] = []
    for item in rows:
        row = asdict(item)
        for field in array_fields:
            row[field] = canonical_json(row[field]).decode("utf-8")
        rendered.append(row)
    return rendered


def _date_rows(rows: tuple[ShiftDateOrderRow, ...]) -> list[dict[str, object]]:
    return [asdict(item) for item in rows]


def _entry(
    schedule_id: str,
    path: Path,
    seed: int,
    rows: int,
    primary: int,
    sentinel: int,
    conditional_sentinel: int,
    context_return: int,
    changeover: int,
    recovery: int,
) -> dict[str, object]:
    return {
        "schedule_id": schedule_id,
        "schedule_path": path.name,
        "schedule_sha256": _raw_sha256(path),
        "generator_version": "p8.schedule-generator.v1",
        "schedule_seed": seed,
        "expected_rows": rows,
        "planned_primary_units": primary,
        "planned_sentinel_units": sentinel,
        "maximum_conditional_sentinel_units": conditional_sentinel,
        "maximum_conditional_context_return_units": context_return,
        "planned_changeover_units": changeover,
        "maximum_conditional_changeover_recovery_units": recovery,
    }


def generate(args: argparse.Namespace) -> dict[str, object]:
    nav_path = args.nav_template.resolve(strict=True)
    shift_path = args.shift_template.resolve(strict=True)
    nav = _load_template(nav_path, "NAV", args.dataset_role, args.run_id)
    shift = _load_template(shift_path, "SHIFT", args.dataset_role, args.run_id)
    nav_root = nav_path.parent.parent.parent
    shift_root = shift_path.parent.parent.parent
    if nav_root != shift_root:
        raise ScheduleCliError("templates must belong to the same repository")
    safety = yaml.safe_load((nav_root / "configs/hardware/go2/p8_real_safety.yaml").read_text())
    robot_id = str(safety["robot_id"])
    nav_seed = _seed(nav_path, "NAV", args.dataset_role)
    shift_seed = _seed(shift_path, "SHIFT", args.dataset_role)
    maximum_context = int(nav["calibration_start_gate"]["maximum_context_returns"])
    shift_context = int(shift["calibration_start_gate"]["maximum_context_returns"])
    maximum_sets = int(shift["nominal_restore"]["maximum_verification_sets"])
    maximum_changeover = int(shift["nominal_restore"]["maximum_changeover_attempts"])
    nav_rows = generate_nav_schedule(
        dataset_role=args.dataset_role,
        run_id=args.run_id,
        robot_id=robot_id,
        schedule_seed=nav_seed,
        maximum_context_returns=maximum_context,
    )
    shift_rows = generate_shift_schedule(
        dataset_role=args.dataset_role,
        run_id=args.run_id,
        robot_id=robot_id,
        schedule_seed=shift_seed,
        maximum_verification_sets=maximum_sets,
        maximum_context_returns=shift_context,
        maximum_changeover_attempts=maximum_changeover,
    )
    date_rows = generate_shift_date_order(
        dataset_role=args.dataset_role, run_id=args.run_id, schedule_seed=shift_seed
    )
    output = _new_path(args.output_dir)
    output.mkdir(mode=0o755)
    nav_file = output / "nav_block_schedule.csv"
    shift_file = output / "shift_block_schedule.csv"
    date_file = output / "shift_date_order.csv"
    _write_new(nav_file, _csv_bytes(BLOCK_COLUMNS, _block_rows(nav_rows)))
    _write_new(shift_file, _csv_bytes(BLOCK_COLUMNS, _block_rows(shift_rows)))
    _write_new(date_file, _csv_bytes(DATE_COLUMNS, _date_rows(date_rows)))
    nav_planned = sum(len(row.planned_unit_ids) for row in nav_rows)
    shift_sentinel = 2 * len(shift_rows)
    shift_planned = sum(len(row.planned_unit_ids) for row in shift_rows) - shift_sentinel
    manifest = {
        "schema_version": "p8.schedule-manifest.v1",
        "dataset_role": args.dataset_role,
        "run_id": args.run_id,
        "protocol_version": nav["protocol_version"],
        "nav_config_template_sha256": _raw_sha256(nav_path),
        "shift_config_template_sha256": _raw_sha256(shift_path),
        "generator_source_sha256": _raw_sha256(
            nav_root / "src/calibagent/hardware/go2/schedule.py"
        ),
        "entries": [
            _entry(
                "nav_block_schedule", nav_file, nav_seed, len(nav_rows), nav_planned,
                0, 0, sum(len(row.conditional_context_return_unit_ids) for row in nav_rows),
                0, 0,
            ),
            _entry(
                "shift_block_schedule", shift_file, shift_seed, len(shift_rows), shift_planned,
                shift_sentinel,
                sum(len(row.conditional_sentinel_unit_ids) for row in shift_rows),
                sum(len(row.conditional_context_return_unit_ids) for row in shift_rows),
                sum(len(row.planned_changeover_unit_ids) for row in shift_rows),
                sum(len(row.conditional_changeover_recovery_unit_ids) for row in shift_rows),
            ),
            _entry("shift_date_order", date_file, shift_seed, len(date_rows), 0, 0, 0, 0, 0, 0),
        ],
    }
    _write_new(output / "schedule_manifest.json", canonical_json(manifest) + b"\n")
    return manifest


def _ref(path: Path, schema_version: str) -> dict[str, object]:
    raw = path.read_bytes()
    return {
        "relative_path": str(path.resolve()),
        "semantic_sha256": hashlib.sha256(raw).hexdigest(),
        "raw_sha256": hashlib.sha256(raw).hexdigest(),
        "size_bytes": len(raw),
        "schema_version": schema_version,
    }


def _report(args: argparse.Namespace, manifest: dict[str, object]) -> dict[str, object]:
    manifest_path = args.output_dir.resolve() / "schedule_manifest.json"
    report: dict[str, object] = {
        "schema_version": "p8.operation-report.v1",
        "operation": "SCHEDULE",
        "mode": "GENERATE",
        "dataset_role": args.dataset_role,
        "run_id": args.run_id,
        "block_id": None,
        "shift_id": None,
        "scientific_unit_id": None,
        "request_uuid": None,
        "previous_attempt_uid": None,
        "dry_run": False,
        "armed": False,
        "input_refs": [_ref(args.nav_template, "p8.nav-template.v1"), _ref(args.shift_template, "p8.shift-template.v1")],
        "read_paths": sorted([str(args.nav_template.resolve()), str(args.shift_template.resolve())]),
        "written_paths": sorted(str(path) for path in args.output_dir.resolve().iterdir()),
        "state_before": None,
        "state_after": None,
        "artifact_refs": [_ref(manifest_path, str(manifest["schema_version"]))],
        "started_utc": "1970-01-01T00:00:00Z",
        "finished_utc": "1970-01-01T00:00:00Z",
        "exit_code": 0,
        "reason_codes": [],
        "report_sha256": "",
    }
    report["report_sha256"] = semantic_sha256(report, exclude_fields=frozenset({"report_sha256"}))
    return report


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-schedule")
    subparsers = parser.add_subparsers(dest="command", required=True)
    generate_parser = subparsers.add_parser("generate")
    generate_parser.add_argument("--nav-template", type=Path, required=True)
    generate_parser.add_argument("--shift-template", type=Path, required=True)
    generate_parser.add_argument("--run-id", required=True)
    generate_parser.add_argument("--dataset-role", choices=("DEV", "CONFIRM"), required=True)
    generate_parser.add_argument("--output-dir", type=Path, required=True)
    generate_parser.add_argument("--report", type=Path, required=True)
    validate_parser = subparsers.add_parser("validate")
    validate_parser.add_argument("--nav-config", type=Path, required=True)
    validate_parser.add_argument("--shift-config", type=Path, required=True)
    validate_parser.add_argument("--schedule-dir", type=Path, required=True)
    validate_parser.add_argument("--dataset-role", choices=("DEV", "CONFIRM"), required=True)
    validate_parser.add_argument("--report", type=Path, required=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command != "generate":
        raise ScheduleCliError("release schedule validation is unavailable before integration staging")
    manifest = generate(args)
    _write_new(args.report, canonical_json(_report(args, manifest)) + b"\n")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
