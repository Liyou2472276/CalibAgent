"""Read-only validator for tracked P8 source configurations."""

from __future__ import annotations

import argparse
import hashlib
import os
from datetime import datetime, timezone
from pathlib import Path

from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.config import validate_tracked_bundle


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _write_new(path: Path, raw: bytes) -> None:
    parent = path.parent.resolve(strict=True)
    target = parent / path.name
    if target.exists() or target.is_symlink():
        raise ValueError(f"report already exists: {target}")
    descriptor = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    with os.fdopen(descriptor, "wb") as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())


def _ref(path: Path, schema_version: str) -> dict[str, object]:
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    return {
        "relative_path": str(path.resolve()),
        "semantic_sha256": digest,
        "raw_sha256": digest,
        "size_bytes": len(raw),
        "schema_version": schema_version,
    }


def _tracked(args: argparse.Namespace) -> int:
    started = _utc_now()
    root = args.repository_root.resolve(strict=True)
    report = args.report.parent.resolve(strict=True) / args.report.name
    if report == root or root in report.parents:
        raise ValueError("tracked validation report must be outside the repository")
    configs = validate_tracked_bundle(root)
    config_paths = tuple(
        root / "configs/experiments" / name
        for name in (
            "p8_real_nav_dev_template.yaml",
            "p8_real_nav_confirmatory_template.yaml",
            "p8_real_shift_dev_template.yaml",
            "p8_real_shift_confirmatory_template.yaml",
        )
    )
    result: dict[str, object] = {
        "schema_version": "p8.operation-report.v1",
        "operation": "CONFIG_VALIDATE",
        "mode": "TRACKED",
        "dataset_role": None,
        "run_id": None,
        "block_id": None,
        "shift_id": None,
        "scientific_unit_id": None,
        "request_uuid": None,
        "previous_attempt_uid": None,
        "dry_run": False,
        "armed": False,
        "input_refs": [
            _ref(path, str(config.data["schema_version"]))
            for path, config in zip(config_paths, configs, strict=True)
        ],
        "read_paths": sorted(str(path.resolve()) for path in config_paths),
        "written_paths": [str(report)],
        "state_before": None,
        "state_after": None,
        "artifact_refs": [],
        "started_utc": started,
        "finished_utc": _utc_now(),
        "exit_code": 0,
        "reason_codes": [],
        "report_sha256": "",
    }
    result["report_sha256"] = semantic_sha256(
        result, exclude_fields=frozenset({"report_sha256"})
    )
    _write_new(report, canonical_json(result) + b"\n")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-config-validate")
    subparsers = parser.add_subparsers(dest="command", required=True)
    tracked = subparsers.add_parser("tracked")
    tracked.add_argument("--repository-root", type=Path, required=True)
    tracked.add_argument("--report", type=Path, required=True)
    release = subparsers.add_parser("release")
    release.add_argument("--release-root", type=Path, required=True)
    release.add_argument("--dataset-role", choices=("DEV", "CONFIRM"), required=True)
    release.add_argument("--report", type=Path, required=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "tracked":
        return _tracked(args)
    raise ValueError("release validation requires an immutable integration release")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
