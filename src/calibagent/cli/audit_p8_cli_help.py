"""Audit the exact public P8 console-entry help surface without robot contact."""

from __future__ import annotations

import argparse
import hashlib
import os
import shutil
import subprocess
import sys
from pathlib import Path

from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256

WRAPPERS = (
    ("config_validate_p8", "calibagent-p8-config-validate", "src/calibagent/cli/p8_config_validate.py"),
    ("generate_p8_schedules", "calibagent-p8-schedule", "src/calibagent/cli/p8_generate_schedules.py"),
    ("preflight_p8", "calibagent-p8-preflight", "src/calibagent/cli/p8_preflight.py"),
    ("run_p8_nav", "calibagent-p8-run-nav", "src/calibagent/cli/run_p8_nav.py"),
    ("run_p8_shift", "calibagent-p8-run-shift", "src/calibagent/cli/run_p8_shift.py"),
    ("retry_p8_unit", "calibagent-p8-retry-unit", "src/calibagent/cli/p8_retry_unit.py"),
    ("review_p8_safety", "calibagent-p8-review-safety", "src/calibagent/cli/p8_review_safety.py"),
    ("reset_p8_abort", "calibagent-p8-reset-abort", "src/calibagent/cli/p8_reset_abort.py"),
    ("sign_p8_approval", "calibagent-p8-sign-approval", "src/calibagent/cli/p8_sign_approval.py"),
    ("replay_p8", "calibagent-p8-replay", "src/calibagent/cli/p8_replay.py"),
    ("export_p8_delivery", "calibagent-p8-export", "src/calibagent/cli/export_p8_delivery.py"),
    ("validate_p8_delivery", "calibagent-p8-validate-delivery", "src/calibagent/cli/validate_p8_delivery.py"),
    ("analyze_p8_confirmatory", "calibagent-p8-analyze", "src/calibagent/cli/analyze_p8_confirmatory.py"),
    ("freeze_p8_release", "calibagent-p8-freeze-release", "src/calibagent/cli/freeze_p8_release.py"),
)


def _sha256(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()


def _write_new(path: Path, value: dict[str, object]) -> None:
    target = path.parent.resolve(strict=True) / path.name
    descriptor = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    with os.fdopen(descriptor, "wb") as stream:
        stream.write(canonical_json(value) + b"\n")
        stream.flush()
        os.fsync(stream.fileno())


def audit(repository_root: Path, expected: int) -> tuple[dict[str, object], int]:
    root = repository_root.resolve(strict=True)
    commit = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=root, check=True, capture_output=True
    ).stdout.decode().strip()
    entries: list[dict[str, object]] = []
    for logical_name, console_entry, source in WRAPPERS:
        executable = shutil.which(console_entry)
        if executable is None:
            candidate = Path(sys.prefix).resolve(strict=True) / "bin" / console_entry
            executable = str(candidate) if candidate.is_file() else console_entry
        result = subprocess.run([executable, "--help"], cwd=root, check=False, capture_output=True)
        entries.append(
            {
                "logical_name": logical_name,
                "console_entry": console_entry,
                "source_module_path": source,
                "help_exit_code": result.returncode,
                "help_stdout_sha256": _sha256(result.stdout),
                "help_stderr_sha256": _sha256(result.stderr),
            }
        )
    passed = expected == len(WRAPPERS) and all(
        entry["help_exit_code"] == 0 and entry["help_stderr_sha256"] == _sha256(b"")
        for entry in entries
    )
    report: dict[str, object] = {
        "schema_version": "p8.cli-help-audit-report.v1",
        "repository_commit": commit,
        "expected_wrapper_count": expected,
        "observed_wrapper_count": len(WRAPPERS),
        "entries": entries,
        "status": "PASS" if passed else "FAIL",
        "report_sha256": "",
    }
    report["report_sha256"] = semantic_sha256(
        report, exclude_fields=frozenset({"report_sha256"})
    )
    return report, 0 if passed else 6


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m calibagent.cli.audit_p8_cli_help")
    parser.add_argument("--repository-root", type=Path, required=True)
    parser.add_argument("--expected-wrapper-count", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    report, exit_code = audit(args.repository_root, args.expected_wrapper_count)
    _write_new(args.output, report)
    return exit_code


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
