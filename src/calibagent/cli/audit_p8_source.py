"""Source-only P8 completeness, boundary, and schedule integrity audit."""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import os
import subprocess
from pathlib import Path

from calibagent.cli.audit_p8_cli_help import WRAPPERS
from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256

P8_SOURCE_PATHS = (
    "src/calibagent/core/navigation/__init__.py",
    "src/calibagent/core/navigation/controller_state.py",
    "src/calibagent/core/navigation/waypoint.py",
    "src/calibagent/hardware/go2/__init__.py",
    "src/calibagent/hardware/go2/contracts.py",
    "src/calibagent/hardware/go2/config.py",
    "src/calibagent/hardware/go2/clock.py",
    "src/calibagent/hardware/go2/frames.py",
    "src/calibagent/hardware/go2/state_reader.py",
    "src/calibagent/hardware/go2/reference.py",
    "src/calibagent/hardware/go2/command_path.py",
    "src/calibagent/hardware/go2/operator_gate.py",
    "src/calibagent/hardware/go2/reset_coordinator.py",
    "src/calibagent/hardware/go2/recorder.py",
    "src/calibagent/hardware/go2/journal.py",
    "src/calibagent/hardware/go2/safety_review.py",
    "src/calibagent/hardware/go2/watchdog.py",
    "src/calibagent/hardware/go2/trial_executor.py",
    "src/calibagent/hardware/go2/model_factory.py",
    "src/calibagent/hardware/go2/methods.py",
    "src/calibagent/hardware/go2/schedule.py",
    "src/calibagent/hardware/go2/nav_runner.py",
    "src/calibagent/hardware/go2/shift_actuators.py",
    "src/calibagent/hardware/go2/shift_runner.py",
    "src/calibagent/hardware/go2/export.py",
    "src/calibagent/hardware/go2/validate_delivery.py",
    "src/calibagent/hardware/go2/analysis.py",
    "src/calibagent/hardware/go2/replay.py",
    "src/calibagent/hardware/go2/release.py",
    "src/calibagent/hardware/go2/integration_stage.py",
    "src/calibagent/hardware/go2/static_preflight.py",
    "src/calibagent/hardware/go2/robot_dependencies.py",
    "src/calibagent/hardware/go2/fake.py",
    "src/calibagent/backends/go2_ros.py",
    "src/calibagent/eval/p8_real.py",
    *(source for _, _, source in WRAPPERS),
    "src/calibagent/cli/audit_p8_source.py",
    "src/calibagent/cli/audit_p8_cli_help.py",
)

SCHEMAS = (
    "common", "topic_map", "safety_config", "reference_extrinsic",
    "nav_config_template", "shift_config_template", "nav_config", "shift_config",
    "schedule", "schedule_manifest", "map_geometry", "map_survey",
    "shift_evidence_content", "shift_evidence", "preflight_report",
    "static_preflight_report", "operation_report", "resolved_config", "event_journal",
    "protocol_checkpoint", "block_session_initialization", "runtime_initialization_result",
    "scientific_unit_result", "planner_decision", "runtime_state", "transition_trace",
    "prepared_attempt", "frozen_safety_state", "command_preauthorization",
    "physical_attempt_artifact", "unit_artifact", "nominal_restore_reference",
    "actuation_receipt", "shift_receipt", "transform_proof", "global_state_proof",
    "quota_record", "reset_authorization", "bag_segment_index", "bag_range_inventory",
    "watchdog_state", "human_trust_registry", "human_approval_request", "human_approval",
    "operator_gate_receipt", "scope_authorization_request", "scope_authorization",
    "arm_authorization", "safety_review", "safety_review_criteria", "safety_review_bundle",
    "safety_review_decision", "safety_review_receipt", "data_lock", "data_lock_commit",
    "gate_report", "backend_hardware_gate_report", "hil_event_log", "hil_case_result",
    "hil_trigger", "hil_result", "hil_zero_receipt", "gate_evidence_manifest",
    "source_audit_report", "cli_help_audit_report", "robot_dependency_manifest",
    "integration_stage_manifest", "dev_release_manifest", "candidate_manifest",
    "tools_manifest", "release_manifest", "analysis_plan_template", "analysis_plan",
    "confirmatory_analysis", "input_lock_manifest", "golden_expected", "delivery_manifest",
)

EXPORTED_SCHEMAS = (
    "session_metadata", "block_schedule_executed", "attempt_ledger", "calibration_samples",
    "calibration_trials", "validation_trials", "planner_candidates", "navigation_trace",
    "episode_metrics", "shift_monitor_metrics", "shift_recovery_metrics",
    "nominal_restore_sentinel_metrics", "changeover_evidence_index", "safety_events",
    "safety_review_index", "state_machine_trace", "time_sync_diagnostics", "posterior_index",
)

CONFIG_SOURCES = (
    "env/analysis/requirements-p8.lock.txt",
    "env/robot/Dockerfile",
    "env/robot/requirements.lock.txt",
    "env/robot/rosdep.lock-or-install-manifest.txt",
    "env/robot/third_party_robot_dependencies.yaml",
    "env/robot/dependency_evidence/unitree_sdk.LICENSE.txt",
    "env/robot/dependency_evidence/command_bridge.LICENSE.txt",
    "env/robot/dependency_evidence/reference_stack.LICENSE.txt",
    "configs/experiments/p8_real_nav_dev_template.yaml",
    "configs/experiments/p8_real_nav_confirmatory_template.yaml",
    "configs/experiments/p8_real_shift_dev_template.yaml",
    "configs/experiments/p8_real_shift_confirmatory_template.yaml",
    "configs/experiments/p8_safety_review_criteria.yaml",
    "configs/experiments/p8_analysis_plan_template.yaml",
    "configs/hardware/go2/p8_real_safety.yaml",
    "configs/hardware/go2/human_trust_registry.yaml",
    "configs/hardware/go2/topic_map.yaml",
    "configs/hardware/go2/reference_to_base_extrinsic.yaml",
    "configs/maps/real_offset_slalom.yaml",
    "configs/maps/real_weighted_arc.yaml",
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _write_new(path: Path, value: dict[str, object]) -> None:
    target = path.parent.resolve(strict=True) / path.name
    descriptor = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    with os.fdopen(descriptor, "wb") as stream:
        stream.write(canonical_json(value) + b"\n")
        stream.flush()
        os.fsync(stream.fileno())


def _manifest_violations(root: Path, directory: Path, role: str) -> list[str]:
    violations: list[str] = []
    manifest_path = directory.resolve(strict=True) / "schedule_manifest.json"
    try:
        manifest = json.loads(manifest_path.read_bytes())
    except (OSError, json.JSONDecodeError) as error:
        return [f"schedule/{role}: unreadable manifest: {error}"]
    expected_keys = {
        "schema_version", "dataset_role", "run_id", "protocol_version",
        "nav_config_template_sha256", "shift_config_template_sha256",
        "generator_source_sha256", "entries",
    }
    if not isinstance(manifest, dict) or set(manifest) != expected_keys:
        return [f"schedule/{role}: manifest fields differ from the frozen contract"]
    expected = {
        "DEV": ((40, 910, 0, 0), (60, 2700, 120, 120), (20, 0, 0, 0)),
        "CONFIRM": ((240, 5460, 0, 0), (240, 10800, 480, 480), (80, 0, 0, 0)),
    }[role]
    names = ("nav_block_schedule", "shift_block_schedule", "shift_date_order")
    entries = manifest.get("entries")
    if not isinstance(entries, list) or len(entries) != 3:
        return [f"schedule/{role}: manifest must contain exactly three entries"]
    for index, (entry, name, counts) in enumerate(zip(entries, names, expected, strict=True)):
        if not isinstance(entry, dict) or entry.get("schedule_id") != name:
            violations.append(f"schedule/{role}: entry {index} identity mismatch")
            continue
        path = directory / str(entry.get("schedule_path"))
        try:
            if path.resolve(strict=True).parent != directory.resolve(strict=True):
                raise ValueError("path escapes schedule directory")
            if _sha256(path) != entry.get("schedule_sha256"):
                violations.append(f"schedule/{role}/{name}: raw hash mismatch")
        except (OSError, ValueError) as error:
            violations.append(f"schedule/{role}/{name}: {error}")
        observed = tuple(entry.get(key) for key in (
            "expected_rows", "planned_primary_units", "planned_sentinel_units",
            "planned_changeover_units",
        ))
        if observed != counts:
            violations.append(f"schedule/{role}/{name}: frozen cardinality mismatch")
    if manifest.get("dataset_role") != role:
        violations.append(f"schedule/{role}: dataset role mismatch")
    generator = root / "src/calibagent/hardware/go2/schedule.py"
    if manifest.get("generator_source_sha256") != _sha256(generator):
        violations.append(f"schedule/{role}: generator source hash mismatch")
    return violations


def _boundary_violations(root: Path) -> list[str]:
    violations: list[str] = []
    for relative in (
        "src/calibagent/core/navigation", "src/calibagent/measurement", "src/calibagent/eval"
    ):
        for path in (root / relative).rglob("*.py"):
            tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
            for node in ast.walk(tree):
                module = ""
                if isinstance(node, ast.Import):
                    names = [alias.name for alias in node.names]
                elif isinstance(node, ast.ImportFrom):
                    names = [node.module or ""]
                else:
                    continue
                for module in names:
                    if module == "rclpy" or module.startswith("rclpy.") or "unitree" in module.lower():
                        violations.append(f"boundary/{path.relative_to(root)}: forbidden import {module}")
    return violations


def audit(root_path: Path, dev_schedule: Path, confirm_schedule: Path) -> tuple[dict[str, object], int]:
    root = root_path.resolve(strict=True)
    tracked_raw = subprocess.run(
        ["git", "ls-files", "-z"], cwd=root, check=True, capture_output=True
    ).stdout
    tracked = set(tracked_raw.decode("utf-8").rstrip("\0").split("\0"))
    expected_paths = set(P8_SOURCE_PATHS) | set(CONFIG_SOURCES)
    expected_paths |= {f"schemas/p8/{name}.schema.json" for name in SCHEMAS}
    expected_paths |= {
        f"schemas/p8/exported_tables/{name}.schema.json" for name in EXPORTED_SCHEMAS
    }
    audited: list[str] = []
    violations: list[str] = []
    for relative in sorted(expected_paths, key=lambda item: item.encode("utf-8")):
        path = root / relative
        if relative not in tracked:
            violations.append(f"missing-tracked/{relative}")
            continue
        try:
            resolved = path.resolve(strict=True)
        except OSError:
            violations.append(f"missing-file/{relative}")
            continue
        if resolved != path or not path.is_file() or path.is_symlink():
            violations.append(f"unsafe-path/{relative}")
            continue
        audited.append(relative)
        if relative.endswith(".schema.json"):
            try:
                schema = json.loads(path.read_bytes())
            except json.JSONDecodeError:
                violations.append(f"invalid-json/{relative}")
                continue
            if (
                not isinstance(schema, dict)
                or (
                    relative != "schemas/p8/common.schema.json"
                    and schema.get("additionalProperties") is not False
                )
            ):
                violations.append(f"open-schema/{relative}")
    violations.extend(_boundary_violations(root))
    violations.extend(_manifest_violations(root, dev_schedule, "DEV"))
    violations.extend(_manifest_violations(root, confirm_schedule, "CONFIRM"))
    commit = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=root, check=True, capture_output=True
    ).stdout.decode().strip()
    report: dict[str, object] = {
        "schema_version": "p8.source-audit-report.v1",
        "repository_commit": commit,
        "dev_schedule_manifest_sha256": _sha256(dev_schedule / "schedule_manifest.json"),
        "confirm_schedule_manifest_sha256": _sha256(confirm_schedule / "schedule_manifest.json"),
        "audited_paths": sorted(set(audited), key=lambda item: item.encode("utf-8")),
        "violations": sorted(set(violations), key=lambda item: item.encode("utf-8")),
        "status": "PASS" if not violations else "FAIL",
        "report_sha256": "",
    }
    report["report_sha256"] = semantic_sha256(
        report, exclude_fields=frozenset({"report_sha256"})
    )
    return report, 0 if not violations else 6


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m calibagent.cli.audit_p8_source")
    parser.add_argument("--repository-root", type=Path, required=True)
    parser.add_argument("--dev-schedule", type=Path, required=True)
    parser.add_argument("--confirm-schedule", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    report, exit_code = audit(args.repository_root, args.dev_schedule, args.confirm_schedule)
    _write_new(args.output, report)
    return exit_code


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
