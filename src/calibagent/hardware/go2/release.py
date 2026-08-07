"""Reproducible P8 Gate A evidence builder and offline report finalizer."""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import yaml

from calibagent.cli.audit_p8_cli_help import WRAPPERS
from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.operator_gate import (
    GATE_ROLES,
    raw_sha256,
    verify_approval,
    verify_request,
)
from calibagent.hardware.go2.static_preflight import (
    CONFIG_BASENAMES,
    LiveProbe,
    load_integration_stage,
    run_static_preflight,
)

EMPTY_SHA256 = hashlib.sha256(b"").hexdigest()
P8_TEST_PREFIXES = (
    "tests/unit/hardware/go2/",
    "tests/integration/p8/",
    "tests/replay/p8/",
)
P8_TEST_FILES = {
    "tests/governance/test_p8_source_delivery.py",
    "tests/governance/test_p8_protocol_scope.py",
}


class ReleaseError(RuntimeError):
    """A release/gate input, command, hash, or immutable output failed."""


@dataclass(frozen=True)
class CommandResult:
    working_directory: Path
    argv: tuple[str, ...]
    exit_code: int
    stdout: bytes
    stderr: bytes

    def projection(self) -> dict[str, object]:
        return {
            "working_directory": str(self.working_directory),
            "argv": list(self.argv),
            "exit_code": self.exit_code,
            "stdout_sha256": hashlib.sha256(self.stdout).hexdigest(),
        }


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _json_object(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_bytes())
    except (OSError, json.JSONDecodeError) as error:
        raise ReleaseError(f"cannot read JSON object {path}: {error}") from error
    if not isinstance(value, dict):
        raise ReleaseError(f"expected JSON object: {path}")
    return value


def _write_new(path: Path, raw: bytes, mode: int = 0o644) -> None:
    target = path.parent.resolve(strict=True) / path.name
    descriptor = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, mode)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
    except BaseException:
        target.unlink(missing_ok=True)
        raise


def _run(root: Path, argv: tuple[str, ...], *, env: dict[str, str] | None = None) -> CommandResult:
    process_env = os.environ.copy()
    if env:
        process_env.update(env)
    result = subprocess.run(argv, cwd=root, env=process_env, check=False, capture_output=True)
    return CommandResult(root, argv, result.returncode, result.stdout, result.stderr)


def _remote_commit(root: Path, remote_ref: str) -> str | None:
    if "/" not in remote_ref:
        return None
    remote, branch = remote_ref.split("/", 1)
    fetched = subprocess.run(
        ["git", "fetch", "--no-tags", remote, branch], cwd=root, check=False, capture_output=True
    )
    if fetched.returncode != 0:
        return None
    resolved = subprocess.run(
        ["git", "rev-parse", "--verify", remote_ref], cwd=root, check=False, capture_output=True
    )
    value = resolved.stdout.decode("ascii", errors="replace").strip()
    return value if resolved.returncode == 0 and len(value) == 40 else None


def _template_identity(root: Path, nav_template: Path, shift_template: Path) -> tuple[str, str]:
    nav = yaml.safe_load(nav_template.read_text(encoding="utf-8"))
    shift = yaml.safe_load(shift_template.read_text(encoding="utf-8"))
    if not isinstance(nav, dict) or not isinstance(shift, dict):
        raise ReleaseError("confirmatory templates must be YAML objects")
    if nav.get("dataset_role") != "CONFIRM" or shift.get("dataset_role") != "CONFIRM":
        raise ReleaseError("Gate A templates must both be CONFIRM")
    if nav.get("run_id") != shift.get("run_id") or not nav.get("run_id"):
        raise ReleaseError("Gate A template run IDs differ")
    safety = yaml.safe_load((root / "configs/hardware/go2/p8_real_safety.yaml").read_text())
    if not isinstance(safety, dict) or not safety.get("robot_id"):
        raise ReleaseError("safety config has no robot identity")
    return str(safety["robot_id"]), str(nav["run_id"])


def _derive_dev_templates(nav: Path, shift: Path) -> tuple[Path, Path]:
    suffix = "_confirmatory_template.yaml"
    if not nav.name.endswith(suffix) or not shift.name.endswith(suffix):
        raise ReleaseError("confirmatory template basenames are not canonical")
    return (
        nav.with_name(nav.name.removesuffix(suffix) + "_dev_template.yaml"),
        shift.with_name(shift.name.removesuffix(suffix) + "_dev_template.yaml"),
    )


def _gate_commands(
    root: Path,
    temporary: Path,
    nav_template: Path,
    shift_template: Path,
) -> list[tuple[Path, tuple[str, ...], dict[str, str] | None]]:
    dev_nav, dev_shift = _derive_dev_templates(nav_template, shift_template)
    dev_nav_data = yaml.safe_load(dev_nav.read_text(encoding="utf-8"))
    dev_shift_data = yaml.safe_load(dev_shift.read_text(encoding="utf-8"))
    confirm_nav_data = yaml.safe_load(nav_template.read_text(encoding="utf-8"))
    confirm_shift_data = yaml.safe_load(shift_template.read_text(encoding="utf-8"))
    if dev_nav_data.get("run_id") != dev_shift_data.get("run_id"):
        raise ReleaseError("DEV template run IDs differ")
    if confirm_nav_data.get("run_id") != confirm_shift_data.get("run_id"):
        raise ReleaseError("CONFIRM template run IDs differ")
    dev_run = str(dev_nav_data["run_id"])
    confirm_run = str(confirm_nav_data["run_id"])
    python = str((Path(sys.prefix).resolve(strict=True) / "bin" / "python").absolute())
    return [
        (root, ("git", "diff", "--check"), None),
        (root, ("ruff", "check", "."), None),
        (root, ("mypy", "src/calibagent", "ros2/calibagent_go2", "scripts/build_readme_figures.py", "scripts/build_isaac_response_card.py"), None),
        (root, ("env", "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1", python, "-m", "pytest", "-p", "pytest_cov", "--cov=calibagent", "--cov-branch", "--cov-fail-under=85", "--cov-report=term-missing", f"--cov-report=json:{temporary / 'coverage.json'}", f"--junitxml={temporary / 'pytest_non_hil.xml'}", "-o", "junit_family=legacy", "-m", "not p8_hil"), None),
        (root, ("env", "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1", python, "-m", "pytest", "tests/replay/p8/test_golden_pipeline.py", f"--junitxml={temporary / 'pytest_golden.xml'}", "-o", "junit_family=legacy"), None),
        (root, ("calibagent-p8-config-validate", "tracked", "--repository-root", str(root), "--report", str(temporary / "config_tracked.json")), None),
        (root, ("calibagent-p8-schedule", "generate", "--nav-template", str(dev_nav), "--shift-template", str(dev_shift), "--run-id", dev_run, "--dataset-role", "DEV", "--output-dir", str(temporary / "dev_schedule"), "--report", str(temporary / "dev_schedule_report.json")), None),
        (root, ("calibagent-p8-schedule", "generate", "--nav-template", str(nav_template), "--shift-template", str(shift_template), "--run-id", confirm_run, "--dataset-role", "CONFIRM", "--output-dir", str(temporary / "confirm_schedule"), "--report", str(temporary / "confirm_schedule_report.json")), None),
        (root, (python, "-m", "calibagent.cli.audit_p8_source", "--repository-root", str(root), "--dev-schedule", str(temporary / "dev_schedule"), "--confirm-schedule", str(temporary / "confirm_schedule"), "--output", str(temporary / "source_audit.json")), None),
        (root / "ros2", ("colcon", "build", "--symlink-install"), None),
        (root / "ros2", ("colcon", "test", "--event-handlers", "console_direct+"), None),
        (root / "ros2", ("colcon", "test-result", "--verbose"), None),
        (root, (python, "-m", "calibagent.cli.audit_p8_cli_help", "--repository-root", str(root), "--expected-wrapper-count", "14", "--output", str(temporary / "cli_help_audit.json")), None),
        (root, ("git", "status", "--porcelain=v1", "--untracked-files=all"), None),
    ]


def _coverage_metrics(root: Path, path: Path) -> tuple[int, int, float, float, float, list[str]]:
    coverage = _json_object(path)
    files = coverage.get("files")
    if not isinstance(files, dict):
        raise ReleaseError("coverage JSON has no files object")
    target_cli = {source for _, _, source in WRAPPERS}
    included: list[tuple[str, dict[str, Any]]] = []
    for raw_path, value in files.items():
        candidate = Path(raw_path)
        if candidate.is_absolute():
            try:
                relative = candidate.resolve(strict=True).relative_to(root).as_posix()
            except (OSError, ValueError) as error:
                raise ReleaseError(f"coverage path escapes repository: {raw_path}") from error
        else:
            relative = candidate.as_posix().removeprefix("./")
        selected = (
            relative.startswith("src/calibagent/core/navigation/")
            or relative.startswith("src/calibagent/hardware/go2/")
            or relative == "src/calibagent/backends/go2_ros.py"
            or relative == "src/calibagent/eval/p8_real.py"
            or relative in target_cli
        )
        if selected and isinstance(value, dict) and value.get("summary", {}).get("num_statements", 0) > 0:
            included.append((relative, value))
    names = [name for name, _ in included]
    if len(names) != len(set(names)) or not included:
        raise ReleaseError("coverage target set is empty or contains aliases")
    expected = {
        candidate.relative_to(root).as_posix()
        for directory in (
            root / "src/calibagent/core/navigation",
            root / "src/calibagent/hardware/go2",
        )
        for candidate in directory.rglob("*.py")
        if candidate.name != "__init__.py"
    }
    expected.update(name for name in names if name.endswith("/__init__.py"))
    expected.update(target_cli)
    expected.update(
        {"src/calibagent/backends/go2_ros.py", "src/calibagent/eval/p8_real.py"}
    )
    missing = expected.difference(names)
    extra = set(names).difference(expected)
    if missing or extra:
        raise ReleaseError(
            f"coverage P8 executable set mismatch: missing={sorted(missing)}, extra={sorted(extra)}"
        )
    line_denominator = sum(item["summary"]["num_statements"] for _, item in included)
    line_numerator = sum(item["summary"]["covered_lines"] for _, item in included)
    branch_denominator = sum(item["summary"]["num_branches"] for _, item in included)
    branch_numerator = sum(item["summary"]["covered_branches"] for _, item in included)
    if line_denominator <= 0 or branch_denominator <= 0:
        raise ReleaseError("P8 coverage denominator is zero")
    per_file = [
        100.0 * item["summary"]["covered_lines"] / item["summary"]["num_statements"]
        for _, item in included
    ]
    meeting = sum(value >= 70.0 for value in per_file)
    return (
        len(included), meeting, 100.0 * line_numerator / line_denominator,
        100.0 * branch_numerator / branch_denominator, min(per_file), sorted(names),
    )


def _junit_nodes(path: Path) -> tuple[set[tuple[str, str, str]], bool]:
    tree = ET.parse(path)
    nodes: set[tuple[str, str, str]] = set()
    passed = True
    for case in tree.findall(".//testcase"):
        file = case.get("file")
        classname = case.get("classname")
        name = case.get("name")
        if file is None or classname is None or name is None:
            passed = False
            continue
        normalized = Path(file).as_posix().removeprefix("./")
        is_p8 = normalized in P8_TEST_FILES or normalized.startswith(P8_TEST_PREFIXES)
        if is_p8:
            node = (normalized, classname, name)
            if node in nodes or any(case.find(tag) is not None for tag in ("failure", "error", "skipped")):
                passed = False
            nodes.add(node)
    root = tree.getroot()
    suites = [root] if root.tag == "testsuite" else list(root.findall("testsuite"))
    if any(int(suite.get(key, "0")) for suite in suites for key in ("errors", "failures", "skipped")):
        passed = False
    return nodes, passed


def _artifact_semantic(path: Path) -> str:
    if path.suffix == ".json":
        try:
            value = _json_object(path)
        except ReleaseError:
            return raw_sha256(path)
        for field in ("manifest_sha256", "report_sha256", "log_sha256"):
            if isinstance(value.get(field), str):
                return str(value[field])
    return raw_sha256(path)


def _seal_evidence(
    source: Path,
    evidence: Path,
    source_commit: str,
    *,
    gate_id: str = "A",
    integration_stage_manifest_sha256: str | None = None,
) -> dict[str, Any]:
    if gate_id not in {"A", "B", "C"}:
        raise ReleaseError("evidence gate ID must be A, B, or C")
    if evidence.exists() or evidence.is_symlink():
        raise ReleaseError(f"evidence directory already exists: {evidence}")
    parent = evidence.parent.resolve(strict=True)
    staging = Path(tempfile.mkdtemp(prefix=f".{evidence.name}.", dir=parent))
    try:
        shutil.copytree(source, staging, dirs_exist_ok=True)
        files: list[dict[str, object]] = []
        for path in sorted(staging.rglob("*"), key=lambda item: item.relative_to(staging).as_posix().encode()):
            if not path.is_file():
                continue
            relative = path.relative_to(staging).as_posix()
            raw = path.read_bytes()
            files.append(
                {
                    "artifact_kind": f"GATE_{gate_id}_EVIDENCE",
                    "relative_path": relative,
                    "semantic_sha256": _artifact_semantic(path),
                    "raw_sha256": hashlib.sha256(raw).hexdigest(),
                    "size_bytes": len(raw),
                }
            )
        tree_preimage = {
            "files": files,
            "total_file_count": len(files),
            "total_bytes": sum(
                item["size_bytes"] if isinstance(item["size_bytes"], int) else 0
                for item in files
            ),
        }
        manifest: dict[str, Any] = {
            "schema_version": "p8.gate-evidence-manifest.v1",
            "gate_id": gate_id,
            "source_commit": source_commit,
            "integration_stage_manifest_sha256": integration_stage_manifest_sha256,
            **tree_preimage,
            "evidence_tree_sha256": semantic_sha256(tree_preimage),
            "manifest_sha256": "",
        }
        manifest["manifest_sha256"] = semantic_sha256(
            manifest, exclude_fields=frozenset({"manifest_sha256"})
        )
        _write_new(staging / "evidence_manifest.json", canonical_json(manifest) + b"\n")
        checksum_paths = [staging / str(item["relative_path"]) for item in files]
        checksum_paths.append(staging / "evidence_manifest.json")
        checksum = b"".join(
            f"{raw_sha256(path)}  {path.relative_to(staging).as_posix()}\n".encode()
            for path in sorted(checksum_paths, key=lambda item: item.relative_to(staging).as_posix().encode())
        )
        _write_new(staging / "checksums.sha256", checksum)
        os.rename(staging, evidence)
        return manifest
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise


def build_gate_a(
    repository_root: Path,
    nav_template: Path,
    shift_template: Path,
    remote_ref: str,
    evidence_dir: Path,
) -> tuple[dict[str, Any], int]:
    root = repository_root.resolve(strict=True)
    nav = nav_template.resolve(strict=True)
    shift = shift_template.resolve(strict=True)
    robot_id, run_id = _template_identity(root, nav, shift)
    head = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=root, check=True, capture_output=True
    ).stdout.decode().strip()
    clean_before = not subprocess.run(
        ["git", "status", "--porcelain=v1", "--untracked-files=all"],
        cwd=root, check=True, capture_output=True,
    ).stdout
    remote_commit = _remote_commit(root, remote_ref)
    remote_synced = remote_commit == head
    started = _utc_now()
    blockers: list[str] = []
    results: list[CommandResult] = []
    with tempfile.TemporaryDirectory(prefix="calibagent-p8-gate-a-") as temporary_name:
        temporary = Path(temporary_name)
        for cwd, argv, env in _gate_commands(root, temporary, nav, shift):
            results.append(_run(cwd, argv, env=env))
        evidence_source = temporary / "evidence"
        (evidence_source / "logs").mkdir(parents=True)
        for index, result in enumerate(results, start=1):
            (evidence_source / "logs" / f"{index:02d}.stdout.bin").write_bytes(result.stdout)
            (evidence_source / "logs" / f"{index:02d}.stderr.bin").write_bytes(result.stderr)
        required = (
            "coverage.json", "pytest_non_hil.xml", "pytest_golden.xml", "config_tracked.json",
            "source_audit.json", "cli_help_audit.json", "dev_schedule_report.json",
            "confirm_schedule_report.json",
        )
        for relative in required:
            source = temporary / relative
            if source.is_file():
                shutil.copy2(source, evidence_source / relative)
            else:
                blockers.append(f"missing evidence: {relative}")
                (evidence_source / relative).write_bytes(b"")
        for relative in ("dev_schedule", "confirm_schedule"):
            source = temporary / relative
            if source.is_dir():
                shutil.copytree(source, evidence_source / relative)
            else:
                blockers.append(f"missing evidence: {relative}")
                (evidence_source / relative).mkdir()
        metrics_values: tuple[int, int, float, float, float, list[str]]
        try:
            metrics_values = _coverage_metrics(root, temporary / "coverage.json")
        except (ReleaseError, OSError, KeyError, TypeError, ZeroDivisionError) as error:
            blockers.append(f"coverage integrity: {error}")
            metrics_values = (0, 0, 0.0, 0.0, 0.0, [])
        try:
            primary_nodes, primary_ok = _junit_nodes(temporary / "pytest_non_hil.xml")
            golden_nodes, golden_ok = _junit_nodes(temporary / "pytest_golden.xml")
            if not golden_nodes or not golden_nodes.issubset(primary_nodes):
                blockers.append("golden JUnit set is empty or not a primary-suite subset")
            if not primary_ok or not golden_ok:
                blockers.append("P8 JUnit includes a non-passing or malformed case")
        except (OSError, ET.ParseError, ValueError) as error:
            blockers.append(f"JUnit integrity: {error}")
            primary_nodes = set()
            primary_ok = golden_ok = False
        executable_count, meeting_count, line_percent, branch_percent, minimum_percent, _ = metrics_values
        gate_metrics = {
            "schema_version": "p8.gate-a-metrics.v1",
            "required_command_count": 14,
            "passed_command_count": sum(result.exit_code == 0 for result in results),
            "p8_executable_file_count": executable_count,
            "p8_files_meeting_line_minimum_count": meeting_count,
            "p8_line_coverage_percent": line_percent,
            "p8_branch_coverage_percent": branch_percent,
            "minimum_p8_file_line_coverage_percent": minimum_percent,
            "required_p8_test_count": 120,
            "p8_test_count": len(primary_nodes),
            "p8_test_passed": len(primary_nodes) if primary_ok else 0,
        }
        predicates = (
            len(results) == 14,
            all(result.exit_code == 0 for result in results),
            clean_before,
            remote_synced,
            line_percent >= 90.0,
            branch_percent >= 80.0,
            executable_count > 0 and meeting_count == executable_count,
            minimum_percent >= 70.0,
            len(primary_nodes) >= 120,
            primary_ok and golden_ok,
            not blockers,
        )
        if not clean_before:
            blockers.append("worktree was not clean before Gate A")
        if not remote_synced:
            blockers.append("HEAD does not match fetched remote ref")
        if not all(result.exit_code == 0 for result in results):
            blockers.append("one or more frozen Gate A commands failed")
        if line_percent < 90.0 or branch_percent < 80.0 or minimum_percent < 70.0:
            blockers.append("P8 coverage thresholds were not met")
        if len(primary_nodes) < 120:
            blockers.append("fewer than 120 unique non-HIL P8 tests passed")
        manifest = _seal_evidence(evidence_source, evidence_dir, head)
    manifest_path = evidence_dir / "evidence_manifest.json"
    manifest_raw = manifest_path.read_bytes()
    report: dict[str, Any] = {
        "gate_id": "A",
        "status": "PASS" if all(predicates) else "FAIL",
        "robot_id": robot_id,
        "run_id": run_id,
        "dataset_role": "CONFIRM",
        "source_commit": head,
        "worktree_clean": clean_before,
        "remote_synced": remote_synced,
        "remote_ref": remote_ref,
        "remote_commit": remote_commit,
        "candidate_release_sha256": "NOT_APPLICABLE",
        "started_utc": started,
        "ended_utc": _utc_now(),
        "commands": [result.projection() for result in results],
        "artifacts": [
            {
                "artifact_kind": "GATE_A_EVIDENCE_MANIFEST",
                "path": "test_reports/p8_gate_evidence/gate_a/evidence_manifest.json",
                "semantic_sha256": manifest["manifest_sha256"],
                "raw_sha256": hashlib.sha256(manifest_raw).hexdigest(),
                "size_bytes": len(manifest_raw),
            }
        ],
        "gate_metrics": gate_metrics,
        "serious_safety_events": 0,
        "blockers": sorted(set(blockers)),
        "report_preimage_sha256": "",
        "signatures": [],
    }
    report["report_preimage_sha256"] = semantic_sha256(
        report, exclude_fields=frozenset({"report_preimage_sha256"})
    )
    return report, 0 if report["status"] == "PASS" else 6



def build_gate_b(
    integration_stage: Path,
    evidence_dir: Path,
    robot_state_root: Path,
    *,
    live_probe: LiveProbe | None = None,
) -> tuple[dict[str, Any], int]:
    """Run exactly two contact-robot static preflights and seal their bytes."""

    root, stage, _runtime = load_integration_stage(integration_stage)
    state = robot_state_root.resolve(strict=True)
    if not robot_state_root.is_absolute() or not state.is_dir():
        raise ReleaseError("Gate B robot-state root must be an absolute durable directory")
    evidence = evidence_dir.parent.resolve(strict=True) / evidence_dir.name
    started = _utc_now()
    reports: list[dict[str, Any]] = []
    exit_codes: list[int] = []
    command_projections: list[dict[str, object]] = []
    with tempfile.TemporaryDirectory(
        prefix="calibagent-p8-gate-b-", dir=evidence.parent
    ) as temporary_name:
        temporary = Path(temporary_name)
        source = temporary / "evidence"
        runtime_output = temporary / "runtime"
        source.mkdir()
        runtime_output.mkdir()
        schedule = root / "views/CONFIRM/schedules/schedule_manifest.json"
        for protocol in ("NAV", "SHIFT"):
            config = root / "views/CONFIRM/configs" / CONFIG_BASENAMES[protocol]
            report_path = source / f"{protocol.lower()}_static_preflight_report.json"
            argv = (
                "calibagent-p8-preflight",
                "static-no-motion",
                "--config",
                str(config),
                "--schedule",
                str(schedule),
                "--release-root",
                str(root),
                "--output-root",
                str(runtime_output),
                "--robot-state-root",
                str(state),
                "--dataset-role",
                "CONFIRM",
                "--report",
                str(report_path),
                "--contact-robot",
            )
            report, exit_code = run_static_preflight(
                config_path=config,
                schedule_path=schedule,
                release_root=root,
                output_root=runtime_output,
                robot_state_root=state,
                dataset_role="CONFIRM",
                contact_robot=True,
                live_probe=live_probe,
            )
            _write_new(report_path, canonical_json(report) + b"\n")
            reports.append(report)
            exit_codes.append(exit_code)
            command_projections.append(
                {
                    "working_directory": str(root),
                    "argv": list(argv),
                    "exit_code": exit_code,
                    "stdout_sha256": EMPTY_SHA256,
                }
            )
        manifest = _seal_evidence(
            source,
            evidence,
            stage["source_commit"],
            gate_id="B",
            integration_stage_manifest_sha256=stage["stage_manifest_sha256"],
        )

    static_refs: list[dict[str, object]] = []
    for report in reports:
        protocol = str(report["protocol"])
        report_path = evidence / f"{protocol.lower()}_static_preflight_report.json"
        static_refs.append(
            {
                "protocol": protocol,
                "config_path": report["config_path"],
                "config_sha256": report["config_sha256"],
                "schedule_manifest_path": report["schedule_manifest_path"],
                "schedule_manifest_sha256": report["schedule_manifest_sha256"],
                "preflight_report_path": (
                    "test_reports/p8_gate_evidence/gate_b/"
                    f"{protocol.lower()}_static_preflight_report.json"
                ),
                "preflight_report_sha256": raw_sha256(report_path),
                "exit_code": report["exit_code"],
            }
        )
    combined = {
        field: all(report[field] is True for report in reports)
        for field in (
            "topic_contract_passed",
            "qos_passed",
            "single_writer_passed",
            "zero_readback_passed",
            "estop_ready",
        )
    }
    gate_metrics = {
        "schema_version": "p8.gate-b-metrics.v1",
        "static_preflight_reports": static_refs,
        "contact_robot": all(report["contact_robot"] is True for report in reports),
        "nonzero_command_count": sum(
            int(report["nonzero_command_count"]) for report in reports
        ),
        **combined,
    }
    blockers = sorted(
        {
            str(reason)
            for report in reports
            for reason in report["reason_codes"]
        },
        key=lambda value: value.encode("utf-8"),
    )
    passed = (
        len(reports) == 2
        and exit_codes == [0, 0]
        and all(report["ready"] is True for report in reports)
        and gate_metrics["nonzero_command_count"] == 0
        and all(combined.values())
        and not blockers
    )
    manifest_path = evidence / "evidence_manifest.json"
    manifest_raw = manifest_path.read_bytes()
    gate_report: dict[str, Any] = {
        "gate_id": "B",
        "status": "PASS" if passed else "FAIL",
        "robot_id": stage["robot_id"],
        "run_id": stage["run_id"],
        "dataset_role": "CONFIRM",
        "source_commit": stage["source_commit"],
        "worktree_clean": True,
        "remote_synced": stage["source_commit"] == stage["remote_commit"],
        "remote_ref": stage["remote_ref"],
        "remote_commit": stage["remote_commit"],
        "candidate_release_sha256": "NOT_APPLICABLE",
        "started_utc": started,
        "ended_utc": _utc_now(),
        "commands": command_projections,
        "artifacts": [
            {
                "artifact_kind": "GATE_B_EVIDENCE_MANIFEST",
                "path": "test_reports/p8_gate_evidence/gate_b/evidence_manifest.json",
                "semantic_sha256": manifest["manifest_sha256"],
                "raw_sha256": hashlib.sha256(manifest_raw).hexdigest(),
                "size_bytes": len(manifest_raw),
            }
        ],
        "gate_metrics": gate_metrics,
        "serious_safety_events": 0,
        "blockers": blockers,
        "report_preimage_sha256": "",
        "signatures": [],
    }
    gate_report["report_preimage_sha256"] = semantic_sha256(
        gate_report, exclude_fields=frozenset({"report_preimage_sha256"})
    )
    if passed:
        return gate_report, 0
    return gate_report, 5 if 5 in exit_codes else 3


def finalize_gate_report(
    unsigned_report: Path,
    approval_request: Path,
    approvals: list[Path],
    trust_registry: Path,
    artifact_root: Path,
) -> dict[str, Any]:
    report = _json_object(unsigned_report.resolve(strict=True))
    gate_id = report.get("gate_id")
    if gate_id not in GATE_ROLES or report.get("signatures") != []:
        raise ReleaseError("input is not an unsigned P8 gate report")
    expected_preimage = semantic_sha256(
        report, exclude_fields=frozenset({"report_preimage_sha256"})
    )
    if report.get("report_preimage_sha256") != expected_preimage:
        raise ReleaseError("gate report preimage hash mismatch")
    request_path = approval_request.resolve(strict=True)
    request = _json_object(request_path)
    verify_request(request, trust_registry)
    if request.get("subject_sha256") != expected_preimage or request.get("subject_id") != gate_id:
        raise ReleaseError("approval request does not bind this gate report")
    if len(approvals) != len(GATE_ROLES[gate_id]):
        raise ReleaseError("wrong number of gate approvals")
    parsed: list[tuple[Path, dict[str, Any]]] = []
    for path in approvals:
        resolved = path.resolve(strict=True)
        approval = _json_object(resolved)
        verify_approval(approval, request, trust_registry)
        parsed.append((resolved, approval))
    if {approval["role"] for _, approval in parsed} != set(GATE_ROLES[gate_id]):
        raise ReleaseError("gate approvals do not contain the exact required roles")
    if len({approval["person_id"] for _, approval in parsed}) != len(parsed):
        raise ReleaseError("gate approvals must use distinct people")
    if len({approval["key_id"] for _, approval in parsed}) != len(parsed):
        raise ReleaseError("gate approvals must use distinct keys")
    root = artifact_root.parent.resolve(strict=True) / artifact_root.name
    if root.is_symlink() or (root.exists() and not root.is_dir()):
        raise ReleaseError("approval artifact root is not a safe directory")
    root.mkdir(mode=0o750, exist_ok=True)
    if {path.name for path in root.iterdir()}.difference({"requests", "approvals"}):
        raise ReleaseError("approval artifact root contains an orphan entry")
    requests_dir = root / "requests"
    approvals_dir = root / "approvals"
    requests_dir.mkdir(mode=0o750, exist_ok=True)
    approvals_dir.mkdir(mode=0o750, exist_ok=True)
    request_raw = request_path.read_bytes()
    request_raw_hash = hashlib.sha256(request_raw).hexdigest()
    _copy_idempotent(requests_dir / f"{request_raw_hash}.json", request_raw)
    signatures: list[dict[str, object]] = []
    for source_path, approval in sorted(
        parsed, key=lambda item: (item[1]["role"], item[1]["person_id"], item[1]["key_id"])
    ):
        raw = source_path.read_bytes()
        raw_hash = hashlib.sha256(raw).hexdigest()
        _copy_idempotent(approvals_dir / f"{raw_hash}.json", raw)
        signatures.append(
            {
                "role": approval["role"],
                "person_id": approval["person_id"],
                "signed_utc": approval["issued_utc"],
                "report_preimage_sha256": expected_preimage,
                "key_id": approval["key_id"],
                "candidate_release_sha256": report["candidate_release_sha256"],
                "approval_request_path": f"test_reports/p8_gate_approvals/requests/{request_raw_hash}.json",
                "approval_request_sha256": request["request_sha256"],
                "human_approval_path": f"test_reports/p8_gate_approvals/approvals/{raw_hash}.json",
                "human_approval_sha256": approval["approval_sha256"],
            }
        )
    report["signatures"] = signatures
    return report


def _copy_idempotent(path: Path, raw: bytes) -> None:
    if path.exists():
        if path.read_bytes() != raw:
            raise ReleaseError(f"content-addressed artifact collision: {path}")
        return
    _write_new(path, raw, 0o640)
