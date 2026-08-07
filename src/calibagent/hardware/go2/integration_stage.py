"""Immutable P8 integration-stage builder.

The stage is deliberately source-only: it verifies the signed Gate A closure,
materializes role-specific configs, and freezes the exact runtime inputs used
by Gate B/C without contacting or commanding the robot.
"""

from __future__ import annotations

import csv
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import yaml

from calibagent.cli.audit_p8_cli_help import WRAPPERS
from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.config import (
    MAP_IDS,
    NAV_COMMAND_FILES,
    SHIFT_COMMAND_FILES,
    P8ExperimentConfig,
    load_experiment_config,
    validate_tracked_bundle,
)
from calibagent.hardware.go2.operator_gate import (
    GATE_ROLES,
    raw_sha256,
    verify_approval,
    verify_request,
)

SHA256 = re.compile(r"^[0-9a-f]{64}$")
COMMIT = re.compile(r"^[0-9a-f]{40}$")
OCI_DIGEST = re.compile(r"^sha256:[0-9a-f]{64}$")
SCHEDULE_FILES = (
    "nav_block_schedule.csv",
    "shift_block_schedule.csv",
    "shift_date_order.csv",
    "schedule_manifest.json",
)
GATE_FIELDS = {
    "gate_id",
    "status",
    "robot_id",
    "run_id",
    "dataset_role",
    "source_commit",
    "worktree_clean",
    "remote_synced",
    "remote_ref",
    "remote_commit",
    "candidate_release_sha256",
    "started_utc",
    "ended_utc",
    "commands",
    "artifacts",
    "gate_metrics",
    "serious_safety_events",
    "blockers",
    "report_preimage_sha256",
    "signatures",
}
SIGNATURE_FIELDS = {
    "role",
    "person_id",
    "signed_utc",
    "report_preimage_sha256",
    "key_id",
    "candidate_release_sha256",
    "approval_request_path",
    "approval_request_sha256",
    "human_approval_path",
    "human_approval_sha256",
}
ARTIFACT_FIELDS = {
    "artifact_kind",
    "path",
    "semantic_sha256",
    "raw_sha256",
    "size_bytes",
}
EVIDENCE_FIELDS = {
    "schema_version",
    "gate_id",
    "source_commit",
    "integration_stage_manifest_sha256",
    "files",
    "total_file_count",
    "total_bytes",
    "evidence_tree_sha256",
    "manifest_sha256",
}
EVIDENCE_ITEM_FIELDS = {
    "artifact_kind",
    "relative_path",
    "semantic_sha256",
    "raw_sha256",
    "size_bytes",
}
SCHEDULE_MANIFEST_FIELDS = {
    "schema_version",
    "dataset_role",
    "run_id",
    "protocol_version",
    "nav_config_template_sha256",
    "shift_config_template_sha256",
    "generator_source_sha256",
    "entries",
}
SCHEDULE_ENTRY_FIELDS = {
    "schedule_id",
    "schedule_path",
    "schedule_sha256",
    "generator_version",
    "schedule_seed",
    "expected_rows",
    "planned_primary_units",
    "planned_sentinel_units",
    "maximum_conditional_sentinel_units",
    "maximum_conditional_context_return_units",
    "planned_changeover_units",
    "maximum_conditional_changeover_recovery_units",
}
DEPENDENCY_IDS = ("UNITREE_SDK", "COMMAND_BRIDGE", "REFERENCE_STACK")
DEPENDENCY_FIELDS = {
    "dependency_id",
    "repository_url",
    "commit_sha40",
    "license_spdx",
    "license_evidence_source_path",
    "license_evidence_release_path",
    "license_evidence_raw_sha256",
    "patch_status",
    "patch_source_path",
    "patch_release_path",
    "patch_raw_sha256",
}
ENVIRONMENT_FILES = (
    (
        "analysis_requirements",
        "env/analysis/requirements-p8.lock.txt",
        "environment/analysis_requirements.lock.txt",
    ),
    (
        "robot_container_recipe",
        "env/robot/Dockerfile",
        "environment/robot.Dockerfile",
    ),
    (
        "robot_python_requirements",
        "env/robot/requirements.lock.txt",
        "environment/robot_requirements.lock.txt",
    ),
    (
        "robot_rosdep_install_manifest",
        "env/robot/rosdep.lock-or-install-manifest.txt",
        "environment/rosdep.lock-or-install-manifest.txt",
    ),
    (
        "third_party_robot_dependencies",
        "env/robot/third_party_robot_dependencies.yaml",
        "environment/third_party_robot_dependencies.yaml",
    ),
)
COMMON_SOURCE_FILES = (
    (
        "docs/p8_go2_real_deployment_data_handoff_zh.md",
        "protocol/p8_go2_real_deployment_data_handoff_zh.md",
    ),
    (
        "docs/p8_go2_implementation_guide_zh.md",
        "protocol/p8_go2_implementation_guide_zh.md",
    ),
    (
        "configs/experiments/p8_safety_review_criteria.yaml",
        "protocol/p8_safety_review_criteria.yaml",
    ),
    (
        "configs/experiments/p8_analysis_plan_template.yaml",
        "protocol/analysis_plan_template.yaml",
    ),
    ("configs/hardware/go2/p8_real_safety.yaml", "configs/p8_real_safety.yaml"),
    ("configs/hardware/go2/topic_map.yaml", "configs/topic_map.yaml"),
    (
        "configs/hardware/go2/reference_to_base_extrinsic.yaml",
        "configs/reference_to_base_extrinsic.yaml",
    ),
    (
        "configs/hardware/go2/human_trust_registry.yaml",
        "configs/human_trust_registry.yaml",
    ),
)
TEMPLATE_NAMES = {
    ("DEV", "NAV"): "p8_real_nav_dev_template.yaml",
    ("DEV", "SHIFT"): "p8_real_shift_dev_template.yaml",
    ("CONFIRM", "NAV"): "p8_real_nav_confirmatory_template.yaml",
    ("CONFIRM", "SHIFT"): "p8_real_shift_confirmatory_template.yaml",
}
MATERIALIZED_NAMES = {
    ("DEV", "NAV"): "p8_real_nav_dev.yaml",
    ("DEV", "SHIFT"): "p8_real_shift_dev.yaml",
    ("CONFIRM", "NAV"): "p8_real_nav_confirmatory.yaml",
    ("CONFIRM", "SHIFT"): "p8_real_shift_confirmatory.yaml",
}


class IntegrationStageError(ValueError):
    """A source, signed gate, dependency, or immutable stage contract failed."""


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _json_object(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_bytes())
    except (OSError, json.JSONDecodeError) as error:
        raise IntegrationStageError(f"cannot read JSON object {path}: {error}") from error
    if not isinstance(value, dict):
        raise IntegrationStageError(f"expected JSON object: {path}")
    return value


def _write_new(path: Path, raw: bytes, mode: int = 0o644) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, mode)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
    except BaseException:
        path.unlink(missing_ok=True)
        raise


def _tracked_paths(root: Path) -> set[str]:
    result = subprocess.run(
        ["git", "ls-files", "-z"],
        cwd=root,
        check=True,
        capture_output=True,
    )
    return set(result.stdout.decode("utf-8").rstrip("\0").split("\0"))


def _tracked_file(root: Path, tracked: set[str], relative: str) -> Path:
    if relative not in tracked:
        raise IntegrationStageError(f"stage source is not tracked: {relative}")
    candidate = root / relative
    if candidate.is_symlink():
        raise IntegrationStageError(f"stage source is a symlink: {relative}")
    resolved = candidate.resolve(strict=True)
    if resolved != candidate or not resolved.is_file():
        raise IntegrationStageError(f"stage source is not a canonical regular file: {relative}")
    return resolved


def _require_argument_path(root: Path, supplied: Path, relative: str) -> Path:
    expected = (root / relative).resolve(strict=True)
    if supplied.is_symlink() or supplied.resolve(strict=True) != expected:
        raise IntegrationStageError(f"argument must resolve to tracked {relative}")
    return expected


def _copy(source: Path, destination: Path, *, mode: int = 0o644) -> None:
    if source.is_symlink() or not source.is_file():
        raise IntegrationStageError(f"copy source is not a regular file: {source}")
    _write_new(destination, source.read_bytes(), mode)


def _artifact_semantic(path: Path) -> str:
    if path.suffix == ".json":
        try:
            value = _json_object(path)
        except IntegrationStageError:
            return raw_sha256(path)
        for field in ("manifest_sha256", "report_sha256", "log_sha256"):
            candidate = value.get(field)
            if isinstance(candidate, str):
                return candidate
    return raw_sha256(path)


def _approval_relative(value: object) -> str:
    prefix = "test_reports/p8_gate_approvals/"
    if not isinstance(value, str) or not value.startswith(prefix):
        raise IntegrationStageError("gate signature approval path is not canonical")
    relative = value.removeprefix(prefix)
    parts = Path(relative).parts
    if (
        len(parts) != 2
        or parts[0] not in {"requests", "approvals"}
        or not parts[1].endswith(".json")
        or SHA256.fullmatch(parts[1][:-5]) is None
    ):
        raise IntegrationStageError("gate signature approval path is malformed")
    return relative


def _verify_approval_root(
    report: dict[str, Any],
    approval_root: Path,
    trust_registry: Path,
) -> tuple[tuple[str, Path], ...]:
    if approval_root.is_symlink():
        raise IntegrationStageError("gate approval root cannot be a symlink")
    root = approval_root.resolve(strict=True)
    if not root.is_dir() or {item.name for item in root.iterdir()} != {
        "requests",
        "approvals",
    }:
        raise IntegrationStageError("gate approval root top-level allowlist mismatch")
    expected: dict[str, Path] = {}
    roles: list[str] = []
    people: set[str] = set()
    keys: set[str] = set()
    for signature in report["signatures"]:
        if not isinstance(signature, dict) or set(signature) != SIGNATURE_FIELDS:
            raise IntegrationStageError("Gate A signature projection is malformed")
        role = signature.get("role")
        person = signature.get("person_id")
        key = signature.get("key_id")
        if not all(isinstance(value, str) for value in (role, person, key)):
            raise IntegrationStageError("Gate A signature identity is malformed")
        roles.append(str(role))
        people.add(str(person))
        keys.add(str(key))
        request_relative = _approval_relative(signature["approval_request_path"])
        approval_relative = _approval_relative(signature["human_approval_path"])
        if not request_relative.startswith("requests/") or not approval_relative.startswith(
            "approvals/"
        ):
            raise IntegrationStageError("Gate A signature artifact kind mismatch")
        request_path = root / request_relative
        approval_path = root / approval_relative
        for relative, path in (
            (request_relative, request_path),
            (approval_relative, approval_path),
        ):
            if path.is_symlink() or not path.is_file():
                raise IntegrationStageError(f"missing Gate A approval artifact: {relative}")
            if raw_sha256(path) != path.stem:
                raise IntegrationStageError(f"content-addressed approval filename mismatch: {relative}")
            expected[relative] = path
        request = _json_object(request_path)
        approval = _json_object(approval_path)
        verify_request(request, trust_registry)
        verify_approval(approval, request, trust_registry)
        if (
            request.get("subject_id") != "A"
            or request.get("subject_sha256") != report["report_preimage_sha256"]
            or signature["approval_request_sha256"] != request.get("request_sha256")
            or signature["human_approval_sha256"] != approval.get("approval_sha256")
            or signature["role"] != approval.get("role")
            or signature["person_id"] != approval.get("person_id")
            or signature["key_id"] != approval.get("key_id")
            or signature["signed_utc"] != approval.get("issued_utc")
            or signature["report_preimage_sha256"] != report["report_preimage_sha256"]
            or signature["candidate_release_sha256"] != report["candidate_release_sha256"]
        ):
            raise IntegrationStageError("Gate A signature projection does not match signed bytes")
    if (
        tuple(roles) != GATE_ROLES["A"]
        or len(people) != len(roles)
        or len(keys) != len(roles)
    ):
        raise IntegrationStageError("Gate A does not contain its exact distinct signer set")
    actual: set[str] = set()
    for directory in ("requests", "approvals"):
        child = root / directory
        if child.is_symlink() or not child.is_dir():
            raise IntegrationStageError("gate approval subtype root is unsafe")
        for path in child.iterdir():
            if path.is_symlink() or not path.is_file():
                raise IntegrationStageError("gate approval root contains an extra type")
            actual.add(f"{directory}/{path.name}")
    if actual != set(expected):
        raise IntegrationStageError("gate approval root contains missing or orphan artifacts")
    return tuple(
        sorted(expected.items(), key=lambda item: item[0].encode("utf-8"))
    )


def _verify_evidence_root(
    report: dict[str, Any], evidence_root: Path
) -> tuple[Path, dict[str, Any]]:
    if evidence_root.is_symlink():
        raise IntegrationStageError("gate evidence root cannot be a symlink")
    root = evidence_root.resolve(strict=True)
    if not root.is_dir() or {item.name for item in root.iterdir()} != {"gate_a"}:
        raise IntegrationStageError("gate evidence root must contain exactly gate_a")
    gate = root / "gate_a"
    manifest_path = gate / "evidence_manifest.json"
    checksum_path = gate / "checksums.sha256"
    if gate.is_symlink() or manifest_path.is_symlink() or checksum_path.is_symlink():
        raise IntegrationStageError("Gate A evidence contains a symlink")
    manifest = _json_object(manifest_path)
    if (
        set(manifest) != EVIDENCE_FIELDS
        or manifest.get("schema_version") != "p8.gate-evidence-manifest.v1"
        or manifest.get("gate_id") != "A"
        or manifest.get("source_commit") != report["source_commit"]
        or manifest.get("integration_stage_manifest_sha256") is not None
    ):
        raise IntegrationStageError("Gate A evidence manifest identity mismatch")
    items = manifest.get("files")
    if not isinstance(items, list):
        raise IntegrationStageError("Gate A evidence files must be an array")
    indexed: dict[str, dict[str, Any]] = {}
    for item in items:
        if not isinstance(item, dict) or set(item) != EVIDENCE_ITEM_FIELDS:
            raise IntegrationStageError("Gate A evidence item is malformed")
        relative = item.get("relative_path")
        if (
            not isinstance(relative, str)
            or relative in indexed
            or relative.startswith("/")
            or ".." in Path(relative).parts
        ):
            raise IntegrationStageError("Gate A evidence relative path is invalid")
        path = gate / relative
        if path.is_symlink() or not path.is_file() or path.resolve().parent == root:
            raise IntegrationStageError(f"Gate A evidence file is unsafe: {relative}")
        raw = path.read_bytes()
        if (
            item.get("artifact_kind") != "GATE_A_EVIDENCE"
            or item.get("raw_sha256") != hashlib.sha256(raw).hexdigest()
            or item.get("semantic_sha256") != _artifact_semantic(path)
            or item.get("size_bytes") != len(raw)
        ):
            raise IntegrationStageError(f"Gate A evidence item hash mismatch: {relative}")
        indexed[relative] = item
    actual_files: set[str] = set()
    for path in gate.rglob("*"):
        if path.is_symlink():
            raise IntegrationStageError("Gate A evidence tree contains a symlink")
        if path.is_file() and path not in {manifest_path, checksum_path}:
            actual_files.add(path.relative_to(gate).as_posix())
    if actual_files != set(indexed):
        raise IntegrationStageError("Gate A evidence manifest is not an exact tree index")
    preimage = {
        "files": items,
        "total_file_count": len(items),
        "total_bytes": sum(int(item["size_bytes"]) for item in items),
    }
    if (
        manifest.get("total_file_count") != preimage["total_file_count"]
        or manifest.get("total_bytes") != preimage["total_bytes"]
        or manifest.get("evidence_tree_sha256") != semantic_sha256(preimage)
        or manifest.get("manifest_sha256")
        != semantic_sha256(manifest, exclude_fields=frozenset({"manifest_sha256"}))
    ):
        raise IntegrationStageError("Gate A evidence manifest aggregate hash mismatch")
    checksum_sources = [gate / relative for relative in indexed]
    checksum_sources.append(manifest_path)
    expected_checksum = b"".join(
        f"{raw_sha256(path)}  {path.relative_to(gate).as_posix()}\n".encode()
        for path in sorted(
            checksum_sources,
            key=lambda item: item.relative_to(gate).as_posix().encode("utf-8"),
        )
    )
    if checksum_path.read_bytes() != expected_checksum:
        raise IntegrationStageError("Gate A local checksums do not match evidence bytes")
    artifacts = report.get("artifacts")
    expected_artifact = {
        "artifact_kind": "GATE_A_EVIDENCE_MANIFEST",
        "path": "test_reports/p8_gate_evidence/gate_a/evidence_manifest.json",
        "semantic_sha256": manifest["manifest_sha256"],
        "raw_sha256": raw_sha256(manifest_path),
        "size_bytes": len(manifest_path.read_bytes()),
    }
    if artifacts != [expected_artifact]:
        raise IntegrationStageError("Gate A report evidence reference mismatch")
    return gate, manifest


def _verify_signed_gate_a(
    gate_a_path: Path,
    approval_root: Path,
    evidence_root: Path,
    trust_registry: Path,
) -> tuple[dict[str, Any], tuple[tuple[str, Path], ...], Path]:
    if gate_a_path.is_symlink() or not gate_a_path.resolve(strict=True).is_file():
        raise IntegrationStageError("signed Gate A path must be a regular file")
    report = _json_object(gate_a_path)
    if (
        set(report) != GATE_FIELDS
        or report.get("gate_id") != "A"
        or report.get("status") != "PASS"
        or report.get("dataset_role") != "CONFIRM"
        or report.get("worktree_clean") is not True
        or report.get("remote_synced") is not True
        or report.get("source_commit") != report.get("remote_commit")
        or report.get("candidate_release_sha256") != "NOT_APPLICABLE"
        or report.get("serious_safety_events") != 0
        or report.get("blockers") != []
        or not isinstance(report.get("signatures"), list)
        or len(report["signatures"]) != 1
    ):
        raise IntegrationStageError("signed Gate A status/identity contract mismatch")
    unsigned = deepcopy(report)
    unsigned["signatures"] = []
    expected_preimage = semantic_sha256(
        unsigned, exclude_fields=frozenset({"report_preimage_sha256"})
    )
    if report.get("report_preimage_sha256") != expected_preimage:
        raise IntegrationStageError("signed Gate A preimage hash mismatch")
    approvals = _verify_approval_root(report, approval_root, trust_registry)
    gate_evidence, _manifest = _verify_evidence_root(report, evidence_root)
    return report, approvals, gate_evidence


def _schedule(
    directory: Path,
    role: str,
    nav: P8ExperimentConfig,
    shift: P8ExperimentConfig,
    generator_sha256: str,
) -> tuple[dict[str, Any], str, str]:
    if directory.is_symlink():
        raise IntegrationStageError(f"{role} schedule directory cannot be a symlink")
    root = directory.resolve(strict=True)
    if not root.is_dir() or {item.name for item in root.iterdir()} != set(SCHEDULE_FILES):
        raise IntegrationStageError(f"{role} schedule directory exact allowlist mismatch")
    for name in SCHEDULE_FILES:
        path = root / name
        if path.is_symlink() or not path.is_file():
            raise IntegrationStageError(f"{role} schedule contains an unsafe path")
    manifest_path = root / "schedule_manifest.json"
    manifest = _json_object(manifest_path)
    if (
        set(manifest) != SCHEDULE_MANIFEST_FIELDS
        or manifest.get("schema_version") != "p8.schedule-manifest.v1"
        or manifest.get("dataset_role") != role
        or manifest.get("run_id") != nav.run_id
        or shift.run_id != nav.run_id
        or manifest.get("protocol_version") != nav.protocol_version
        or shift.protocol_version != nav.protocol_version
        or manifest.get("nav_config_template_sha256") != nav.raw_sha256
        or manifest.get("shift_config_template_sha256") != shift.raw_sha256
        or manifest.get("generator_source_sha256") != generator_sha256
    ):
        raise IntegrationStageError(f"{role} schedule manifest provenance mismatch")
    entries = manifest.get("entries")
    expected_ids = (
        "nav_block_schedule",
        "shift_block_schedule",
        "shift_date_order",
    )
    if not isinstance(entries, list) or len(entries) != 3:
        raise IntegrationStageError(f"{role} schedule manifest entry count mismatch")
    for entry, schedule_id in zip(entries, expected_ids, strict=True):
        if (
            not isinstance(entry, dict)
            or set(entry) != SCHEDULE_ENTRY_FIELDS
            or entry.get("schedule_id") != schedule_id
            or entry.get("schedule_path") != f"{schedule_id}.csv"
            or entry.get("schedule_sha256")
            != raw_sha256(root / f"{schedule_id}.csv")
        ):
            raise IntegrationStageError(f"{role} schedule entry binding mismatch")
    robot_ids: set[str] = set()
    for basename in ("nav_block_schedule.csv", "shift_block_schedule.csv"):
        with (root / basename).open(newline="", encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
        if not rows:
            raise IntegrationStageError(f"{role} schedule {basename} is empty")
        for row in rows:
            if row.get("dataset_role") != role or row.get("run_id") != nav.run_id:
                raise IntegrationStageError(f"{role} schedule row identity mismatch")
            robot = row.get("robot_id")
            if not robot:
                raise IntegrationStageError(f"{role} schedule row has no robot identity")
            robot_ids.add(robot)
    if len(robot_ids) != 1:
        raise IntegrationStageError(f"{role} schedule does not have one robot identity")
    return manifest, raw_sha256(manifest_path), next(iter(robot_ids))


def _materialized_bytes(
    config: P8ExperimentConfig,
    source_commit: str,
    container_digest: str,
    schedule_digest: str,
) -> bytes:
    data = deepcopy(dict(config.data))
    data["schema_version"] = (
        "p8.nav.v1" if config.protocol == "NAV" else "p8.shift.v1"
    )
    data["release_root"] = "."
    data["source_commit"] = source_commit
    data["container_digest"] = container_digest
    data["schedule"] = {
        "path": "schedules/schedule_manifest.json",
        "file_sha256": schedule_digest,
    }
    return yaml.safe_dump(
        data,
        allow_unicode=True,
        default_flow_style=False,
        sort_keys=False,
    ).encode("utf-8")


def _dependency_environment(
    root: Path,
    tracked: set[str],
) -> list[tuple[str, str, str, Path]]:
    manifest_path = _tracked_file(
        root, tracked, "env/robot/third_party_robot_dependencies.yaml"
    )
    value = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    if (
        not isinstance(value, dict)
        or set(value) != {"schema_version", "dependencies", "manifest_sha256"}
        or value.get("schema_version") != "p8.robot-dependencies.v1"
        or not isinstance(value.get("dependencies"), list)
        or len(value["dependencies"]) != 3
        or value.get("manifest_sha256")
        != semantic_sha256(value, exclude_fields=frozenset({"manifest_sha256"}))
    ):
        raise IntegrationStageError("robot dependency manifest contract mismatch")
    projected: list[tuple[str, str, str, Path]] = []
    expected_evidence: set[str] = set()
    for dependency, dependency_id in zip(
        value["dependencies"], DEPENDENCY_IDS, strict=True
    ):
        stem = dependency_id.lower()
        license_source = f"env/robot/dependency_evidence/{stem}.LICENSE.txt"
        license_release = f"environment/dependency_evidence/{stem}.LICENSE.txt"
        if (
            not isinstance(dependency, dict)
            or set(dependency) != DEPENDENCY_FIELDS
            or dependency.get("dependency_id") != dependency_id
            or dependency.get("repository_url", "").startswith(("https://", "ssh://"))
            is not True
            or COMMIT.fullmatch(str(dependency.get("commit_sha40"))) is None
            or not isinstance(dependency.get("license_spdx"), str)
            or not dependency["license_spdx"]
            or dependency.get("license_evidence_source_path") != license_source
            or dependency.get("license_evidence_release_path") != license_release
            or dependency.get("patch_status") not in {"CLEAN", "PATCHED"}
            or "UNSET-P8-NOT-INTEGRATED" in dependency.values()
        ):
            raise IntegrationStageError(f"{dependency_id} dependency pin is not releasable")
        license_path = _tracked_file(root, tracked, license_source)
        if dependency.get("license_evidence_raw_sha256") != raw_sha256(license_path):
            raise IntegrationStageError(f"{dependency_id} license evidence hash mismatch")
        logical = f"{stem}_license"
        projected.append((logical, license_source, license_release, license_path))
        expected_evidence.add(license_source.removeprefix("env/robot/dependency_evidence/"))
        if dependency["patch_status"] == "CLEAN":
            if any(
                dependency.get(field) is not None
                for field in (
                    "patch_source_path",
                    "patch_release_path",
                    "patch_raw_sha256",
                )
            ):
                raise IntegrationStageError(f"{dependency_id} CLEAN patch fields are not null")
        else:
            patch_source = f"env/robot/dependency_evidence/patches/{stem}.patch"
            patch_release = f"environment/dependency_evidence/patches/{stem}.patch"
            if (
                dependency.get("patch_source_path") != patch_source
                or dependency.get("patch_release_path") != patch_release
            ):
                raise IntegrationStageError(f"{dependency_id} patch paths are not canonical")
            patch_path = _tracked_file(root, tracked, patch_source)
            if dependency.get("patch_raw_sha256") != raw_sha256(patch_path):
                raise IntegrationStageError(f"{dependency_id} patch evidence hash mismatch")
            projected.append((f"{stem}_patch", patch_source, patch_release, patch_path))
            expected_evidence.add(
                patch_source.removeprefix("env/robot/dependency_evidence/")
            )
    evidence_root = root / "env/robot/dependency_evidence"
    if evidence_root.is_symlink() or not evidence_root.is_dir():
        raise IntegrationStageError("dependency evidence root is missing or unsafe")
    actual_evidence = {
        path.relative_to(evidence_root).as_posix()
        for path in evidence_root.rglob("*")
        if path.is_file()
    }
    if any(path.is_symlink() for path in evidence_root.rglob("*")):
        raise IntegrationStageError("dependency evidence tree contains a symlink")
    if actual_evidence != expected_evidence:
        raise IntegrationStageError("dependency evidence exact allowlist mismatch")
    return projected


def _environment(
    root: Path,
    tracked: set[str],
) -> list[tuple[str, str, str, Path]]:
    projected = [
        (logical, source, release, _tracked_file(root, tracked, source))
        for logical, source, release in ENVIRONMENT_FILES
    ]
    docker = next(path for logical, _source, _release, path in projected if logical == "robot_container_recipe")
    first_line = docker.read_text(encoding="utf-8").splitlines()[0]
    if not re.fullmatch(r"FROM\s+[^\s]+@sha256:[0-9a-f]{64}", first_line):
        raise IntegrationStageError("robot Dockerfile base image is not digest-pinned")
    projected.extend(_dependency_environment(root, tracked))
    return projected


def _project_scripts(root: Path) -> dict[str, str]:
    text = (root / "pyproject.toml").read_text(encoding="utf-8")
    match = re.search(
        r"(?ms)^\[project\.scripts\]\s*\n(?P<body>.*?)(?=^\[|\Z)",
        text,
    )
    if match is None:
        raise IntegrationStageError("pyproject console scripts table is missing")
    scripts: dict[str, str] = {}
    for raw_line in match.group("body").splitlines():
        if not raw_line.strip():
            continue
        item = re.fullmatch(
            r'([A-Za-z0-9_-]+)\s*=\s*"([^"]+)"\s*',
            raw_line,
        )
        if item is None or item.group(1) in scripts:
            raise IntegrationStageError("pyproject console scripts table is malformed")
        scripts[item.group(1)] = item.group(2)
    return scripts


def _wrapper_bytes(source_module_path: str) -> bytes:
    module = source_module_path.removeprefix("src/").removesuffix(".py").replace("/", ".")
    return (
        "#!/usr/bin/python3\n"
        f"from {module} import main\n\n"
        'if __name__ == "__main__":\n'
        "    raise SystemExit(main())\n"
    ).encode()


def _tools_manifest(
    root: Path,
    staging_common: Path,
    tracked: set[str],
    source_commit: str,
    container_digest: str,
    environment: list[tuple[str, str, str, Path]],
) -> dict[str, Any]:
    scripts = _project_scripts(root)
    entries: list[dict[str, Any]] = []
    process_env = os.environ.copy()
    process_env["PYTHONPATH"] = os.pathsep.join(
        [str(root / "src"), process_env.get("PYTHONPATH", "")]
    ).rstrip(os.pathsep)
    for logical, console, source_relative in WRAPPERS:
        expected_entry = (
            source_relative.removeprefix("src/").removesuffix(".py").replace("/", ".")
            + ":main"
        )
        if scripts.get(console) != expected_entry:
            raise IntegrationStageError(f"pyproject console binding mismatch: {console}")
        source = _tracked_file(root, tracked, source_relative)
        release_relative = f"tools/{logical}"
        wrapper = staging_common / release_relative
        raw = _wrapper_bytes(source_relative)
        _write_new(wrapper, raw, 0o555)
        result = subprocess.run(
            [sys.executable, str(wrapper), "--help"],
            cwd=root,
            env=process_env,
            check=False,
            capture_output=True,
        )
        if result.returncode != 0 or result.stderr:
            raise IntegrationStageError(f"generated wrapper --help failed: {logical}")
        entries.append(
            {
                "logical_name": logical,
                "console_entry": console,
                "source_module_path": source_relative,
                "source_module_sha256": raw_sha256(source),
                "release_wrapper_path": release_relative,
                "release_wrapper_sha256": hashlib.sha256(raw).hexdigest(),
                "release_mode": 365,
                "help_stdout_sha256": hashlib.sha256(result.stdout).hexdigest(),
            }
        )
    lock_files = []
    for logical, source_relative, release_relative, source in sorted(
        environment, key=lambda item: item[0].encode("utf-8")
    ):
        digest = raw_sha256(source)
        lock_files.append(
            {
                "logical_name": logical,
                "source_path": source_relative,
                "source_raw_sha256": digest,
                "release_path": release_relative,
                "release_raw_sha256": digest,
            }
        )
    manifest: dict[str, Any] = {
        "schema_version": "p8.tools-manifest.v1",
        "source_commit": source_commit,
        "container_image_digest": container_digest,
        "python_version": platform.python_version(),
        "entries": entries,
        "lock_files": lock_files,
        "manifest_sha256": "",
    }
    manifest["manifest_sha256"] = semantic_sha256(
        manifest, exclude_fields=frozenset({"manifest_sha256"})
    )
    _write_new(
        staging_common / "tools_manifest.json",
        canonical_json(manifest) + b"\n",
    )
    return manifest


def _runtime_items(stage_root: Path) -> list[dict[str, object]]:
    items: list[dict[str, object]] = []
    for path in stage_root.rglob("*"):
        if path.is_symlink():
            raise IntegrationStageError("integration stage contains a symlink")
        if not path.is_file():
            continue
        relative = path.relative_to(stage_root).as_posix()
        if relative in {"integration_stage_manifest.json", "checksums.sha256"}:
            continue
        raw = path.read_bytes()
        items.append(
            {
                "relative_path": relative,
                "raw_sha256": hashlib.sha256(raw).hexdigest(),
                "size_bytes": len(raw),
            }
        )
    return sorted(items, key=lambda item: str(item["relative_path"]).encode("utf-8"))


def stage_integration(
    *,
    repository_root: Path,
    nav_template: Path,
    shift_template: Path,
    dev_schedule_dir: Path,
    confirm_schedule_dir: Path,
    topic_map: Path,
    safety: Path,
    extrinsic: Path,
    trust_registry: Path,
    criteria: Path,
    analysis_plan_template: Path,
    container_image_digest_file: Path,
    gate_a: Path,
    gate_approval_root: Path,
    gate_evidence_root: Path,
    output_dir: Path,
    report_path: Path,
    now: Any = None,
) -> tuple[dict[str, Any], int]:
    """Build an immutable integration stage after full offline Gate A verification."""

    started = _utc_now()
    root = repository_root.resolve(strict=True)
    if repository_root.is_symlink() or not root.is_dir():
        raise IntegrationStageError("repository root is unsafe")
    output = output_dir.parent.resolve(strict=True) / output_dir.name
    report = report_path.parent.resolve(strict=True) / report_path.name
    if output_dir.is_symlink() or output.exists() or output in report.parents or report == output:
        raise IntegrationStageError("stage output must be new and report must be outside it")
    tracked = _tracked_paths(root)
    head = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=root, check=True, capture_output=True
    ).stdout.decode("ascii").strip()
    status = subprocess.run(
        ["git", "status", "--porcelain=v1", "--untracked-files=all"],
        cwd=root,
        check=True,
        capture_output=True,
    ).stdout
    if status:
        raise IntegrationStageError("repository must be clean before staging")
    confirm_nav_path = _require_argument_path(
        root,
        nav_template,
        "configs/experiments/p8_real_nav_confirmatory_template.yaml",
    )
    confirm_shift_path = _require_argument_path(
        root,
        shift_template,
        "configs/experiments/p8_real_shift_confirmatory_template.yaml",
    )
    argument_paths = (
        (topic_map, "configs/hardware/go2/topic_map.yaml"),
        (safety, "configs/hardware/go2/p8_real_safety.yaml"),
        (extrinsic, "configs/hardware/go2/reference_to_base_extrinsic.yaml"),
        (trust_registry, "configs/hardware/go2/human_trust_registry.yaml"),
        (criteria, "configs/experiments/p8_safety_review_criteria.yaml"),
        (
            analysis_plan_template,
            "configs/experiments/p8_analysis_plan_template.yaml",
        ),
    )
    for supplied, relative in argument_paths:
        _require_argument_path(root, supplied, relative)
    configs = validate_tracked_bundle(root)
    nav_dev, nav_confirm, shift_dev, shift_confirm = configs
    if (
        nav_confirm.source_path != confirm_nav_path
        or shift_confirm.source_path != confirm_shift_path
    ):
        raise IntegrationStageError("confirmatory template identity mismatch")
    gate_report, approval_files, evidence_source = _verify_signed_gate_a(
        gate_a.resolve(strict=True),
        gate_approval_root,
        gate_evidence_root,
        trust_registry,
    )
    if (
        gate_report["source_commit"] != head
        or gate_report["remote_commit"] != head
        or not isinstance(gate_report.get("remote_ref"), str)
        or COMMIT.fullmatch(head) is None
    ):
        raise IntegrationStageError("signed Gate A does not bind repository HEAD")
    digest_raw = container_image_digest_file.resolve(strict=True).read_bytes()
    try:
        container_digest = digest_raw.decode("ascii").strip()
    except UnicodeDecodeError as error:
        raise IntegrationStageError("container digest file is not ASCII") from error
    if (
        container_image_digest_file.is_symlink()
        or OCI_DIGEST.fullmatch(container_digest) is None
        or digest_raw.decode("ascii").splitlines() != [container_digest]
    ):
        raise IntegrationStageError("container digest file must contain exactly one OCI digest")
    generator = _tracked_file(
        root, tracked, "src/calibagent/hardware/go2/schedule.py"
    )
    dev_manifest, dev_schedule_digest, dev_robot = _schedule(
        dev_schedule_dir,
        "DEV",
        nav_dev,
        shift_dev,
        raw_sha256(generator),
    )
    confirm_manifest, confirm_schedule_digest, confirm_robot = _schedule(
        confirm_schedule_dir,
        "CONFIRM",
        nav_confirm,
        shift_confirm,
        raw_sha256(generator),
    )
    if (
        dev_robot != confirm_robot
        or confirm_robot != gate_report["robot_id"]
        or confirm_manifest["run_id"] != gate_report["run_id"]
        or dev_manifest["run_id"] == confirm_manifest["run_id"]
    ):
        raise IntegrationStageError("Gate A/template/schedule robot or run identity mismatch")
    environment = _environment(root, tracked)
    parent = output.parent
    staging = Path(tempfile.mkdtemp(prefix=f".{output.name}.", dir=parent))
    clock = now if callable(now) else _utc_now
    try:
        common = staging / "common"
        for source_relative, release_relative in COMMON_SOURCE_FILES:
            source = _tracked_file(root, tracked, source_relative)
            _copy(source, common / release_relative)
        for map_id in MAP_IDS:
            for relative in (
                f"configs/maps/{map_id}.yaml",
                f"configs/maps/evidence/{map_id}/survey.csv",
                f"configs/maps/evidence/{map_id}/overview_photo.jpg",
            ):
                source = _tracked_file(root, tracked, relative)
                _copy(source, common / relative.removeprefix("configs/"))
        for basename in NAV_COMMAND_FILES:
            relative = f"configs/commands/nav/{basename}"
            _copy(
                _tracked_file(root, tracked, relative),
                common / relative.removeprefix("configs/"),
            )
        for basename in SHIFT_COMMAND_FILES:
            relative = f"configs/commands/shift/{basename}"
            _copy(
                _tracked_file(root, tracked, relative),
                common / relative.removeprefix("configs/"),
            )
        schema_sources = sorted(
            (
                relative
                for relative in tracked
                if relative.startswith("schemas/p8/")
            ),
            key=lambda value: value.encode("utf-8"),
        )
        if not schema_sources:
            raise IntegrationStageError("tracked P8 schema set is empty")
        for relative in schema_sources:
            _copy(
                _tracked_file(root, tracked, relative),
                common / "schemas" / relative.removeprefix("schemas/p8/"),
            )
        for _logical, _source_relative, release_relative, source in environment:
            _copy(source, common / release_relative)
        tools_manifest = _tools_manifest(
            root,
            common,
            tracked,
            head,
            container_digest,
            environment,
        )
        gate_destination = (
            common / "test_reports/p8_gates/gate_a_software.json"
        )
        _copy(gate_a.resolve(strict=True), gate_destination)
        for relative, source in approval_files:
            _copy(
                source,
                common / "test_reports/p8_gate_approvals" / relative,
                mode=0o640,
            )
        evidence_destination = (
            common / "test_reports/p8_gate_evidence/gate_a"
        )
        shutil.copytree(evidence_source, evidence_destination)
        if any(path.is_symlink() for path in evidence_destination.rglob("*")):
            raise IntegrationStageError("copied Gate A evidence unexpectedly contains a symlink")
        schedule_sources = {
            "DEV": dev_schedule_dir.resolve(strict=True),
            "CONFIRM": confirm_schedule_dir.resolve(strict=True),
        }
        schedule_digests = {
            "DEV": dev_schedule_digest,
            "CONFIRM": confirm_schedule_digest,
        }
        ordered_configs = (
            ("DEV", "NAV", nav_dev),
            ("DEV", "SHIFT", shift_dev),
            ("CONFIRM", "NAV", nav_confirm),
            ("CONFIRM", "SHIFT", shift_confirm),
        )
        materializations: list[dict[str, str]] = []
        for role, protocol, config in ordered_configs:
            schedules = staging / f"views/{role}/schedules"
            if not schedules.exists():
                for basename in SCHEDULE_FILES:
                    _copy(schedule_sources[role] / basename, schedules / basename)
            relative = f"views/{role}/configs/{MATERIALIZED_NAMES[(role, protocol)]}"
            destination = staging / relative
            raw = _materialized_bytes(
                config,
                head,
                container_digest,
                schedule_digests[role],
            )
            _write_new(destination, raw)
            loaded = load_experiment_config(destination)
            if (
                loaded.template
                or loaded.protocol != protocol
                or loaded.dataset_role != role
                or loaded.run_id != config.run_id
            ):
                raise IntegrationStageError(f"{role}/{protocol} materialized config failed replay")
            materializations.append(
                {
                    "dataset_role": role,
                    "protocol": protocol,
                    "template_path": (
                        f"configs/experiments/{TEMPLATE_NAMES[(role, protocol)]}"
                    ),
                    "template_raw_sha256": config.raw_sha256,
                    "materialized_path": relative,
                    "materialized_raw_sha256": hashlib.sha256(raw).hexdigest(),
                    "schedule_manifest_raw_sha256": schedule_digests[role],
                }
            )
        runtime = _runtime_items(staging)
        runtime_subset = semantic_sha256(runtime)
        created = clock()
        if not isinstance(created, str):
            raise IntegrationStageError("stage clock must return a UTC string")
        manifest: dict[str, Any] = {
            "schema_version": "p8.integration-stage.v1",
            "stage_id": f"P8-STAGE-{runtime_subset[:16]}",
            "dataset_role": "CONFIRM",
            "robot_id": confirm_robot,
            "run_id": confirm_manifest["run_id"],
            "dev_run_id": dev_manifest["run_id"],
            "source_commit": head,
            "remote_ref": gate_report["remote_ref"],
            "remote_commit": gate_report["remote_commit"],
            "container_image_digest": container_digest,
            "gate_a_path": "common/test_reports/p8_gates/gate_a_software.json",
            "gate_a_sha256": raw_sha256(gate_destination),
            "runtime_paths": runtime,
            "config_materializations": materializations,
            "dev_schedule_manifest_path": (
                "views/DEV/schedules/schedule_manifest.json"
            ),
            "dev_schedule_manifest_sha256": dev_schedule_digest,
            "confirm_schedule_manifest_path": (
                "views/CONFIRM/schedules/schedule_manifest.json"
            ),
            "confirm_schedule_manifest_sha256": confirm_schedule_digest,
            "analysis_plan_template_path": (
                "common/protocol/analysis_plan_template.yaml"
            ),
            "analysis_plan_template_sha256": raw_sha256(
                common / "protocol/analysis_plan_template.yaml"
            ),
            "runtime_subset_sha256": runtime_subset,
            "created_utc": created,
            "stage_manifest_sha256": "",
        }
        manifest["stage_manifest_sha256"] = semantic_sha256(
            manifest, exclude_fields=frozenset({"stage_manifest_sha256"})
        )
        manifest_path = staging / "integration_stage_manifest.json"
        _write_new(manifest_path, canonical_json(manifest) + b"\n")
        checksum_paths = [
            staging / str(item["relative_path"]) for item in runtime
        ]
        checksum_paths.append(manifest_path)
        checksums = b"".join(
            f"{raw_sha256(path)}  {path.relative_to(staging).as_posix()}\n".encode()
            for path in sorted(
                checksum_paths,
                key=lambda item: item.relative_to(staging).as_posix().encode("utf-8"),
            )
        )
        _write_new(staging / "checksums.sha256", checksums)
        os.rename(staging, output)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    manifest_path = output / "integration_stage_manifest.json"
    operation_report: dict[str, Any] = {
        "schema_version": "p8.operation-report.v1",
        "operation": "STAGE_INTEGRATION",
        "mode": "BUILD",
        "dataset_role": "CONFIRM",
        "run_id": confirm_manifest["run_id"],
        "block_id": None,
        "shift_id": None,
        "scientific_unit_id": None,
        "request_uuid": None,
        "previous_attempt_uid": None,
        "dry_run": False,
        "armed": False,
        "input_refs": [
            {
                "relative_path": str(gate_a.resolve(strict=True)),
                "semantic_sha256": gate_report["report_preimage_sha256"],
                "raw_sha256": raw_sha256(gate_a.resolve(strict=True)),
                "size_bytes": len(gate_a.resolve(strict=True).read_bytes()),
                "schema_version": "p8.gate.v1",
            }
        ],
        "read_paths": sorted(
            {
                str(root),
                str(dev_schedule_dir.resolve(strict=True)),
                str(confirm_schedule_dir.resolve(strict=True)),
                str(gate_a.resolve(strict=True)),
                str(gate_approval_root.resolve(strict=True)),
                str(gate_evidence_root.resolve(strict=True)),
                str(container_image_digest_file.resolve(strict=True)),
            }
        ),
        "written_paths": [str(output), str(report)],
        "state_before": None,
        "state_after": {
            "stage_id": manifest["stage_id"],
            "stage_manifest_sha256": manifest["stage_manifest_sha256"],
            "tools_manifest_sha256": tools_manifest["manifest_sha256"],
        },
        "artifact_refs": [
            {
                "relative_path": str(manifest_path),
                "semantic_sha256": manifest["stage_manifest_sha256"],
                "raw_sha256": raw_sha256(manifest_path),
                "size_bytes": len(manifest_path.read_bytes()),
                "schema_version": "p8.integration-stage.v1",
            }
        ],
        "started_utc": started,
        "finished_utc": _utc_now(),
        "exit_code": 0,
        "reason_codes": [],
        "report_sha256": "",
    }
    operation_report["report_sha256"] = semantic_sha256(
        operation_report, exclude_fields=frozenset({"report_sha256"})
    )
    return operation_report, 0
