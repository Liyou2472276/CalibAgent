"""Strict Gate B static-no-motion preflight records.

The core is deliberately independent of ROS. A commissioned live probe is
injected at the boundary, which keeps unit tests deterministic and makes a
missing robot adapter fail closed instead of manufacturing readiness.
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.config import P8ExperimentConfig, load_experiment_config

SHA256 = re.compile(r"^[0-9a-f]{64}$")
COMMIT = re.compile(r"^[0-9a-f]{40}$")
LIVE_FIELDS = (
    "topic_contract_passed",
    "qos_passed",
    "single_writer_passed",
    "zero_readback_passed",
    "estop_ready",
    "watchdog_ready",
    "clock_ready",
    "reference_ready",
    "firmware_ready",
    "battery_ready",
)
STAGE_FIELDS = frozenset(
    {
        "schema_version",
        "stage_id",
        "dataset_role",
        "robot_id",
        "run_id",
        "dev_run_id",
        "source_commit",
        "remote_ref",
        "remote_commit",
        "container_image_digest",
        "gate_a_path",
        "gate_a_sha256",
        "runtime_paths",
        "config_materializations",
        "dev_schedule_manifest_path",
        "dev_schedule_manifest_sha256",
        "confirm_schedule_manifest_path",
        "confirm_schedule_manifest_sha256",
        "analysis_plan_template_path",
        "analysis_plan_template_sha256",
        "runtime_subset_sha256",
        "created_utc",
        "stage_manifest_sha256",
    }
)
CONFIG_BASENAMES = {
    "NAV": "p8_real_nav_confirmatory.yaml",
    "SHIFT": "p8_real_shift_confirmatory.yaml",
}


class StaticPreflightError(ValueError):
    """The immutable stage or invocation is malformed."""


@dataclass(frozen=True)
class LiveChecks:
    """One real, same-invocation static observation cut."""

    topic_contract_passed: bool
    qos_passed: bool
    single_writer_passed: bool
    zero_readback_passed: bool
    estop_ready: bool
    watchdog_ready: bool
    clock_ready: bool
    reference_ready: bool
    firmware_ready: bool
    battery_ready: bool
    nonzero_command_count: int = 0
    reason_codes: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.nonzero_command_count < 0:
            raise ValueError("nonzero command count cannot be negative")
        if tuple(sorted(set(self.reason_codes))) != self.reason_codes:
            raise ValueError("live reason codes must be sorted and unique")


LiveProbe = Callable[[Path, Path, Path, Path], LiveChecks]


def _failed_live_probe(reason: str) -> LiveChecks:
    return LiveChecks(
        False,
        False,
        False,
        False,
        False,
        False,
        False,
        False,
        False,
        False,
        reason_codes=(reason,),
    )


def unavailable_live_probe(
    _stage_root: Path, _config: Path, _schedule: Path, _robot_state_root: Path
) -> LiveChecks:
    """Fail closed until the commissioned ROS state/readback adapter is present."""

    return _failed_live_probe("LIVE_PROBE_NOT_COMMISSIONED")


def _live_probe_executable() -> Path | None:
    """Resolve a real executable from the active, ordered ROS overlay."""

    for raw_prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not raw_prefix:
            continue
        prefix = Path(raw_prefix)
        candidate = prefix / "lib/calibagent_go2/p8_static_live_probe"
        try:
            if candidate.is_symlink():
                continue
            resolved_prefix = prefix.resolve(strict=True)
            resolved = candidate.resolve(strict=True)
        except OSError:
            continue
        if (
            resolved.is_file()
            and resolved.is_relative_to(resolved_prefix)
            and os.access(resolved, os.X_OK)
        ):
            return resolved
    return None


def _ament_python_paths() -> tuple[str, ...]:
    """Return canonical Python package directories from active ROS prefixes."""

    paths: list[str] = []
    seen: set[str] = set()
    for raw_prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not raw_prefix:
            continue
        prefix = Path(raw_prefix)
        try:
            resolved_prefix = prefix.resolve(strict=True)
        except OSError:
            continue
        candidates = sorted(
            prefix.glob("lib/python*/site-packages"),
            key=lambda item: str(item).encode("utf-8"),
        )
        for candidate in candidates:
            try:
                if candidate.is_symlink():
                    continue
                resolved = candidate.resolve(strict=True)
            except OSError:
                continue
            value = str(resolved)
            if resolved.is_dir() and resolved.is_relative_to(resolved_prefix) and value not in seen:
                paths.append(value)
                seen.add(value)
    return tuple(paths)


def _parse_live_probe_output(raw: str) -> LiveChecks:
    value = json.loads(raw)
    expected_fields = set(LIVE_FIELDS) | {"nonzero_command_count", "reason_codes"}
    if not isinstance(value, dict) or set(value) != expected_fields:
        raise ValueError("live probe JSON fields mismatch")
    if any(type(value[field]) is not bool for field in LIVE_FIELDS):
        raise ValueError("live probe check fields must be exact booleans")
    count = value["nonzero_command_count"]
    if type(count) is not int or count < 0:
        raise ValueError("live probe nonzero count is invalid")
    reasons = value["reason_codes"]
    if (
        not isinstance(reasons, list)
        or any(not isinstance(reason, str) or not reason for reason in reasons)
        or reasons != sorted(set(reasons), key=lambda item: item.encode("utf-8"))
    ):
        raise ValueError("live probe reason codes are invalid")
    return LiveChecks(
        **{field: value[field] for field in LIVE_FIELDS},
        nonzero_command_count=count,
        reason_codes=tuple(reasons),
    )


def commissioned_live_probe(
    stage_root: Path,
    config: Path,
    schedule: Path,
    robot_state_root: Path,
) -> LiveChecks:
    """Invoke the installed ROS adapter across the Python/ROS interpreter boundary."""

    executable = _live_probe_executable()
    if executable is None:
        return unavailable_live_probe(stage_root, config, schedule, robot_state_root)
    environment = os.environ.copy()
    environment["ROS_LOG_DIR"] = str(robot_state_root)
    python_paths = list(_ament_python_paths())
    inherited_python_path = environment.get("PYTHONPATH")
    if inherited_python_path:
        python_paths.append(inherited_python_path)
    if python_paths:
        environment["PYTHONPATH"] = os.pathsep.join(python_paths)
    try:
        completed = subprocess.run(
            [
                str(executable),
                "--stage-root",
                str(stage_root),
                "--config",
                str(config),
                "--schedule",
                str(schedule),
                "--robot-state-root",
                str(robot_state_root),
            ],
            capture_output=True,
            check=False,
            env=environment,
            text=True,
            timeout=15.0,
        )
        if completed.returncode != 0 or completed.stderr:
            raise RuntimeError("ROS live probe process failed")
        return _parse_live_probe_output(completed.stdout)
    except (OSError, subprocess.SubprocessError, TypeError, ValueError, RuntimeError):
        return _failed_live_probe("LIVE_PROBE_TECHNICAL_FAILURE")


def raw_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _json_object(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_bytes())
    except (OSError, json.JSONDecodeError) as error:
        raise StaticPreflightError(f"cannot read JSON object {path}: {error}") from error
    if not isinstance(value, dict):
        raise StaticPreflightError(f"expected JSON object: {path}")
    return value


def _strict_file(root: Path, path: Path) -> Path:
    if path.is_symlink():
        raise StaticPreflightError(f"symlink input is forbidden: {path}")
    resolved = path.resolve(strict=True)
    if not resolved.is_file() or not resolved.is_relative_to(root):
        raise StaticPreflightError(f"input is not a regular file inside stage: {path}")
    return resolved


def _runtime_index(root: Path, stage: Mapping[str, Any]) -> dict[str, tuple[str, int]]:
    raw_items = stage.get("runtime_paths")
    if not isinstance(raw_items, list):
        raise StaticPreflightError("stage runtime_paths must be an array")
    index: dict[str, tuple[str, int]] = {}
    for item in raw_items:
        if not isinstance(item, dict) or set(item) != {
            "relative_path",
            "raw_sha256",
            "size_bytes",
        }:
            raise StaticPreflightError("malformed stage runtime path item")
        relative = item["relative_path"]
        digest = item["raw_sha256"]
        size = item["size_bytes"]
        if (
            not isinstance(relative, str)
            or relative.startswith("/")
            or ".." in Path(relative).parts
            or not isinstance(digest, str)
            or SHA256.fullmatch(digest) is None
            or not isinstance(size, int)
            or size < 0
            or relative in index
        ):
            raise StaticPreflightError("invalid or duplicate stage runtime path item")
        path = _strict_file(root, root / relative)
        raw = path.read_bytes()
        if len(raw) != size or hashlib.sha256(raw).hexdigest() != digest:
            raise StaticPreflightError(f"stage runtime byte mismatch: {relative}")
        index[relative] = (digest, size)
    if list(index) != sorted(index, key=lambda value: value.encode("utf-8")):
        raise StaticPreflightError("stage runtime paths are not bytewise sorted")
    expected_subset = semantic_sha256(raw_items)
    if stage.get("runtime_subset_sha256") != expected_subset:
        raise StaticPreflightError("stage runtime subset hash mismatch")
    if stage.get("stage_id") != f"P8-STAGE-{expected_subset[:16]}":
        raise StaticPreflightError("stage ID is not derived from its runtime subset")
    return index


def load_integration_stage(
    root: Path,
) -> tuple[Path, dict[str, Any], dict[str, tuple[str, int]]]:
    """Read and fully hash-check the integration-stage manifest/runtime subset."""

    if root.is_symlink():
        raise StaticPreflightError("integration stage root cannot be a symlink")
    resolved = root.resolve(strict=True)
    if not resolved.is_dir():
        raise StaticPreflightError("integration stage root is not a directory")
    manifest_path = _strict_file(resolved, resolved / "integration_stage_manifest.json")
    stage = _json_object(manifest_path)
    if set(stage) != STAGE_FIELDS or stage.get("schema_version") != "p8.integration-stage.v1":
        raise StaticPreflightError("integration stage manifest fields/schema mismatch")
    if stage.get("dataset_role") != "CONFIRM":
        raise StaticPreflightError("integration stage role must be CONFIRM")
    for field in ("source_commit", "remote_commit"):
        if not isinstance(stage.get(field), str) or COMMIT.fullmatch(stage[field]) is None:
            raise StaticPreflightError(f"stage {field} is not a full commit")
    if stage["source_commit"] != stage["remote_commit"]:
        raise StaticPreflightError("stage source and remote commits differ")
    expected = semantic_sha256(stage, exclude_fields=frozenset({"stage_manifest_sha256"}))
    if stage.get("stage_manifest_sha256") != expected:
        raise StaticPreflightError("integration stage self-hash mismatch")
    return resolved, stage, _runtime_index(resolved, stage)


def _materialization(stage: Mapping[str, Any], protocol: str, relative: str, digest: str) -> None:
    items = stage.get("config_materializations")
    if not isinstance(items, list):
        raise StaticPreflightError("config materializations must be an array")
    matches = [
        item
        for item in items
        if isinstance(item, dict)
        and item.get("dataset_role") == "CONFIRM"
        and item.get("protocol") == protocol
    ]
    if len(matches) != 1:
        raise StaticPreflightError(f"missing unique CONFIRM/{protocol} materialization")
    item = matches[0]
    expected_fields = {
        "dataset_role",
        "protocol",
        "template_path",
        "template_raw_sha256",
        "materialized_path",
        "materialized_raw_sha256",
        "schedule_manifest_raw_sha256",
    }
    if (
        set(item) != expected_fields
        or item.get("materialized_path") != relative
        or item.get("materialized_raw_sha256") != digest
        or item.get("schedule_manifest_raw_sha256") != stage.get("confirm_schedule_manifest_sha256")
    ):
        raise StaticPreflightError(f"CONFIRM/{protocol} materialization binding mismatch")


def _validate_config(
    root: Path,
    stage: Mapping[str, Any],
    runtime: Mapping[str, tuple[str, int]],
    config_path: Path,
) -> tuple[P8ExperimentConfig, str]:
    names = {value: key for key, value in CONFIG_BASENAMES.items()}
    protocol = names.get(config_path.name)
    if protocol is None:
        raise StaticPreflightError("config basename is not a canonical Gate B config")
    relative = f"views/CONFIRM/configs/{config_path.name}"
    expected = _strict_file(root, root / relative)
    if _strict_file(root, config_path) != expected or relative not in runtime:
        raise StaticPreflightError("config does not resolve through the CONFIRM stage view")
    digest = raw_sha256(expected)
    if runtime[relative][0] != digest:
        raise StaticPreflightError("config differs from the stage runtime index")
    _materialization(stage, protocol, relative, digest)
    config = load_experiment_config(expected)
    if (
        config.template
        or config.protocol != protocol
        or config.dataset_role != "CONFIRM"
        or config.run_id != stage.get("run_id")
        or config.data.get("source_commit") != stage.get("source_commit")
        or config.data.get("container_digest") != stage.get("container_image_digest")
    ):
        raise StaticPreflightError("materialized config identity differs from integration stage")
    return config, protocol


def _validate_schedule(
    root: Path,
    stage: Mapping[str, Any],
    runtime: Mapping[str, tuple[str, int]],
    config: P8ExperimentConfig,
    schedule_path: Path,
) -> str:
    relative = "views/CONFIRM/schedules/schedule_manifest.json"
    expected = _strict_file(root, root / relative)
    if _strict_file(root, schedule_path) != expected or relative not in runtime:
        raise StaticPreflightError("schedule does not resolve through the CONFIRM stage view")
    digest = raw_sha256(expected)
    manifest = _json_object(expected)
    schedule_ref = config.refs.get("schedule")
    if (
        runtime[relative][0] != digest
        or stage.get("confirm_schedule_manifest_path") != relative
        or stage.get("confirm_schedule_manifest_sha256") != digest
        or manifest.get("schema_version") != "p8.schedule-manifest.v1"
        or manifest.get("dataset_role") != "CONFIRM"
        or manifest.get("run_id") != stage.get("run_id")
        or schedule_ref is None
        or schedule_ref.path != "schedules/schedule_manifest.json"
        or schedule_ref.file_sha256 != digest
    ):
        raise StaticPreflightError("CONFIRM schedule identity/hash binding mismatch")
    return digest


def _reason_codes(live: LiveChecks) -> list[str]:
    reasons = set(live.reason_codes)
    for field in LIVE_FIELDS:
        if not getattr(live, field):
            base = field.removesuffix("_passed").removesuffix("_ready").upper()
            reasons.add(f"{base}_NOT_READY")
    if live.nonzero_command_count:
        reasons.add("NONZERO_COMMAND_OBSERVED")
    return sorted(reasons, key=lambda value: value.encode("utf-8"))


def run_static_preflight(
    *,
    config_path: Path,
    schedule_path: Path,
    release_root: Path,
    output_root: Path,
    robot_state_root: Path,
    dataset_role: str,
    contact_robot: bool,
    live_probe: LiveProbe | None = None,
    now: Callable[[], datetime] | None = None,
) -> tuple[dict[str, Any], int]:
    """Validate one Gate B stage view and optionally take one live zero-only cut."""

    clock = now or (lambda: datetime.now(timezone.utc))
    started = clock().strftime("%Y-%m-%dT%H:%M:%SZ")
    if dataset_role != "CONFIRM" or not contact_robot:
        raise StaticPreflightError(
            "integration-stage preflight requires CONFIRM and --contact-robot"
        )
    output = output_root.resolve(strict=True)
    state = robot_state_root.resolve(strict=True)
    if not output.is_dir() or not robot_state_root.is_absolute() or not state.is_dir():
        raise StaticPreflightError(
            "output and absolute durable robot-state roots must be directories"
        )
    root, stage, runtime = load_integration_stage(release_root)
    config, protocol = _validate_config(root, stage, runtime, config_path)
    schedule_digest = _validate_schedule(root, stage, runtime, config, schedule_path)
    probe = commissioned_live_probe if live_probe is None else live_probe
    live = probe(root, config.source_path, schedule_path.resolve(strict=True), state)
    live_values = {field: getattr(live, field) for field in LIVE_FIELDS}
    reasons = _reason_codes(live)
    ready = live.nonzero_command_count == 0 and all(live_values.values()) and not reasons
    if ready:
        exit_code = 0
    elif "SAFETY_ABORT_LATCHED" in reasons:
        exit_code = 4
    elif {
        "LIVE_PROBE_NOT_COMMISSIONED",
        "LIVE_PROBE_TECHNICAL_FAILURE",
    }.intersection(reasons):
        exit_code = 5
    else:
        exit_code = 3
    manifest_path = root / "integration_stage_manifest.json"
    report: dict[str, Any] = {
        "schema_version": "p8.static-preflight-report.v1",
        "operation": "PREFLIGHT",
        "mode": "STATIC_NO_MOTION",
        "protocol": protocol,
        "dataset_role": "CONFIRM",
        "robot_id": stage["robot_id"],
        "run_id": stage["run_id"],
        "release_kind": "INTEGRATION_STAGE",
        "root_manifest_path": "integration_stage_manifest.json",
        "root_manifest_sha256": raw_sha256(manifest_path),
        "source_commit": stage["source_commit"],
        "config_path": f"configs/{CONFIG_BASENAMES[protocol]}",
        "config_sha256": config.raw_sha256,
        "schedule_manifest_path": "schedules/schedule_manifest.json",
        "schedule_manifest_sha256": schedule_digest,
        "contact_robot": True,
        "nonzero_command_count": live.nonzero_command_count,
        "release_verified": True,
        "config_verified": True,
        "schedule_verified": True,
        **live_values,
        "ready": ready,
        "started_utc": started,
        "finished_utc": clock().strftime("%Y-%m-%dT%H:%M:%SZ"),
        "exit_code": exit_code,
        "reason_codes": reasons,
        "report_sha256": "",
    }
    report["report_sha256"] = semantic_sha256(report, exclude_fields=frozenset({"report_sha256"}))
    return report, exit_code
