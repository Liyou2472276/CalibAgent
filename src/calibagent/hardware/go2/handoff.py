"""Deterministic P8 attempt selection, handoff checks, and analysis primitives."""

from __future__ import annotations

import hashlib
import math
import os
import tempfile
from collections import defaultdict
from collections.abc import Callable, Mapping, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Literal

from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.contracts import ScientificUnitResult
from calibagent.hardware.go2.nav_runner import NavPlanSummary, build_nav_plan
from calibagent.hardware.go2.schedule import ScheduleRow
from calibagent.hardware.go2.shift_runner import ShiftPlanSummary, build_shift_plan


class HandoffIntegrityError(RuntimeError):
    pass


@dataclass(frozen=True)
class AttemptSelection:
    scientific_unit_id: str
    attempt_uid: str
    attempt_index: int
    protocol_complete: bool
    retry_permitted: bool
    scientific_outcome: str
    selected_for_export: bool
    exclusion_reason: str | None


def select_attempts(
    committed_results: Sequence[ScientificUnitResult],
) -> tuple[AttemptSelection, ...]:
    """Select the first protocol-complete committed attempt without outcome peeking."""

    groups: dict[str, list[ScientificUnitResult]] = defaultdict(list)
    seen_attempt_uids: set[str] = set()
    for result in committed_results:
        identity = result.identity
        if identity.attempt_uid in seen_attempt_uids:
            raise HandoffIntegrityError("attempt UID occurs in multiple scientific commits")
        seen_attempt_uids.add(identity.attempt_uid)
        groups[identity.scientific_unit_id].append(result)
    rows: list[AttemptSelection] = []
    for unit_id in sorted(groups):
        attempts = groups[unit_id]
        indices = [result.identity.attempt_index for result in attempts]
        if indices != list(range(1, len(attempts) + 1)):
            raise HandoffIntegrityError("scientific attempt indices are not consecutive commit order")
        selected_index: int | None = None
        previous: ScientificUnitResult | None = None
        for position, result in enumerate(attempts):
            identity = result.identity
            if position == 0:
                if (
                    identity.attempt_role != "PRIMARY"
                    or identity.retry_of_attempt_uid is not None
                ):
                    raise HandoffIntegrityError("first scientific attempt is not a PRIMARY root")
            else:
                if (
                    previous is None
                    or not previous.retry_permitted
                    or previous.protocol_complete
                    or identity.attempt_role != "RERUN_TECH"
                    or identity.retry_of_attempt_uid != previous.identity.attempt_uid
                ):
                    raise HandoffIntegrityError("technical retry lineage or eligibility is invalid")
            if result.protocol_complete:
                if selected_index is not None:
                    raise HandoffIntegrityError("multiple protocol-complete attempts exist for one unit")
                selected_index = position
            elif result.selected_for_export:
                raise HandoffIntegrityError("non-complete source result claims selected_for_export")
            previous = result
        if selected_index is not None and selected_index != len(attempts) - 1:
            raise HandoffIntegrityError("an attempt was committed after protocol completion")
        for position, result in enumerate(attempts):
            selected = position == selected_index
            if selected and not result.selected_for_export:
                raise HandoffIntegrityError("authoritative result selection flag differs from recomputation")
            if not selected and result.selected_for_export:
                raise HandoffIntegrityError("authoritative result selected a non-winning attempt")
            reason = None if selected else (
                "SUPERSEDED_TECHNICAL_ATTEMPT"
                if selected_index is not None
                else "NO_PROTOCOL_COMPLETE_ATTEMPT"
            )
            rows.append(
                AttemptSelection(
                    unit_id,
                    result.identity.attempt_uid,
                    result.identity.attempt_index,
                    result.protocol_complete,
                    result.retry_permitted,
                    result.scientific_outcome,
                    selected,
                    reason,
                )
            )
    return tuple(rows)


def attempt_selection_sha256(rows: Sequence[AttemptSelection]) -> str:
    ordered = sorted(rows, key=lambda row: (row.scientific_unit_id, row.attempt_index))
    return semantic_sha256(tuple(ordered))


def write_deterministic_jsonl(
    path: Path,
    rows: Sequence[Mapping[str, object]],
    *,
    sort_key: Callable[[Mapping[str, object]], tuple[object, ...]],
) -> str:
    """Write semantic rows deterministically; timestamps belong in separate build metadata."""

    ordered = sorted(rows, key=sort_key)
    raw = b"".join(canonical_json(row) + b"\n" for row in ordered)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_symlink() or path.parent.is_symlink():
        raise ValueError("deterministic export path cannot be a symlink")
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
    return hashlib.sha256(raw).hexdigest()


@dataclass(frozen=True)
class HandoffCardinality:
    nav: NavPlanSummary
    shift: ShiftPlanSummary
    activated_conditional_sentinel_sets: int
    actual_restore_sentinel_units: int
    actual_restore_sentinel_attempts: int


def validate_handoff_cardinality(
    nav_rows: Sequence[ScheduleRow],
    shift_rows: Sequence[ScheduleRow],
    *,
    activated_conditional_sentinel_sets: int,
    actual_restore_sentinel_units: int,
    actual_restore_sentinel_attempts: int,
) -> HandoffCardinality:
    if activated_conditional_sentinel_sets < 0:
        raise HandoffIntegrityError("conditional sentinel activation count cannot be negative")
    nav = build_nav_plan(nav_rows)
    shift = build_shift_plan(shift_rows)
    expected_units = (
        shift.initial_planned_restore_sentinel_units
        + 2 * activated_conditional_sentinel_sets
    )
    if actual_restore_sentinel_units != expected_units:
        raise HandoffIntegrityError("actual sentinel units violate initial plus conditional count")
    if actual_restore_sentinel_attempts < actual_restore_sentinel_units:
        raise HandoffIntegrityError("actual sentinel attempts are below scientific unit count")
    if nav.dataset_role != shift.dataset_role:
        raise HandoffIntegrityError("NAV and SHIFT handoff roles cannot be mixed")
    return HandoffCardinality(
        nav,
        shift,
        activated_conditional_sentinel_sets,
        actual_restore_sentinel_units,
        actual_restore_sentinel_attempts,
    )


def require_planned_outcomes(
    schedule_rows: Sequence[ScheduleRow],
    selections: Sequence[AttemptSelection],
    *,
    activated_conditional_unit_ids: Sequence[str] = (),
) -> None:
    planned = {
        unit_id for row in schedule_rows for unit_id in row.planned_unit_ids
    } | set(activated_conditional_unit_ids)
    completed = {
        row.scientific_unit_id
        for row in selections
        if row.selected_for_export and row.protocol_complete
    }
    if completed != planned:
        missing = sorted(planned - completed)
        extra = sorted(completed - planned)
        raise HandoffIntegrityError(
            f"planned/committed scientific unit mismatch: missing={missing}, extra={extra}"
        )


@dataclass(frozen=True)
class MonitorOutcome:
    scheduled_monitor_index: int
    observation_available: bool
    observation_valid: bool | None
    alarm: bool

    def __post_init__(self) -> None:
        if not 1 <= self.scheduled_monitor_index <= 9:
            raise ValueError("SHIFT monitor index must be from 1 through 9")
        if not self.observation_available and self.observation_valid is not None:
            raise ValueError("unavailable monitor cannot claim validity")
        if self.alarm and not (self.observation_available and self.observation_valid):
            raise ValueError("SHIFT alarm requires an available valid observation")


@dataclass(frozen=True)
class DetectionEndpoint:
    detected: bool
    detection_delay_trials: int
    false_alarm: bool
    branch: Literal[
        "PRE_ALARM",
        "INVALID_PRE_EVIDENCE",
        "INVALID_POST_PREFIX",
        "MISS",
        "DETECTED",
    ]


def derive_shift_detection(outcomes: Sequence[MonitorOutcome]) -> DetectionEndpoint:
    if tuple(row.scheduled_monitor_index for row in outcomes) != tuple(range(1, 10)):
        raise HandoffIntegrityError("SHIFT detection requires all nine scheduled monitor slots")
    pre = outcomes[:4]
    post = outcomes[4:]
    if any(row.alarm for row in pre):
        return DetectionEndpoint(False, 6, True, "PRE_ALARM")
    if any(not row.observation_available or not row.observation_valid for row in pre):
        return DetectionEndpoint(False, 6, False, "INVALID_PRE_EVIDENCE")
    for row in post:
        if not row.observation_available or not row.observation_valid:
            return DetectionEndpoint(False, 6, False, "INVALID_POST_PREFIX")
        if row.alarm:
            return DetectionEndpoint(
                True,
                row.scheduled_monitor_index - 4,
                False,
                "DETECTED",
            )
    return DetectionEndpoint(False, 6, False, "MISS")


@dataclass(frozen=True)
class PairedMetric:
    block_id: str
    method_id: str
    value: float


def paired_method_differences(
    rows: Sequence[PairedMetric],
    *,
    left_method_id: str,
    right_method_id: str,
) -> tuple[tuple[str, float], ...]:
    by_block: dict[str, dict[str, float]] = defaultdict(dict)
    for row in rows:
        if not math.isfinite(row.value) or row.method_id in by_block[row.block_id]:
            raise HandoffIntegrityError("paired metric is non-finite or duplicated")
        by_block[row.block_id][row.method_id] = row.value
    differences: list[tuple[str, float]] = []
    for block_id in sorted(by_block):
        methods = by_block[block_id]
        if set(methods) != {left_method_id, right_method_id}:
            raise HandoffIntegrityError("paired block is missing or has an extra method")
        differences.append((block_id, methods[left_method_id] - methods[right_method_id]))
    return tuple(differences)


def selection_rows(rows: Sequence[AttemptSelection]) -> tuple[dict[str, object], ...]:
    return tuple(asdict(row) for row in rows)
