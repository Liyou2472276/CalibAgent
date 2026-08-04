"""Pure P8 watchdog state machine and hash-chained durable state store."""

from __future__ import annotations

import json
import os
import re
import tempfile
from dataclasses import asdict, dataclass, replace
from enum import Enum
from pathlib import Path
from typing import ClassVar, Literal

from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256

ZERO_SHA256 = "0" * 64
SHA256_PATTERN = re.compile(r"^[0-9a-f]{64}$")

WATCHDOG_FAULT_CODES = (
    "RUNNER_HEARTBEAT_STALE",
    "COMMAND_LEASE_EXPIRED",
    "COMMAND_SEQUENCE_INVALID",
    "REFERENCE_STALE",
    "REFERENCE_INVALID",
    "STATE_STALE",
    "STATE_NONFINITE",
    "IMU_OR_HEIGHT_STALE",
    "BMS_STALE",
    "LOW_BATTERY",
    "MOTOR_FAULT",
    "MOTOR_TEMPERATURE_LIMIT",
    "CONTROL_MODE_MISMATCH",
    "GAIT_MISMATCH",
    "ACK_STALE",
    "NETWORK_FAULT",
    "PHYSICAL_ESTOP",
    "ROLL_LIMIT",
    "PITCH_LIMIT",
    "BASE_HEIGHT_LIMIT",
    "WORKSPACE_LIMIT",
    "WIRE_COMMAND_OUT_OF_ENVELOPE",
    "MULTIPLE_VENDOR_COMMAND_PUBLISHERS",
    "RECORDER_NOT_READY",
)
SAFETY_FAULT_CODES = frozenset(
    {
        "LOW_BATTERY",
        "MOTOR_FAULT",
        "MOTOR_TEMPERATURE_LIMIT",
        "PHYSICAL_ESTOP",
        "ROLL_LIMIT",
        "PITCH_LIMIT",
        "BASE_HEIGHT_LIMIT",
        "WORKSPACE_LIMIT",
        "WIRE_COMMAND_OUT_OF_ENVELOPE",
    }
)


class WatchdogState(str, Enum):
    BOOT = "BOOT"
    RESTORE_PERSISTED_STATE = "RESTORE_PERSISTED_STATE"
    DISARMED = "DISARMED"
    PREFLIGHT = "PREFLIGHT"
    READY = "READY"
    ARMED_IDLE = "ARMED_IDLE"
    EXECUTING = "EXECUTING"
    ZERO_CONFIRM = "ZERO_CONFIRM"
    COMPLETE = "COMPLETE"
    TECH_ABORT_DISARMED = "TECH_ABORT_DISARMED"
    SAFETY_ABORT_LATCHED = "SAFETY_ABORT_LATCHED"
    PERSISTENCE_CORRUPT = "PERSISTENCE_CORRUPT"


@dataclass(frozen=True)
class WatchdogStateRecord:
    schema_version: str
    robot_id: str
    state_sequence: int
    previous_state_sha256: str | None
    state_sha256: str
    state: str
    latch_reason: str | None
    latch_serious: bool
    active_scope_authorization_sha256: str | None
    active_authorization_sha256: str | None
    active_preflight_receipt_sha256: str | None
    active_prepared_attempt_sha256: str | None
    active_lease_id: str | None
    active_attempt_uid: str | None
    lease_deadline_ns: int | None
    boot_id: str
    last_command_sequence: int | None
    transform_id: str
    transform_sha256: str
    quota_state_sha256: str
    operator_gate_receipt_tail_sha256: str
    last_consumed_reset_authorization_sha256: str | None
    last_reset_target_state_sha256: str | None
    last_transition: str
    transition_monotonic_ns: int
    persisted_utc: str

    REQUIRED_KEYS: ClassVar[frozenset[str]] = frozenset(
        {
            "schema_version",
            "robot_id",
            "state_sequence",
            "previous_state_sha256",
            "state_sha256",
            "state",
            "latch_reason",
            "latch_serious",
            "active_scope_authorization_sha256",
            "active_authorization_sha256",
            "active_preflight_receipt_sha256",
            "active_prepared_attempt_sha256",
            "active_lease_id",
            "active_attempt_uid",
            "lease_deadline_ns",
            "boot_id",
            "last_command_sequence",
            "transform_id",
            "transform_sha256",
            "quota_state_sha256",
            "operator_gate_receipt_tail_sha256",
            "last_consumed_reset_authorization_sha256",
            "last_reset_target_state_sha256",
            "last_transition",
            "transition_monotonic_ns",
            "persisted_utc",
        }
    )

    def verify(self) -> None:
        if self.schema_version != "p8.watchdog-state.v1":
            raise ValueError("watchdog state schema version mismatch")
        if not self.robot_id or not self.boot_id or not self.transform_id:
            raise ValueError("watchdog identity fields cannot be empty")
        if self.state not in {item.value for item in WatchdogState}:
            raise ValueError("unknown watchdog state")
        hashes = (
            self.transform_sha256,
            self.quota_state_sha256,
            self.operator_gate_receipt_tail_sha256,
        )
        if not all(SHA256_PATTERN.fullmatch(item) for item in hashes):
            raise ValueError("watchdog required heads must be full SHA-256 values")
        optional_hashes = (
            self.previous_state_sha256,
            self.active_scope_authorization_sha256,
            self.active_authorization_sha256,
            self.active_preflight_receipt_sha256,
            self.active_prepared_attempt_sha256,
            self.last_consumed_reset_authorization_sha256,
            self.last_reset_target_state_sha256,
        )
        if any(item is not None and not SHA256_PATTERN.fullmatch(item) for item in optional_hashes):
            raise ValueError("watchdog optional hash is malformed")
        expected = semantic_sha256(self, exclude_fields=frozenset({"state_sha256"}))
        if self.state_sha256 != expected:
            raise ValueError("watchdog state detached hash mismatch")
        if self.state_sequence == 0 and self.previous_state_sha256 is not None:
            raise ValueError("watchdog genesis cannot have a previous state")
        if self.state_sequence > 0 and self.previous_state_sha256 is None:
            raise ValueError("non-genesis watchdog state requires a previous hash")


def _hashed_record(**values: object) -> WatchdogStateRecord:
    candidate = WatchdogStateRecord(state_sha256=ZERO_SHA256, **values)  # type: ignore[arg-type]
    return replace(
        candidate,
        state_sha256=semantic_sha256(candidate, exclude_fields=frozenset({"state_sha256"})),
    )


@dataclass(frozen=True)
class ArmBinding:
    scope_authorization_sha256: str
    authorization_sha256: str
    preflight_receipt_sha256: str
    prepared_attempt_sha256: str
    lease_id: str
    attempt_uid: str
    lease_deadline_ns: int

    def verify(self, now_ns: int) -> None:
        hash_fields = (
            self.scope_authorization_sha256,
            self.authorization_sha256,
            self.preflight_receipt_sha256,
            self.prepared_attempt_sha256,
        )
        if not all(SHA256_PATTERN.fullmatch(value) for value in hash_fields):
            raise ValueError("arm binding hashes must be full lower-case SHA-256")
        if not self.lease_id or not self.attempt_uid or self.lease_deadline_ns <= now_ns:
            raise ValueError("arm binding lease identity is empty or expired")


class WatchdogStateMachine:
    """Deterministic watchdog transition owner independent of ROS and disk."""

    def __init__(
        self,
        *,
        robot_id: str,
        boot_id: str,
        transform_id: str,
        transform_sha256: str,
        quota_state_sha256: str = ZERO_SHA256,
        operator_gate_receipt_tail_sha256: str = ZERO_SHA256,
    ) -> None:
        if not robot_id or not boot_id:
            raise ValueError("robot_id and boot_id cannot be empty")
        if not SHA256_PATTERN.fullmatch(transform_sha256):
            raise ValueError("transform SHA-256 is malformed")
        self._base = {
            "schema_version": "p8.watchdog-state.v1",
            "robot_id": robot_id,
            "boot_id": boot_id,
            "transform_id": transform_id,
            "transform_sha256": transform_sha256,
            "quota_state_sha256": quota_state_sha256,
            "operator_gate_receipt_tail_sha256": operator_gate_receipt_tail_sha256,
        }
        self.current: WatchdogStateRecord | None = None
        self.zero_requests: list[str] = []

    @property
    def state(self) -> WatchdogState:
        return WatchdogState.BOOT if self.current is None else WatchdogState(self.current.state)

    def _transition(
        self,
        state: WatchdogState,
        transition: str,
        *,
        now_ns: int,
        persisted_utc: str,
        latch_reason: str | None = None,
        latch_serious: bool = False,
        binding: ArmBinding | None = None,
        last_consumed_reset_authorization_sha256: str | None = None,
        last_reset_target_state_sha256: str | None = None,
    ) -> WatchdogStateRecord:
        previous = self.current
        record = _hashed_record(
            **self._base,
            state_sequence=0 if previous is None else previous.state_sequence + 1,
            previous_state_sha256=None if previous is None else previous.state_sha256,
            state=state.value,
            latch_reason=latch_reason,
            latch_serious=latch_serious,
            active_scope_authorization_sha256=(
                binding.scope_authorization_sha256 if binding is not None else None
            ),
            active_authorization_sha256=(
                binding.authorization_sha256 if binding is not None else None
            ),
            active_preflight_receipt_sha256=(
                binding.preflight_receipt_sha256 if binding is not None else None
            ),
            active_prepared_attempt_sha256=(
                binding.prepared_attempt_sha256 if binding is not None else None
            ),
            active_lease_id=binding.lease_id if binding is not None else None,
            active_attempt_uid=binding.attempt_uid if binding is not None else None,
            lease_deadline_ns=binding.lease_deadline_ns if binding is not None else None,
            last_command_sequence=(
                previous.last_command_sequence if previous is not None else None
            ),
            last_consumed_reset_authorization_sha256=(
                last_consumed_reset_authorization_sha256
                if last_consumed_reset_authorization_sha256 is not None
                else (
                    previous.last_consumed_reset_authorization_sha256
                    if previous is not None
                    else None
                )
            ),
            last_reset_target_state_sha256=(
                last_reset_target_state_sha256
                if last_reset_target_state_sha256 is not None
                else (previous.last_reset_target_state_sha256 if previous is not None else None)
            ),
            last_transition=transition,
            transition_monotonic_ns=now_ns,
            persisted_utc=persisted_utc,
        )
        record.verify()
        self.current = record
        return record

    def self_test(
        self,
        *,
        now_ns: int,
        persisted_utc: str,
        prior: WatchdogStateRecord | None = None,
        robot_has_prior_evidence: bool = False,
    ) -> WatchdogStateRecord:
        if self.current is not None:
            raise RuntimeError("watchdog self-test may run only once per boot")
        if prior is None:
            if robot_has_prior_evidence:
                self.zero_requests.append("PERSISTENCE_CORRUPT")
                return self._transition(
                    WatchdogState.PERSISTENCE_CORRUPT,
                    "self_test_missing_prior_state",
                    now_ns=now_ns,
                    persisted_utc=persisted_utc,
                    latch_reason="PERSISTENCE_CORRUPT",
                )
            return self._transition(
                WatchdogState.DISARMED,
                "self_test_fresh_commissioning",
                now_ns=now_ns,
                persisted_utc=persisted_utc,
            )
        prior.verify()
        if prior.robot_id != self._base["robot_id"]:
            self.zero_requests.append("PERSISTENCE_CORRUPT")
            return self._transition(
                WatchdogState.PERSISTENCE_CORRUPT,
                "restore_robot_mismatch",
                now_ns=now_ns,
                persisted_utc=persisted_utc,
                latch_reason="PERSISTENCE_CORRUPT",
            )
        self.current = prior
        prior_state = WatchdogState(prior.state)
        if prior_state == WatchdogState.SAFETY_ABORT_LATCHED:
            restored = WatchdogState.SAFETY_ABORT_LATCHED
            reason = prior.latch_reason
            serious = prior.latch_serious
        elif prior_state in {WatchdogState.DISARMED, WatchdogState.TECH_ABORT_DISARMED}:
            restored = prior_state
            reason = prior.latch_reason
            serious = False
        elif prior_state == WatchdogState.PERSISTENCE_CORRUPT:
            restored = WatchdogState.PERSISTENCE_CORRUPT
            reason = "PERSISTENCE_CORRUPT"
            serious = False
        else:
            restored = WatchdogState.TECH_ABORT_DISARMED
            reason = "PROCESS_RESTART_DURING_ACTIVE_STATE"
            serious = False
            self.zero_requests.append(reason)
        return self._transition(
            restored,
            "restore_persisted_state",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
            latch_reason=reason,
            latch_serious=serious,
        )

    def preflight_start(self, *, now_ns: int, persisted_utc: str) -> WatchdogStateRecord:
        if self.state != WatchdogState.DISARMED:
            raise RuntimeError("preflight requires DISARMED")
        return self._transition(
            WatchdogState.PREFLIGHT,
            "preflight_start",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
        )

    def preflight_pass(self, *, now_ns: int, persisted_utc: str) -> WatchdogStateRecord:
        if self.state != WatchdogState.PREFLIGHT:
            raise RuntimeError("preflight pass requires PREFLIGHT")
        return self._transition(
            WatchdogState.READY,
            "preflight_pass",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
        )

    def arm(
        self, binding: ArmBinding, *, now_ns: int, persisted_utc: str
    ) -> WatchdogStateRecord:
        if self.state != WatchdogState.READY:
            raise RuntimeError("arm requires READY")
        binding.verify(now_ns)
        return self._transition(
            WatchdogState.ARMED_IDLE,
            "arm",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
            binding=binding,
        )

    def begin_execution(
        self, attempt_uid: str, lease_id: str, *, now_ns: int, persisted_utc: str
    ) -> WatchdogStateRecord:
        current = self.current
        if current is None or self.state != WatchdogState.ARMED_IDLE:
            raise RuntimeError("begin execution requires ARMED_IDLE")
        if (attempt_uid, lease_id) != (current.active_attempt_uid, current.active_lease_id):
            raise RuntimeError("attempt or lease differs from the armed binding")
        binding = ArmBinding(
            current.active_scope_authorization_sha256 or "",
            current.active_authorization_sha256 or "",
            current.active_preflight_receipt_sha256 or "",
            current.active_prepared_attempt_sha256 or "",
            lease_id,
            attempt_uid,
            current.lease_deadline_ns or 0,
        )
        return self._transition(
            WatchdogState.EXECUTING,
            "begin_execution",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
            binding=binding,
        )

    def complete_execution(
        self, *, now_ns: int, persisted_utc: str
    ) -> tuple[WatchdogStateRecord, WatchdogStateRecord, WatchdogStateRecord]:
        if self.state != WatchdogState.EXECUTING:
            raise RuntimeError("complete execution requires EXECUTING")
        self.zero_requests.append("COMPLETE_EXECUTION")
        zero = self._transition(
            WatchdogState.ZERO_CONFIRM,
            "complete_execution_zero",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
        )
        complete = self._transition(
            WatchdogState.COMPLETE,
            "stationary_confirmed",
            now_ns=now_ns + 1,
            persisted_utc=persisted_utc,
        )
        disarmed = self._transition(
            WatchdogState.DISARMED,
            "finalize_complete",
            now_ns=now_ns + 2,
            persisted_utc=persisted_utc,
        )
        return zero, complete, disarmed

    def abort(
        self,
        reason: str,
        *,
        serious: bool,
        kind: Literal["safety", "technical"],
        now_ns: int,
        persisted_utc: str,
    ) -> tuple[WatchdogStateRecord, WatchdogStateRecord]:
        if self.state in {
            WatchdogState.BOOT,
            WatchdogState.PERSISTENCE_CORRUPT,
            WatchdogState.SAFETY_ABORT_LATCHED,
        }:
            raise RuntimeError("current watchdog state cannot enter an ordinary abort")
        if kind == "safety" and reason not in SAFETY_FAULT_CODES and reason not in {
            "ALGORITHM_SAFETY_ABORT",
            "COLLISION",
            "FINAL_ZERO_NOT_CONFIRMED",
        }:
            raise ValueError("reason is not in the frozen safety vocabulary")
        if kind == "technical" and serious:
            raise ValueError("technical abort cannot be marked serious")
        self.zero_requests.append(reason)
        zero = self._transition(
            WatchdogState.ZERO_CONFIRM,
            f"{kind}_abort_zero",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
            latch_reason=reason,
            latch_serious=serious,
        )
        terminal = self._transition(
            WatchdogState.SAFETY_ABORT_LATCHED
            if kind == "safety"
            else WatchdogState.TECH_ABORT_DISARMED,
            f"{kind}_abort_stationary",
            now_ns=now_ns + 1,
            persisted_utc=persisted_utc,
            latch_reason=reason,
            latch_serious=serious,
        )
        return zero, terminal

    def disarm(self, *, now_ns: int, persisted_utc: str) -> WatchdogStateRecord:
        if self.state not in {WatchdogState.READY, WatchdogState.ARMED_IDLE}:
            raise RuntimeError("ordinary disarm requires READY or ARMED_IDLE")
        self.zero_requests.append("DISARM")
        self._transition(
            WatchdogState.ZERO_CONFIRM,
            "disarm_zero",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
        )
        return self._transition(
            WatchdogState.DISARMED,
            "disarm_stationary",
            now_ns=now_ns + 1,
            persisted_utc=persisted_utc,
        )

    def reset_abort(
        self,
        *,
        authorization_sha256: str,
        target_state_sha256: str,
        robot_stationary: bool,
        safety_reset: bool,
        now_ns: int,
        persisted_utc: str,
    ) -> WatchdogStateRecord:
        expected = (
            WatchdogState.SAFETY_ABORT_LATCHED
            if safety_reset
            else WatchdogState.TECH_ABORT_DISARMED
        )
        current = self.current
        if current is None or self.state != expected:
            raise RuntimeError("reset authorization targets the wrong watchdog state")
        if not robot_stationary:
            raise RuntimeError("reset requires independent stationary confirmation")
        if current.state_sha256 != target_state_sha256:
            raise RuntimeError("reset challenge is stale")
        if not SHA256_PATTERN.fullmatch(authorization_sha256):
            raise ValueError("reset authorization SHA-256 is malformed")
        return self._transition(
            WatchdogState.DISARMED,
            "reset_abort_latch" if safety_reset else "acknowledge_technical_abort",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
            last_consumed_reset_authorization_sha256=authorization_sha256,
            last_reset_target_state_sha256=target_state_sha256,
        )

    def persistence_failure(
        self, *, now_ns: int, persisted_utc: str
    ) -> WatchdogStateRecord:
        self.zero_requests.append("PERSISTENCE_CORRUPT")
        return self._transition(
            WatchdogState.PERSISTENCE_CORRUPT,
            "state_persistence_failure",
            now_ns=now_ns,
            persisted_utc=persisted_utc,
            latch_reason="PERSISTENCE_CORRUPT",
        )


class WatchdogStateStore:
    """Write-once content-addressed state chain with reconstruction checks."""

    FILE_PATTERN = re.compile(r"^supervisor_state_s(\d{20})_([0-9a-f]{64})\.json$")

    def __init__(self, root: Path, robot_id: str) -> None:
        if not robot_id or "/" in robot_id or robot_id in {".", ".."}:
            raise ValueError("robot_id is not a safe path component")
        self.directory = root / robot_id
        self.directory.mkdir(parents=True, exist_ok=True)
        if self.directory.is_symlink():
            raise ValueError("watchdog state directory cannot be a symlink")

    def append(self, record: WatchdogStateRecord) -> Path:
        record.verify()
        if record.robot_id != self.directory.name:
            raise ValueError("watchdog record robot_id differs from store")
        path = self.directory / (
            f"supervisor_state_s{record.state_sequence:020d}_{record.state_sha256}.json"
        )
        raw = canonical_json(asdict(record))
        if path.exists():
            if path.read_bytes() != raw:
                raise RuntimeError("content-addressed watchdog state collision")
            return path
        chain = self.reconstruct()
        if record.state_sequence != len(chain):
            raise RuntimeError("watchdog append sequence is not the next durable sequence")
        expected_previous = None if not chain else chain[-1].state_sha256
        if record.previous_state_sha256 != expected_previous:
            raise RuntimeError("watchdog append does not extend the durable chain head")
        descriptor, temporary_name = tempfile.mkstemp(prefix=".supervisor.", dir=self.directory)
        temporary = Path(temporary_name)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(raw)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, path)
            directory_fd = os.open(self.directory, os.O_RDONLY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
        finally:
            if temporary.exists():
                temporary.unlink()
        return path

    def reconstruct(self) -> tuple[WatchdogStateRecord, ...]:
        indexed: dict[int, tuple[Path, str]] = {}
        for path in self.directory.iterdir():
            if path.is_symlink():
                raise RuntimeError("watchdog state store contains a symlink")
            match = self.FILE_PATTERN.fullmatch(path.name)
            if match is None:
                if path.name.startswith(".") or path.name == "supervisor_state_current.json":
                    continue
                raise RuntimeError(f"unexpected watchdog state entry: {path.name}")
            sequence = int(match.group(1))
            if sequence in indexed:
                raise RuntimeError("two watchdog records claim the same sequence")
            indexed[sequence] = (path, match.group(2))
        if not indexed:
            return ()
        if sorted(indexed) != list(range(max(indexed) + 1)):
            raise RuntimeError("watchdog state sequence has a gap or rollback")
        records: list[WatchdogStateRecord] = []
        for sequence in range(max(indexed) + 1):
            path, filename_hash = indexed[sequence]
            try:
                data = json.loads(path.read_bytes())
            except (OSError, json.JSONDecodeError) as error:
                raise RuntimeError("watchdog state JSON is unreadable") from error
            if not isinstance(data, dict) or set(data) != WatchdogStateRecord.REQUIRED_KEYS:
                raise RuntimeError("watchdog state keys differ from the strict schema")
            record = WatchdogStateRecord(**data)
            record.verify()
            if record.robot_id != self.directory.name or record.state_sha256 != filename_hash:
                raise RuntimeError("watchdog filename, robot, or record hash mismatch")
            expected_previous = None if not records else records[-1].state_sha256
            if record.previous_state_sha256 != expected_previous:
                raise RuntimeError("watchdog state hash chain is broken")
            if canonical_json(data) != path.read_bytes():
                raise RuntimeError("watchdog state file is not canonical JSON")
            records.append(record)
        return tuple(records)


def classify_watchdog_fault(code: str) -> Literal["safety", "technical"]:
    if code not in WATCHDOG_FAULT_CODES:
        raise ValueError("unknown watchdog fault code")
    return "safety" if code in SAFETY_FAULT_CODES else "technical"
