"""Durable canonical hash-chain journal for P8 run evidence."""

from __future__ import annotations

import fcntl
import hashlib
import json
import os
import re
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, BinaryIO, Literal

from calibagent.hardware.go2.canonical import canonical_json
from calibagent.hardware.go2.contracts import (
    AttemptIdentity,
    ChangeoverEvent,
    ExperimentEvent,
    JournalCommitRef,
    JSONValue,
    RunLevelEvent,
)

SHA256_PATTERN = re.compile(r"^[0-9a-f]{64}$")
COMMIT_PATTERN = re.compile(r"^[0-9a-f]{40}$")
ZERO_SHA256 = "0" * 64
IdentityKind = Literal["run", "attempt", "changeover"]
JournalInputEvent = ExperimentEvent | ChangeoverEvent | RunLevelEvent


class JournalIntegrityError(RuntimeError):
    """The journal cannot be trusted or safely resumed."""


@dataclass(frozen=True)
class DurableJournalEvent:
    schema_version: str
    event_id: str
    event_sequence: int
    boot_id: str
    run_id: str
    identity_kind: IdentityKind
    attempt_uid: str | None
    changeover_uid: str | None
    source_timestamp_ns: int | None
    receive_timestamp_ns: int
    monotonic_ns: int
    event_type: str
    source_commit: str
    config_sha256: str
    schedule_sha256: str
    payload: Mapping[str, JSONValue]
    previous_event_sha256: str
    event_sha256: str


def _unique_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise JournalIntegrityError(f"journal JSON contains duplicate key {key!r}")
        result[key] = value
    return result


def _parse_canonical_line(line: bytes) -> dict[str, Any]:
    try:
        decoded = line.decode("utf-8")
        value = json.loads(decoded, object_pairs_hook=_unique_object)
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise JournalIntegrityError("journal contains malformed UTF-8 JSON") from error
    if not isinstance(value, dict) or canonical_json(value) != line:
        raise JournalIntegrityError("journal line is not canonical JSON")
    return value


def _validate_event_record(
    value: Mapping[str, Any],
    *,
    expected_sequence: int,
    expected_previous_sha256: str,
    seen_ids: set[str],
) -> DurableJournalEvent:
    expected_keys = {
        "schema_version",
        "event_id",
        "event_sequence",
        "boot_id",
        "run_id",
        "identity_kind",
        "attempt_uid",
        "changeover_uid",
        "source_timestamp_ns",
        "receive_timestamp_ns",
        "monotonic_ns",
        "event_type",
        "source_commit",
        "config_sha256",
        "schedule_sha256",
        "payload",
        "previous_event_sha256",
        "event_sha256",
    }
    if set(value) != expected_keys:
        raise JournalIntegrityError("journal event fields differ from the frozen schema")
    if value["schema_version"] != "p8.event-journal.v1":
        raise JournalIntegrityError("journal event schema version is unsupported")
    if value["event_sequence"] != expected_sequence:
        raise JournalIntegrityError("journal event sequence has a gap or duplicate")
    if value["previous_event_sha256"] != expected_previous_sha256:
        raise JournalIntegrityError("journal previous-event hash chain is broken")
    event_id = value["event_id"]
    if not isinstance(event_id, str) or not event_id or event_id in seen_ids:
        raise JournalIntegrityError("journal event ID is empty or duplicated")
    seen_ids.add(event_id)
    identity_kind = value["identity_kind"]
    attempt_uid = value["attempt_uid"]
    changeover_uid = value["changeover_uid"]
    if (
        identity_kind == "attempt"
        and (not isinstance(attempt_uid, str) or not attempt_uid or changeover_uid is not None)
    ):
        raise JournalIntegrityError("attempt journal event has invalid identity nullability")
    if (
        identity_kind == "changeover"
        and (attempt_uid is not None or not isinstance(changeover_uid, str) or not changeover_uid)
    ):
        raise JournalIntegrityError("changeover journal event has invalid identity nullability")
    if identity_kind == "run" and (attempt_uid is not None or changeover_uid is not None):
        raise JournalIntegrityError("run-level journal event cannot carry a unit identity")
    if identity_kind not in {"run", "attempt", "changeover"}:
        raise JournalIntegrityError("journal identity kind is unsupported")
    preimage = {key: item for key, item in value.items() if key != "event_sha256"}
    digest = hashlib.sha256(canonical_json(preimage)).hexdigest()
    if value["event_sha256"] != digest:
        raise JournalIntegrityError("journal event content hash is invalid")
    if not COMMIT_PATTERN.fullmatch(str(value["source_commit"])) or not all(
        SHA256_PATTERN.fullmatch(str(value[key]))
        for key in ("config_sha256", "schedule_sha256", "previous_event_sha256")
    ):
        raise JournalIntegrityError("journal provenance hash format is invalid")
    payload = value["payload"]
    if not isinstance(payload, dict):
        raise JournalIntegrityError("journal payload must be an object")
    try:
        return DurableJournalEvent(**value)
    except TypeError as error:
        raise JournalIntegrityError("journal event value types are invalid") from error


def replay_journal(path: Path) -> tuple[DurableJournalEvent, ...]:
    """Strictly replay a complete journal; partial or noncanonical tails fail."""

    if path.is_symlink() or not path.is_file():
        raise JournalIntegrityError("journal path is missing, non-regular, or a symlink")
    raw = path.read_bytes()
    if raw and not raw.endswith(b"\n"):
        raise JournalIntegrityError("journal has an incomplete final line")
    events: list[DurableJournalEvent] = []
    previous = ZERO_SHA256
    seen_ids: set[str] = set()
    for sequence, line in enumerate(raw.splitlines(), start=1):
        if not line:
            raise JournalIntegrityError("journal contains a blank line")
        value = _parse_canonical_line(line)
        event = _validate_event_record(
            value,
            expected_sequence=sequence,
            expected_previous_sha256=previous,
            seen_ids=seen_ids,
        )
        events.append(event)
        previous = event.event_sha256
    return tuple(events)


def recover_incomplete_tail(path: Path, *, quarantine_path: Path) -> bytes:
    """Quarantine and remove only an incomplete final write from one journal file."""

    if path.is_symlink() or quarantine_path.exists() or quarantine_path.is_symlink():
        raise JournalIntegrityError("tail recovery paths are unsafe or already used")
    raw = path.read_bytes()
    if not raw or raw.endswith(b"\n"):
        raise JournalIntegrityError("journal does not have an incomplete final write")
    final_newline = raw.rfind(b"\n")
    valid_prefix = raw[: final_newline + 1] if final_newline >= 0 else b""
    incomplete = raw[final_newline + 1 :]
    quarantine_path.write_bytes(incomplete)
    with quarantine_path.open("rb") as stream:
        os.fsync(stream.fileno())
    with path.open("r+b") as stream:
        stream.truncate(len(valid_prefix))
        stream.flush()
        os.fsync(stream.fileno())
    replay_journal(path)
    return incomplete


class HashChainJournal:
    """Single-writer P8Journal implementation with flush+fsync per event."""

    def __init__(
        self,
        path: Path,
        *,
        run_id: str,
        boot_id: str,
        source_commit: str,
        config_sha256: str,
        schedule_sha256: str,
        resume: bool = False,
    ) -> None:
        if not run_id or not boot_id:
            raise ValueError("journal run and boot IDs cannot be empty")
        if not COMMIT_PATTERN.fullmatch(source_commit) or not all(
            SHA256_PATTERN.fullmatch(value) for value in (config_sha256, schedule_sha256)
        ):
            raise ValueError("journal source/config/schedule hashes are invalid")
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.is_symlink() or path.parent.is_symlink():
            raise ValueError("journal path and parent cannot be symlinks")
        self.path = path
        self.run_id = run_id
        self.boot_id = boot_id
        self.source_commit = source_commit
        self.config_sha256 = config_sha256
        self.schedule_sha256 = schedule_sha256
        self.lock_path = path.with_suffix(path.suffix + ".lock")
        self._lock: BinaryIO = self.lock_path.open("a+b")
        try:
            fcntl.flock(self._lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            self._lock.close()
            raise RuntimeError("another writer already owns this P8 journal") from error
        try:
            existing = path.exists() and path.stat().st_size > 0
            if existing and not resume:
                raise FileExistsError("new P8 run refuses a non-empty journal")
            if resume and not existing:
                raise FileNotFoundError("P8 resume requires an existing non-empty journal")
            events = replay_journal(path) if existing else ()
            if events and any(
                event.run_id != run_id
                or event.source_commit != source_commit
                or event.config_sha256 != config_sha256
                or event.schedule_sha256 != schedule_sha256
                for event in events
            ):
                raise JournalIntegrityError("resume provenance differs from the journal")
            self._events = list(events)
            self._reserved_attempt_uids = {
                event.attempt_uid
                for event in events
                if event.event_type == "ATTEMPT_RESERVED" and event.attempt_uid is not None
            }
            self._stream = path.open("ab", buffering=0)
            if not existing:
                self.append_and_fsync(
                    RunLevelEvent(
                        run_id,
                        "JOURNAL_GENESIS",
                        None,
                        0,
                        {
                            "boot_id": boot_id,
                            "source_commit": source_commit,
                            "config_sha256": config_sha256,
                            "schedule_sha256": schedule_sha256,
                        },
                    )
                )
        except BaseException:
            fcntl.flock(self._lock.fileno(), fcntl.LOCK_UN)
            self._lock.close()
            raise

    @property
    def events(self) -> tuple[DurableJournalEvent, ...]:
        return tuple(self._events)

    @property
    def tail_sha256(self) -> str:
        return self._events[-1].event_sha256 if self._events else ZERO_SHA256

    def _shape_input(
        self, event: JournalInputEvent
    ) -> tuple[IdentityKind, str | None, str | None, int | None, int, str, Mapping[str, JSONValue]]:
        if isinstance(event, ExperimentEvent):
            return (
                "attempt",
                event.identity.attempt_uid,
                None,
                event.source_timestamp_ns,
                event.monotonic_ns,
                event.event_type,
                {"identity": asdict(event.identity), "phase": event.phase, **event.payload},
            )
        if isinstance(event, ChangeoverEvent):
            return (
                "changeover",
                None,
                event.identity.changeover_uid,
                event.source_timestamp_ns,
                event.monotonic_ns,
                event.event_type,
                {"identity": asdict(event.identity), "phase": event.phase, **event.payload},
            )
        return (
            "run",
            None,
            None,
            event.source_timestamp_ns,
            event.monotonic_ns,
            event.event_type,
            dict(event.payload),
        )

    def append_and_fsync(self, event: JournalInputEvent) -> JournalCommitRef:
        if not hasattr(self, "_stream"):
            raise RuntimeError("journal writer is closed")
        identity_kind, attempt_uid, changeover_uid, source_ns, monotonic_ns, event_type, payload = (
            self._shape_input(event)
        )
        input_run_id = event.run_id if isinstance(event, RunLevelEvent) else event.identity.run_id
        if input_run_id != self.run_id or monotonic_ns < 0:
            raise ValueError("journal input run ID or monotonic time is invalid")
        sequence = len(self._events) + 1
        event_id = f"{self.run_id}/EVENT/{sequence:020d}"
        receive_ns = source_ns if source_ns is not None else monotonic_ns
        preimage = {
            "schema_version": "p8.event-journal.v1",
            "event_id": event_id,
            "event_sequence": sequence,
            "boot_id": self.boot_id,
            "run_id": self.run_id,
            "identity_kind": identity_kind,
            "attempt_uid": attempt_uid,
            "changeover_uid": changeover_uid,
            "source_timestamp_ns": source_ns,
            "receive_timestamp_ns": receive_ns,
            "monotonic_ns": monotonic_ns,
            "event_type": event_type,
            "source_commit": self.source_commit,
            "config_sha256": self.config_sha256,
            "schedule_sha256": self.schedule_sha256,
            "payload": payload,
            "previous_event_sha256": self.tail_sha256,
        }
        digest = hashlib.sha256(canonical_json(preimage)).hexdigest()
        value = {**preimage, "event_sha256": digest}
        raw = canonical_json(value) + b"\n"
        self._stream.write(raw)
        self._stream.flush()
        os.fsync(self._stream.fileno())
        event_record = _validate_event_record(
            value,
            expected_sequence=sequence,
            expected_previous_sha256=self.tail_sha256,
            seen_ids={item.event_id for item in self._events},
        )
        self._events.append(event_record)
        return JournalCommitRef(event_id, digest)

    def reserve_attempt_and_fsync(self, identity: AttemptIdentity) -> JournalCommitRef:
        if identity.run_id != self.run_id or identity.attempt_uid in self._reserved_attempt_uids:
            raise ValueError("attempt reservation run differs or UID is already reserved")
        event = ExperimentEvent(
            identity,
            "ATTEMPT_RESERVED",
            "RESERVE",
            None,
            max(0, self._events[-1].monotonic_ns if self._events else 0),
            {"attempt_identity_sha256": hashlib.sha256(canonical_json(identity)).hexdigest()},
        )
        reference = self.append_and_fsync(event)
        self._reserved_attempt_uids.add(identity.attempt_uid)
        return reference

    def close(self) -> None:
        stream = getattr(self, "_stream", None)
        if stream is not None:
            stream.close()
            del self._stream
        if not self._lock.closed:
            fcntl.flock(self._lock.fileno(), fcntl.LOCK_UN)
            self._lock.close()

    def __enter__(self) -> HashChainJournal:
        return self

    def __exit__(self, *args: object) -> None:
        self.close()
