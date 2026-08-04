"""Content-addressed protocol checkpoints and journal-paired resume."""

from __future__ import annotations

import hashlib
import json
import os
import re
import tempfile
from collections.abc import Mapping, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path, PurePosixPath
from typing import Literal

from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.contracts import JSONValue, RunLevelEvent
from calibagent.hardware.go2.journal import DurableJournalEvent, JournalIntegrityError

SHA256_PATTERN = re.compile(r"^[0-9a-f]{64}$")
CheckpointKind = Literal["INIT", "SCIENTIFIC", "CHANGEOVER"]


def _ref_pair(path: str | None, digest: str | None, name: str) -> None:
    if (path is None) != (digest is None):
        raise ValueError(f"checkpoint {name} path/hash must be both null or both present")
    if path is not None:
        relative = PurePosixPath(path)
        if relative.is_absolute() or ".." in relative.parts or not relative.parts:
            raise ValueError(f"checkpoint {name} path is unsafe")
        if not SHA256_PATTERN.fullmatch(digest or ""):
            raise ValueError(f"checkpoint {name} hash is invalid")


@dataclass(frozen=True)
class ProtocolCheckpoint:
    schema_version: str
    checkpoint_kind: CheckpointKind
    run_id: str
    resume_epoch: int
    last_committed_unit_id: str | None
    next_unit_id: str | None
    posterior_path: str
    posterior_sha256: str
    posterior_version: int
    posterior_transition_kind: Literal["INITIAL", "NONE", "MODEL_UPDATE", "ALARM_INFLATION"]
    posterior_transition_factor: float | None
    initialization_commit_sha256: str | None
    scientific_unit_commit_sha256: str | None
    changeover_result_commit_sha256: str | None
    changeover_marker_ack_sha256: str | None
    bag_range_inventory_path: str | None
    bag_range_inventory_sha256: str | None
    bag_range_inventory_sequence: int | None
    runtime_state: Mapping[str, JSONValue]
    runtime_state_sha256: str
    previous_journal_event_sha256: str
    checkpoint_sequence: int
    previous_checkpoint_sha256: str

    def __post_init__(self) -> None:
        if self.schema_version != "p8.protocol-checkpoint.v1" or not self.run_id:
            raise ValueError("checkpoint schema or run identity is invalid")
        if self.resume_epoch < 0 or self.posterior_version < 0 or self.checkpoint_sequence < 1:
            raise ValueError("checkpoint epoch/version/sequence is invalid")
        _ref_pair(self.posterior_path, self.posterior_sha256, "posterior")
        _ref_pair(
            self.bag_range_inventory_path,
            self.bag_range_inventory_sha256,
            "bag range inventory",
        )
        for name, value in (
            ("runtime state", self.runtime_state_sha256),
            ("previous journal event", self.previous_journal_event_sha256),
            ("previous checkpoint", self.previous_checkpoint_sha256),
        ):
            if not SHA256_PATTERN.fullmatch(value):
                raise ValueError(f"checkpoint {name} hash is invalid")
        if semantic_sha256(self.runtime_state) != self.runtime_state_sha256:
            raise ValueError("checkpoint runtime state hash differs from its content")
        commits = (
            self.initialization_commit_sha256,
            self.scientific_unit_commit_sha256,
            self.changeover_result_commit_sha256,
            self.changeover_marker_ack_sha256,
        )
        if any(value is not None and not SHA256_PATTERN.fullmatch(value) for value in commits):
            raise ValueError("checkpoint commit reference hash is invalid")
        if self.checkpoint_kind == "INIT":
            valid = (
                self.initialization_commit_sha256 is not None
                and self.scientific_unit_commit_sha256 is None
                and self.changeover_result_commit_sha256 is None
                and self.changeover_marker_ack_sha256 is None
                and self.last_committed_unit_id is None
                and self.next_unit_id is not None
                and self.bag_range_inventory_path is None
                and self.bag_range_inventory_sequence is None
                and self.posterior_transition_kind == "INITIAL"
                and self.posterior_transition_factor is None
            )
        elif self.checkpoint_kind == "SCIENTIFIC":
            valid = (
                self.initialization_commit_sha256 is None
                and self.scientific_unit_commit_sha256 is not None
                and self.changeover_result_commit_sha256 is None
                and self.changeover_marker_ack_sha256 is None
                and self.last_committed_unit_id is not None
                and self.bag_range_inventory_path is not None
                and self.bag_range_inventory_sequence is not None
            )
            if self.posterior_transition_kind == "ALARM_INFLATION":
                valid = valid and self.posterior_transition_factor is not None
            else:
                valid = valid and self.posterior_transition_factor is None
        else:
            valid = (
                self.initialization_commit_sha256 is None
                and self.scientific_unit_commit_sha256 is None
                and self.changeover_result_commit_sha256 is not None
                and self.changeover_marker_ack_sha256 is not None
                and self.bag_range_inventory_path is None
                and self.bag_range_inventory_sequence is None
                and self.posterior_transition_kind == "NONE"
                and self.posterior_transition_factor is None
            )
        if not valid:
            raise ValueError("checkpoint conditional fields violate its kind")


@dataclass(frozen=True)
class CheckpointRef:
    relative_path: str
    raw_sha256: str
    size_bytes: int
    checkpoint_sequence: int
    checkpoint_kind: CheckpointKind


class AtomicCheckpointStore:
    def __init__(self, root: Path) -> None:
        self.root = root
        self.directory = root / "protocol_checkpoints"
        self.directory.mkdir(parents=True, exist_ok=True)
        if root.is_symlink() or self.directory.is_symlink():
            raise ValueError("checkpoint store directories cannot be symlinks")
        self._by_sequence: dict[int, CheckpointRef] = {}
        for path in sorted(self.directory.glob("protocol_checkpoint_s*.json")):
            raw = path.read_bytes()
            digest = hashlib.sha256(raw).hexdigest()
            try:
                value = json.loads(raw)
                checkpoint = ProtocolCheckpoint(**value)
            except (json.JSONDecodeError, TypeError, ValueError) as error:
                raise JournalIntegrityError(f"invalid existing checkpoint {path.name}") from error
            if canonical_json(checkpoint) != raw or digest not in path.name:
                raise JournalIntegrityError("existing checkpoint bytes/name are not canonical/hash-bound")
            reference = CheckpointRef(
                path.relative_to(root).as_posix(),
                digest,
                len(raw),
                checkpoint.checkpoint_sequence,
                checkpoint.checkpoint_kind,
            )
            existing = self._by_sequence.get(checkpoint.checkpoint_sequence)
            if existing is not None and existing != reference:
                raise JournalIntegrityError("multiple checkpoint contents claim one sequence")
            self._by_sequence[checkpoint.checkpoint_sequence] = reference

    def save(self, checkpoint: ProtocolCheckpoint) -> CheckpointRef:
        raw = canonical_json(checkpoint)
        digest = hashlib.sha256(raw).hexdigest()
        name = f"protocol_checkpoint_s{checkpoint.checkpoint_sequence:020d}_{digest}.json"
        destination = self.directory / name
        reference = CheckpointRef(
            destination.relative_to(self.root).as_posix(),
            digest,
            len(raw),
            checkpoint.checkpoint_sequence,
            checkpoint.checkpoint_kind,
        )
        existing_sequence = self._by_sequence.get(checkpoint.checkpoint_sequence)
        if existing_sequence is not None and existing_sequence != reference:
            raise JournalIntegrityError("checkpoint sequence already has different content")
        if destination.exists():
            if destination.is_symlink() or destination.read_bytes() != raw:
                raise JournalIntegrityError("checkpoint content-address collision")
        else:
            descriptor, temporary_name = tempfile.mkstemp(
                prefix=f".{name}.", suffix=".tmp", dir=self.directory
            )
            temporary = Path(temporary_name)
            try:
                with os.fdopen(descriptor, "wb") as stream:
                    stream.write(raw)
                    stream.flush()
                    os.fsync(stream.fileno())
                os.replace(temporary, destination)
                directory_fd = os.open(self.directory, os.O_RDONLY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
            finally:
                if temporary.exists():
                    temporary.unlink()
        if hashlib.sha256(destination.read_bytes()).hexdigest() != digest:
            raise JournalIntegrityError("checkpoint failed post-rename hash verification")
        self._by_sequence[checkpoint.checkpoint_sequence] = reference
        return reference

    def load(self, reference: CheckpointRef) -> ProtocolCheckpoint:
        path = self.root / reference.relative_path
        if path.is_symlink() or not path.is_file():
            raise JournalIntegrityError("checkpoint reference path is missing or a symlink")
        raw = path.read_bytes()
        if len(raw) != reference.size_bytes or hashlib.sha256(raw).hexdigest() != reference.raw_sha256:
            raise JournalIntegrityError("checkpoint reference size/hash differs from disk")
        try:
            value = json.loads(raw)
            checkpoint = ProtocolCheckpoint(**value)
        except (json.JSONDecodeError, TypeError, ValueError) as error:
            raise JournalIntegrityError("checkpoint content is invalid") from error
        if canonical_json(checkpoint) != raw or (
            checkpoint.checkpoint_sequence,
            checkpoint.checkpoint_kind,
        ) != (reference.checkpoint_sequence, reference.checkpoint_kind):
            raise JournalIntegrityError("checkpoint canonical bytes or identity differ")
        return checkpoint

    def install_current(
        self, reference: CheckpointRef, *, checkpoint_commit_event_sha256: str
    ) -> None:
        if not SHA256_PATTERN.fullmatch(checkpoint_commit_event_sha256):
            raise ValueError("checkpoint commit event hash is invalid")
        self.load(reference)
        pointer = {
            "schema_version": "p8.protocol-checkpoint-pointer.v1",
            "checkpoint": asdict(reference),
            "checkpoint_commit_event_sha256": checkpoint_commit_event_sha256,
        }
        raw = canonical_json(pointer)
        descriptor, temporary_name = tempfile.mkstemp(prefix=".current.", dir=self.root)
        temporary = Path(temporary_name)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(raw)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.root / "protocol_checkpoint_current.json")
            directory_fd = os.open(self.root, os.O_RDONLY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
        finally:
            if temporary.exists():
                temporary.unlink()

    def load_current(self) -> tuple[CheckpointRef, str]:
        path = self.root / "protocol_checkpoint_current.json"
        if path.is_symlink() or not path.is_file():
            raise JournalIntegrityError("checkpoint current pointer is unavailable")
        raw = path.read_bytes()
        try:
            value = json.loads(raw)
            if canonical_json(value) != raw or set(value) != {
                "schema_version",
                "checkpoint",
                "checkpoint_commit_event_sha256",
            }:
                raise ValueError
            reference = CheckpointRef(**value["checkpoint"])
            commit_hash = value["checkpoint_commit_event_sha256"]
        except (json.JSONDecodeError, TypeError, ValueError, KeyError) as error:
            raise JournalIntegrityError("checkpoint current pointer is malformed") from error
        self.load(reference)
        if not SHA256_PATTERN.fullmatch(commit_hash):
            raise JournalIntegrityError("checkpoint pointer commit hash is invalid")
        return reference, commit_hash


def checkpoint_commit_event(
    checkpoint: ProtocolCheckpoint,
    reference: CheckpointRef,
    *,
    paired_event_sha256: str,
    monotonic_ns: int,
) -> RunLevelEvent:
    if not SHA256_PATTERN.fullmatch(paired_event_sha256):
        raise ValueError("checkpoint paired event hash is invalid")
    return RunLevelEvent(
        checkpoint.run_id,
        "CHECKPOINT_COMMIT",
        None,
        monotonic_ns,
        {
            "checkpoint_kind": checkpoint.checkpoint_kind,
            "checkpoint_path": reference.relative_path,
            "checkpoint_sha256": reference.raw_sha256,
            "checkpoint_size_bytes": reference.size_bytes,
            "checkpoint_sequence": reference.checkpoint_sequence,
            "paired_event_sha256": paired_event_sha256,
        },
    )


def last_paired_checkpoint(
    events: Sequence[DurableJournalEvent], store: AtomicCheckpointStore
) -> tuple[CheckpointRef, ProtocolCheckpoint, DurableJournalEvent] | None:
    by_hash = {event.event_sha256: event for event in events}
    latest: tuple[CheckpointRef, ProtocolCheckpoint, DurableJournalEvent] | None = None
    expected_source = {
        "INIT": "RUNTIME_STATE_INITIALIZED_COMMIT",
        "SCIENTIFIC": "SCIENTIFIC_UNIT_COMMIT",
        "CHANGEOVER": "CHANGEOVER_MARKER_ACK",
    }
    for event in events:
        if event.event_type != "CHECKPOINT_COMMIT":
            continue
        payload = event.payload
        try:
            kind = payload["checkpoint_kind"]
            size_bytes = payload["checkpoint_size_bytes"]
            sequence = payload["checkpoint_sequence"]
            if (
                not isinstance(size_bytes, int)
                or isinstance(size_bytes, bool)
                or not isinstance(sequence, int)
                or isinstance(sequence, bool)
            ):
                raise ValueError("checkpoint size and sequence must be integers")
            reference = CheckpointRef(
                relative_path=str(payload["checkpoint_path"]),
                raw_sha256=str(payload["checkpoint_sha256"]),
                size_bytes=size_bytes,
                checkpoint_sequence=sequence,
                checkpoint_kind=kind,  # type: ignore[arg-type]
            )
            paired_hash = str(payload["paired_event_sha256"])
        except (KeyError, TypeError, ValueError) as error:
            raise JournalIntegrityError("checkpoint commit payload is malformed") from error
        source = by_hash.get(paired_hash)
        if source is None or source.event_type != expected_source.get(str(kind)):
            raise JournalIntegrityError("checkpoint commit lacks its required paired source event")
        checkpoint = store.load(reference)
        if checkpoint.checkpoint_kind != kind or checkpoint.checkpoint_sequence != reference.checkpoint_sequence:
            raise JournalIntegrityError("checkpoint commit and checkpoint identity differ")
        if checkpoint.previous_journal_event_sha256 != paired_hash:
            raise JournalIntegrityError("checkpoint did not freeze the paired journal tail")
        if latest is not None and reference.checkpoint_sequence <= latest[0].checkpoint_sequence:
            raise JournalIntegrityError("checkpoint commits are not strictly increasing")
        latest = (reference, checkpoint, event)
    return latest
