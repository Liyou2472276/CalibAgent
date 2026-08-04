from __future__ import annotations

from dataclasses import replace

import pytest

from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.checkpoint import (
    AtomicCheckpointStore,
    ProtocolCheckpoint,
    checkpoint_commit_event,
    last_paired_checkpoint,
)
from calibagent.hardware.go2.contracts import RunLevelEvent
from calibagent.hardware.go2.journal import (
    HashChainJournal,
    JournalIntegrityError,
    replay_journal,
)

SHA = "a" * 64
COMMIT = "b" * 40


def checkpoint(kind="INIT", *, previous_journal=SHA, sequence=1):
    state = {"cursor": "A/1", "history": []}
    values = {
        "schema_version": "p8.protocol-checkpoint.v1",
        "checkpoint_kind": kind,
        "run_id": "run",
        "resume_epoch": 0,
        "last_committed_unit_id": None if kind == "INIT" else "unit-1",
        "next_unit_id": "unit-1" if kind == "INIT" else "unit-2",
        "posterior_path": "posterior/posterior_v0000.npz",
        "posterior_sha256": "c" * 64,
        "posterior_version": 0,
        "posterior_transition_kind": "INITIAL" if kind == "INIT" else "NONE",
        "posterior_transition_factor": None,
        "initialization_commit_sha256": "d" * 64 if kind == "INIT" else None,
        "scientific_unit_commit_sha256": "e" * 64 if kind == "SCIENTIFIC" else None,
        "changeover_result_commit_sha256": "f" * 64 if kind == "CHANGEOVER" else None,
        "changeover_marker_ack_sha256": "1" * 64 if kind == "CHANGEOVER" else None,
        "bag_range_inventory_path": (
            "bag_range_inventory/inventory.json" if kind == "SCIENTIFIC" else None
        ),
        "bag_range_inventory_sha256": "2" * 64 if kind == "SCIENTIFIC" else None,
        "bag_range_inventory_sequence": 1 if kind == "SCIENTIFIC" else None,
        "runtime_state": state,
        "runtime_state_sha256": semantic_sha256(state),
        "previous_journal_event_sha256": previous_journal,
        "checkpoint_sequence": sequence,
        "previous_checkpoint_sha256": "0" * 64 if sequence == 1 else "3" * 64,
    }
    return ProtocolCheckpoint(**values)


def journal(path):
    return HashChainJournal(
        path,
        run_id="run",
        boot_id="boot",
        source_commit=COMMIT,
        config_sha256=SHA,
        schedule_sha256="9" * 64,
    )


def test_checkpoint_store_is_content_addressed_idempotent_and_installs_only_explicitly(
    tmp_path,
) -> None:
    store = AtomicCheckpointStore(tmp_path)
    candidate = checkpoint()
    reference = store.save(candidate)
    assert store.save(candidate) == reference
    assert store.load(reference) == candidate
    with pytest.raises(JournalIntegrityError, match="unavailable"):
        store.load_current()

    store.install_current(reference, checkpoint_commit_event_sha256="4" * 64)

    assert store.load_current() == (reference, "4" * 64)
    with pytest.raises(JournalIntegrityError, match="different content"):
        store.save(replace(candidate, next_unit_id="different"))
    reopened = AtomicCheckpointStore(tmp_path)
    assert reopened.load(reference) == candidate


def test_checkpoint_kind_conditional_rules_reject_half_commits_and_refs() -> None:
    with pytest.raises(ValueError, match="conditional"):
        replace(checkpoint(), scientific_unit_commit_sha256="e" * 64)
    with pytest.raises(ValueError, match="both null"):
        replace(checkpoint("SCIENTIFIC"), bag_range_inventory_sha256=None)
    with pytest.raises(ValueError, match="runtime state hash"):
        replace(checkpoint(), runtime_state={"cursor": "tampered"})
    with pytest.raises(ValueError, match="conditional"):
        replace(
            checkpoint("CHANGEOVER"),
            posterior_transition_kind="ALARM_INFLATION",
            posterior_transition_factor=8.0,
        )


def test_crash_after_candidate_and_after_commit_resume_from_last_paired_boundary(tmp_path) -> None:
    journal_path = tmp_path / "event_journal.jsonl"
    store = AtomicCheckpointStore(tmp_path)
    with journal(journal_path) as writer:
        initialized = writer.append_and_fsync(
            RunLevelEvent("run", "RUNTIME_STATE_INITIALIZED_COMMIT", None, 1, {})
        )
        candidate = checkpoint(previous_journal=initialized.event_sha256)
        reference = store.save(candidate)
        assert last_paired_checkpoint(writer.events, store) is None

        commit = writer.append_and_fsync(
            checkpoint_commit_event(
                candidate,
                reference,
                paired_event_sha256=initialized.event_sha256,
                monotonic_ns=2,
            )
        )
        paired = last_paired_checkpoint(writer.events, store)
        assert paired is not None and paired[:2] == (reference, candidate)
        with pytest.raises(JournalIntegrityError, match="unavailable"):
            store.load_current()
        store.install_current(reference, checkpoint_commit_event_sha256=commit.event_sha256)

    replayed = replay_journal(journal_path)
    paired = last_paired_checkpoint(replayed, AtomicCheckpointStore(tmp_path))
    assert paired is not None and paired[0] == reference


def test_checkpoint_commit_requires_matching_source_event_and_frozen_tail(tmp_path) -> None:
    path = tmp_path / "event_journal.jsonl"
    store = AtomicCheckpointStore(tmp_path)
    with journal(path) as writer:
        wrong = writer.append_and_fsync(RunLevelEvent("run", "UNRELATED", None, 1, {}))
        candidate = checkpoint(previous_journal=wrong.event_sha256)
        reference = store.save(candidate)
        writer.append_and_fsync(
            checkpoint_commit_event(
                candidate,
                reference,
                paired_event_sha256=wrong.event_sha256,
                monotonic_ns=2,
            )
        )
        with pytest.raises(JournalIntegrityError, match="paired source"):
            last_paired_checkpoint(writer.events, store)


def test_checkpoint_commit_rejects_candidate_that_did_not_freeze_paired_tail(tmp_path) -> None:
    path = tmp_path / "event_journal.jsonl"
    store = AtomicCheckpointStore(tmp_path)
    with journal(path) as writer:
        initialized = writer.append_and_fsync(
            RunLevelEvent("run", "RUNTIME_STATE_INITIALIZED_COMMIT", None, 1, {})
        )
        candidate = checkpoint(previous_journal="8" * 64)
        reference = store.save(candidate)
        writer.append_and_fsync(
            checkpoint_commit_event(
                candidate,
                reference,
                paired_event_sha256=initialized.event_sha256,
                monotonic_ns=2,
            )
        )
        with pytest.raises(JournalIntegrityError, match="journal tail"):
            last_paired_checkpoint(writer.events, store)


def test_checkpoint_pointer_malformed_bytes_are_rejected(tmp_path) -> None:
    store = AtomicCheckpointStore(tmp_path)
    reference = store.save(checkpoint())
    store.install_current(reference, checkpoint_commit_event_sha256="4" * 64)
    pointer = tmp_path / "protocol_checkpoint_current.json"
    pointer.write_bytes(pointer.read_bytes() + b" ")
    with pytest.raises(JournalIntegrityError, match="malformed"):
        store.load_current()


def test_checkpoint_commit_event_rejects_bad_pair_hash(tmp_path) -> None:
    candidate = checkpoint()
    reference = AtomicCheckpointStore(tmp_path).save(candidate)
    with pytest.raises(ValueError, match="paired event hash"):
        checkpoint_commit_event(
            candidate,
            reference,
            paired_event_sha256="bad",
            monotonic_ns=1,
        )


def test_checkpoint_tamper_and_pointer_hash_are_detected(tmp_path) -> None:
    store = AtomicCheckpointStore(tmp_path)
    reference = store.save(checkpoint())
    path = tmp_path / reference.relative_path
    path.write_bytes(path.read_bytes().replace(b'"unit-1"', b'"unit-X"', 1))
    with pytest.raises(JournalIntegrityError, match="size/hash"):
        store.load(reference)
    with pytest.raises(ValueError, match="commit event hash"):
        store.install_current(reference, checkpoint_commit_event_sha256="bad")
