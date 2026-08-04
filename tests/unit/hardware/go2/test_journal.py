from __future__ import annotations

import json
from dataclasses import replace

import pytest

from calibagent.hardware.go2.canonical import canonical_json
from calibagent.hardware.go2.contracts import (
    ChangeoverEvent,
    ChangeoverIdentity,
    ExperimentEvent,
    RunLevelEvent,
)
from calibagent.hardware.go2.journal import (
    HashChainJournal,
    JournalIntegrityError,
    recover_incomplete_tail,
    replay_journal,
)

COMMIT = "b" * 40
SHA = "a" * 64


def journal(path, *, resume=False, config_sha=SHA):
    return HashChainJournal(
        path,
        run_id="run",
        boot_id="boot-1",
        source_commit=COMMIT,
        config_sha256=config_sha,
        schedule_sha256="c" * 64,
        resume=resume,
    )


def changeover_identity() -> ChangeoverIdentity:
    return ChangeoverIdentity(
        dataset_role="TEST_FIXTURE",
        run_id="run",
        session_id="SHIFT/run/session",
        block_id="block",
        method_id="full",
        shift_id="R1_command_gain_coupling",
        changeover_unit_id="SHIFT/run/R1/block/full/CHANGEOVER/APPLY",
        changeover_kind="APPLY",
        changeover_attempt_index=1,
        changeover_uid="SHIFT/run/R1/block/full/CHANGEOVER/APPLY/ATTEMPT/001",
        retry_of_changeover_uid=None,
        parent_changeover_uid=None,
        action="apply",
        phase="actuate",
    )


def test_journal_writes_canonical_full_record_chain_and_all_identity_kinds(
    tmp_path, attempt_identity
) -> None:
    path = tmp_path / "event_journal.jsonl"
    attempt_identity = replace(attempt_identity, run_id="run")
    with journal(path) as writer:
        reservation = writer.reserve_attempt_and_fsync(attempt_identity)
        attempt_ref = writer.append_and_fsync(
            ExperimentEvent(
                attempt_identity,
                "ATTEMPT_PHYSICAL_COMMIT",
                "TERMINAL",
                10,
                11,
                {"status": "complete"},
            )
        )
        changeover = changeover_identity()
        changeover_ref = writer.append_and_fsync(
            ChangeoverEvent(
                changeover,
                "CHANGEOVER_RESULT_COMMIT",
                "postcheck",
                12,
                13,
                {"identity": "complete"},
            )
        )
        run_ref = writer.append_and_fsync(
            RunLevelEvent("run", "BAG_GROUP_SEALED", None, 14, {"group": "g"})
        )
        assert writer.tail_sha256 == run_ref.event_sha256

    events = replay_journal(path)
    assert [event.identity_kind for event in events] == [
        "run",
        "attempt",
        "attempt",
        "changeover",
        "run",
    ]
    assert events[1].event_sha256 == reservation.event_sha256
    assert events[2].event_sha256 == attempt_ref.event_sha256
    assert events[3].event_sha256 == changeover_ref.event_sha256
    assert events[0].previous_event_sha256 == "0" * 64
    assert all(
        event.previous_event_sha256 == events[index - 1].event_sha256
        for index, event in enumerate(events[1:], start=1)
    )
    for line in path.read_bytes().splitlines():
        assert canonical_json(json.loads(line)) == line


def test_journal_single_writer_new_run_and_resume_provenance_are_fail_closed(tmp_path) -> None:
    path = tmp_path / "event_journal.jsonl"
    first = journal(path)
    with pytest.raises(RuntimeError, match="another writer"):
        journal(path, resume=True)
    first.close()

    with pytest.raises(FileExistsError, match="non-empty"):
        journal(path)
    with pytest.raises(JournalIntegrityError, match="provenance"):
        journal(path, resume=True, config_sha="d" * 64)
    with journal(path, resume=True) as resumed:
        assert len(resumed.events) == 1
        resumed.append_and_fsync(RunLevelEvent("run", "RESUMED", None, 1, {}))
    assert len(replay_journal(path)) == 2


def test_duplicate_attempt_reservation_and_closed_writer_are_rejected(
    tmp_path, attempt_identity
) -> None:
    writer = journal(tmp_path / "event_journal.jsonl")
    attempt_identity = replace(attempt_identity, run_id="run")
    writer.reserve_attempt_and_fsync(attempt_identity)
    with pytest.raises(ValueError, match="already reserved"):
        writer.reserve_attempt_and_fsync(attempt_identity)
    writer.close()
    with pytest.raises(RuntimeError, match="closed"):
        writer.append_and_fsync(RunLevelEvent("run", "LATE", None, 2, {}))


def test_tamper_noncanonical_and_incomplete_tail_are_detected(tmp_path) -> None:
    path = tmp_path / "event_journal.jsonl"
    with journal(path) as writer:
        writer.append_and_fsync(RunLevelEvent("run", "OK", None, 1, {}))
    original = path.read_bytes()

    value = json.loads(original.splitlines()[1])
    value["payload"] = {"tampered": True}
    lines = original.splitlines()
    lines[1] = canonical_json(value)
    path.write_bytes(b"\n".join(lines) + b"\n")
    with pytest.raises(JournalIntegrityError, match="content hash"):
        replay_journal(path)

    path.write_bytes(original.replace(b'"boot_id"', b' "boot_id"', 1))
    with pytest.raises(JournalIntegrityError, match="canonical"):
        replay_journal(path)

    path.write_bytes(original + b'{"partial":')
    with pytest.raises(JournalIntegrityError, match="incomplete"):
        replay_journal(path)
    quarantine = tmp_path / "event_journal.corrupt-tail"
    incomplete = recover_incomplete_tail(path, quarantine_path=quarantine)
    assert incomplete == b'{"partial":'
    assert quarantine.read_bytes() == incomplete
    assert replay_journal(path)


def test_journal_input_run_and_timestamp_validation(tmp_path) -> None:
    with journal(tmp_path / "event_journal.jsonl") as writer:
        with pytest.raises(ValueError, match="run ID"):
            writer.append_and_fsync(RunLevelEvent("other", "BAD", None, 1, {}))
        with pytest.raises(ValueError, match="monotonic"):
            writer.append_and_fsync(RunLevelEvent("run", "BAD", None, -1, {}))


def test_replay_rejects_sequence_and_previous_hash_breaks(tmp_path) -> None:
    path = tmp_path / "event_journal.jsonl"
    with journal(path) as writer:
        writer.append_and_fsync(RunLevelEvent("run", "OK", None, 1, {}))
    lines = path.read_bytes().splitlines()
    second = json.loads(lines[1])
    second["event_sequence"] = 3
    lines[1] = canonical_json(second)
    path.write_bytes(b"\n".join(lines) + b"\n")
    with pytest.raises(JournalIntegrityError, match="sequence"):
        replay_journal(path)

    path.write_bytes(b"\n".join(path.read_bytes().splitlines()[:1]) + b"\n")
    event = json.loads(path.read_bytes().splitlines()[0])
    event["previous_event_sha256"] = "f" * 64
    path.write_bytes(canonical_json(event) + b"\n")
    with pytest.raises(JournalIntegrityError, match="previous-event"):
        replay_journal(path)
