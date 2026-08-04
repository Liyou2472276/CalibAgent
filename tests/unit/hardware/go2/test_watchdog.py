from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

from calibagent.hardware.go2.command_path import R1Transform
from calibagent.hardware.go2.watchdog import (
    SAFETY_FAULT_CODES,
    WATCHDOG_FAULT_CODES,
    ArmBinding,
    WatchdogState,
    WatchdogStateMachine,
    WatchdogStateStore,
    classify_watchdog_fault,
)

UTC = "2026-08-04T00:00:00Z"


def machine(*, boot_id: str = "boot-1") -> WatchdogStateMachine:
    identity = R1Transform.identity()
    return WatchdogStateMachine(
        robot_id="go2-fixture",
        boot_id=boot_id,
        transform_id=identity.transform_id,
        transform_sha256=identity.transform_sha256,
    )


def arm_binding() -> ArmBinding:
    return ArmBinding(
        scope_authorization_sha256="1" * 64,
        authorization_sha256="2" * 64,
        preflight_receipt_sha256="3" * 64,
        prepared_attempt_sha256="4" * 64,
        lease_id="lease-1",
        attempt_uid="attempt-1",
        lease_deadline_ns=10_000,
    )


def ready_machine() -> WatchdogStateMachine:
    result = machine()
    result.self_test(now_ns=1, persisted_utc=UTC)
    result.preflight_start(now_ns=2, persisted_utc=UTC)
    result.preflight_pass(now_ns=3, persisted_utc=UTC)
    return result


def executing_machine() -> WatchdogStateMachine:
    result = ready_machine()
    result.arm(arm_binding(), now_ns=4, persisted_utc=UTC)
    result.begin_execution("attempt-1", "lease-1", now_ns=5, persisted_utc=UTC)
    return result


def test_nominal_watchdog_lifecycle_has_a_durable_complete_transition() -> None:
    watchdog = executing_machine()
    zero, complete, disarmed = watchdog.complete_execution(now_ns=6, persisted_utc=UTC)
    assert [zero.state, complete.state, disarmed.state] == [
        "ZERO_CONFIRM",
        "COMPLETE",
        "DISARMED",
    ]
    assert watchdog.state == WatchdogState.DISARMED
    assert watchdog.zero_requests == ["COMPLETE_EXECUTION"]
    assert disarmed.state_sequence == 7


@pytest.mark.parametrize(
    ("operation", "message"),
    [
        ("preflight_pass", "requires PREFLIGHT"),
        ("arm", "requires READY"),
        ("begin_execution", "requires ARMED_IDLE"),
        ("complete_execution", "requires EXECUTING"),
        ("disarm", "requires READY or ARMED_IDLE"),
    ],
)
def test_invalid_state_transitions_fail_closed(operation: str, message: str) -> None:
    watchdog = machine()
    watchdog.self_test(now_ns=1, persisted_utc=UTC)
    with pytest.raises(RuntimeError, match=message):
        if operation == "arm":
            watchdog.arm(arm_binding(), now_ns=2, persisted_utc=UTC)
        elif operation == "begin_execution":
            watchdog.begin_execution("attempt-1", "lease-1", now_ns=2, persisted_utc=UTC)
        else:
            getattr(watchdog, operation)(now_ns=2, persisted_utc=UTC)


def test_fresh_commissioning_is_the_only_missing_state_path_to_disarmed() -> None:
    fresh = machine()
    assert fresh.self_test(now_ns=1, persisted_utc=UTC).state == "DISARMED"
    existing = machine()
    record = existing.self_test(
        now_ns=1,
        persisted_utc=UTC,
        robot_has_prior_evidence=True,
    )
    assert record.state == "PERSISTENCE_CORRUPT"
    assert existing.zero_requests == ["PERSISTENCE_CORRUPT"]


@pytest.mark.parametrize(
    ("prior_state", "restored_state"),
    [
        (WatchdogState.DISARMED, WatchdogState.DISARMED),
        (WatchdogState.TECH_ABORT_DISARMED, WatchdogState.TECH_ABORT_DISARMED),
        (WatchdogState.SAFETY_ABORT_LATCHED, WatchdogState.SAFETY_ABORT_LATCHED),
        (WatchdogState.READY, WatchdogState.TECH_ABORT_DISARMED),
        (WatchdogState.ARMED_IDLE, WatchdogState.TECH_ABORT_DISARMED),
        (WatchdogState.EXECUTING, WatchdogState.TECH_ABORT_DISARMED),
        (WatchdogState.ZERO_CONFIRM, WatchdogState.TECH_ABORT_DISARMED),
        (WatchdogState.COMPLETE, WatchdogState.TECH_ABORT_DISARMED),
    ],
)
def test_restart_restores_latch_or_conservatively_technical_aborts(
    prior_state: WatchdogState, restored_state: WatchdogState
) -> None:
    original = machine()
    prior = original.self_test(now_ns=1, persisted_utc=UTC)
    prior = replace(
        prior,
        state=prior_state.value,
        latch_reason="COLLISION" if prior_state == WatchdogState.SAFETY_ABORT_LATCHED else None,
        latch_serious=prior_state == WatchdogState.SAFETY_ABORT_LATCHED,
        state_sha256="0" * 64,
    )
    from calibagent.hardware.go2.canonical import semantic_sha256

    prior = replace(
        prior,
        state_sha256=semantic_sha256(prior, exclude_fields=frozenset({"state_sha256"})),
    )
    restarted = machine(boot_id="boot-2")
    restored = restarted.self_test(now_ns=2, persisted_utc=UTC, prior=prior)
    assert WatchdogState(restored.state) == restored_state
    assert restored.state_sequence == prior.state_sequence + 1
    assert restored.previous_state_sha256 == prior.state_sha256
    if prior_state == WatchdogState.SAFETY_ABORT_LATCHED:
        assert restored.latch_reason == "COLLISION"


@pytest.mark.parametrize("code", WATCHDOG_FAULT_CODES)
def test_fault_vocabulary_has_one_mechanical_classification(code: str) -> None:
    expected = "safety" if code in SAFETY_FAULT_CODES else "technical"
    assert classify_watchdog_fault(code) == expected


def test_unknown_fault_cannot_be_reclassified_for_retry() -> None:
    with pytest.raises(ValueError, match="unknown"):
        classify_watchdog_fault("POOR_RESULT")


def test_safety_abort_latches_and_cannot_be_ordinary_disarmed() -> None:
    watchdog = executing_machine()
    zero, terminal = watchdog.abort(
        "COLLISION",
        serious=False,
        kind="safety",
        now_ns=6,
        persisted_utc=UTC,
    )
    assert zero.state == "ZERO_CONFIRM"
    assert terminal.state == "SAFETY_ABORT_LATCHED"
    with pytest.raises(RuntimeError):
        watchdog.disarm(now_ns=7, persisted_utc=UTC)


def test_technical_and_safety_reset_services_are_not_interchangeable() -> None:
    technical = executing_machine()
    _, tech_terminal = technical.abort(
        "REFERENCE_STALE",
        serious=False,
        kind="technical",
        now_ns=6,
        persisted_utc=UTC,
    )
    with pytest.raises(RuntimeError, match="wrong watchdog state"):
        technical.reset_abort(
            authorization_sha256="5" * 64,
            target_state_sha256=tech_terminal.state_sha256,
            robot_stationary=True,
            safety_reset=True,
            now_ns=7,
            persisted_utc=UTC,
        )
    reset = technical.reset_abort(
        authorization_sha256="5" * 64,
        target_state_sha256=tech_terminal.state_sha256,
        robot_stationary=True,
        safety_reset=False,
        now_ns=7,
        persisted_utc=UTC,
    )
    assert reset.state == "DISARMED"


def test_reset_is_a_compare_and_swap_and_old_authorization_cannot_reset_new_latch() -> None:
    watchdog = executing_machine()
    _, first_latch = watchdog.abort(
        "COLLISION", serious=False, kind="safety", now_ns=6, persisted_utc=UTC
    )
    reset = watchdog.reset_abort(
        authorization_sha256="5" * 64,
        target_state_sha256=first_latch.state_sha256,
        robot_stationary=True,
        safety_reset=True,
        now_ns=7,
        persisted_utc=UTC,
    )
    assert reset.last_consumed_reset_authorization_sha256 == "5" * 64
    watchdog.preflight_start(now_ns=8, persisted_utc=UTC)
    watchdog.preflight_pass(now_ns=9, persisted_utc=UTC)
    watchdog.arm(arm_binding(), now_ns=10, persisted_utc=UTC)
    watchdog.begin_execution("attempt-1", "lease-1", now_ns=11, persisted_utc=UTC)
    _, second_latch = watchdog.abort(
        "COLLISION", serious=False, kind="safety", now_ns=12, persisted_utc=UTC
    )
    assert second_latch.state_sha256 != first_latch.state_sha256
    with pytest.raises(RuntimeError, match="stale"):
        watchdog.reset_abort(
            authorization_sha256="5" * 64,
            target_state_sha256=first_latch.state_sha256,
            robot_stationary=True,
            safety_reset=True,
            now_ns=13,
            persisted_utc=UTC,
        )


def test_reset_requires_measured_stationary() -> None:
    watchdog = executing_machine()
    _, latch = watchdog.abort(
        "COLLISION", serious=False, kind="safety", now_ns=6, persisted_utc=UTC
    )
    with pytest.raises(RuntimeError, match="stationary"):
        watchdog.reset_abort(
            authorization_sha256="5" * 64,
            target_state_sha256=latch.state_sha256,
            robot_stationary=False,
            safety_reset=True,
            now_ns=7,
            persisted_utc=UTC,
        )


def test_persistence_failure_uses_zero_and_permanently_inhibits_ordinary_arm() -> None:
    watchdog = ready_machine()
    record = watchdog.persistence_failure(now_ns=4, persisted_utc=UTC)
    assert record.state == "PERSISTENCE_CORRUPT"
    assert watchdog.zero_requests == ["PERSISTENCE_CORRUPT"]
    with pytest.raises(RuntimeError):
        watchdog.arm(arm_binding(), now_ns=5, persisted_utc=UTC)


def test_watchdog_state_store_round_trips_canonical_hash_chain(tmp_path: Path) -> None:
    watchdog = ready_machine()
    records = []
    current = watchdog.current
    assert current is not None
    # ready_machine has only the current record in memory; build a fresh machine
    # to capture every transition for the durable chain.
    full = machine()
    records.append(full.self_test(now_ns=1, persisted_utc=UTC))
    records.append(full.preflight_start(now_ns=2, persisted_utc=UTC))
    records.append(full.preflight_pass(now_ns=3, persisted_utc=UTC))
    store = WatchdogStateStore(tmp_path, "go2-fixture")
    for record in records:
        store.append(record)
    assert store.reconstruct() == tuple(records)
    assert all(path.read_bytes() == path.read_bytes().strip() for path in store.directory.iterdir())


def test_watchdog_store_rejects_sequence_gap_before_writing(tmp_path: Path) -> None:
    watchdog = ready_machine()
    current = watchdog.current
    assert current is not None
    store = WatchdogStateStore(tmp_path, "go2-fixture")
    with pytest.raises(RuntimeError, match="next durable sequence"):
        store.append(current)


def test_watchdog_store_detects_tamper_and_unknown_keys(tmp_path: Path) -> None:
    watchdog = machine()
    record = watchdog.self_test(now_ns=1, persisted_utc=UTC)
    store = WatchdogStateStore(tmp_path, "go2-fixture")
    path = store.append(record)
    data = json.loads(path.read_text(encoding="utf-8"))
    data["operator_override"] = True
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(RuntimeError, match="keys differ"):
        store.reconstruct()


def test_watchdog_store_rejects_symlink_entries(tmp_path: Path) -> None:
    store = WatchdogStateStore(tmp_path, "go2-fixture")
    (store.directory / "bad-link").symlink_to(tmp_path)
    with pytest.raises(RuntimeError, match="symlink"):
        store.reconstruct()


def test_watchdog_schema_has_exact_record_fields() -> None:
    schema = json.loads(
        (Path(__file__).resolve().parents[4] / "schemas/p8/watchdog_state.schema.json").read_text(
            encoding="utf-8"
        )
    )
    assert schema["additionalProperties"] is False
    assert set(schema["required"]) == set(schema["properties"])


@pytest.mark.parametrize(
    ("field", "value", "message"),
    [
        ("schema_version", "wrong", "schema version"),
        ("robot_id", "", "identity"),
        ("state", "UNKNOWN", "unknown watchdog state"),
        ("transform_sha256", "bad", "required heads"),
        ("active_authorization_sha256", "bad", "optional hash"),
        ("state_sha256", "0" * 64, "detached hash"),
        ("previous_state_sha256", "1" * 64, "genesis"),
        ("state_sequence", 1, "non-genesis"),
    ],
)
def test_watchdog_record_verifier_rejects_each_integrity_class(
    field: str, value: object, message: str
) -> None:
    record = machine().self_test(now_ns=1, persisted_utc=UTC)
    mutated = replace(record, **{field: value})
    if field != "state_sha256":
        from calibagent.hardware.go2.canonical import semantic_sha256

        mutated = replace(
            mutated,
            state_sha256=semantic_sha256(mutated, exclude_fields=frozenset({"state_sha256"})),
        )
    with pytest.raises(ValueError, match=message):
        mutated.verify()


def test_watchdog_additional_fail_closed_branches(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="robot_id"):
        WatchdogStateMachine(
            robot_id="",
            boot_id="boot",
            transform_id="identity",
            transform_sha256="0" * 64,
        )
    with pytest.raises(ValueError, match="transform"):
        WatchdogStateMachine(
            robot_id="robot",
            boot_id="boot",
            transform_id="identity",
            transform_sha256="bad",
        )
    bad_binding = replace(arm_binding(), authorization_sha256="bad")
    with pytest.raises(ValueError, match="hashes"):
        bad_binding.verify(0)
    expired = replace(arm_binding(), lease_deadline_ns=0)
    with pytest.raises(ValueError, match="expired"):
        expired.verify(0)
    once = machine()
    once.self_test(now_ns=1, persisted_utc=UTC)
    with pytest.raises(RuntimeError, match="only once"):
        once.self_test(now_ns=2, persisted_utc=UTC)
    prior = machine().self_test(now_ns=1, persisted_utc=UTC)
    wrong_robot = replace(prior, robot_id="other", state_sha256="0" * 64)
    from calibagent.hardware.go2.canonical import semantic_sha256

    wrong_robot = replace(
        wrong_robot,
        state_sha256=semantic_sha256(wrong_robot, exclude_fields=frozenset({"state_sha256"})),
    )
    assert machine(boot_id="new").self_test(
        now_ns=2, persisted_utc=UTC, prior=wrong_robot
    ).state == "PERSISTENCE_CORRUPT"
    armed = ready_machine()
    armed.arm(arm_binding(), now_ns=4, persisted_utc=UTC)
    with pytest.raises(RuntimeError, match="differs"):
        armed.begin_execution("wrong", "lease-1", now_ns=5, persisted_utc=UTC)
    running = executing_machine()
    with pytest.raises(ValueError, match="safety vocabulary"):
        running.abort("UNKNOWN", serious=False, kind="safety", now_ns=6, persisted_utc=UTC)
    with pytest.raises(ValueError, match="technical abort"):
        running.abort("REFERENCE_STALE", serious=True, kind="technical", now_ns=6, persisted_utc=UTC)
    fresh = machine()
    with pytest.raises(RuntimeError, match="ordinary abort"):
        fresh.abort("REFERENCE_STALE", serious=False, kind="technical", now_ns=1, persisted_utc=UTC)
    reset_target = executing_machine()
    _, latch = reset_target.abort(
        "REFERENCE_STALE", serious=False, kind="technical", now_ns=6, persisted_utc=UTC
    )
    with pytest.raises(ValueError, match="malformed"):
        reset_target.reset_abort(
            authorization_sha256="bad",
            target_state_sha256=latch.state_sha256,
            robot_stationary=True,
            safety_reset=False,
            now_ns=7,
            persisted_utc=UTC,
        )
    for robot_id in ("", "a/b", "."):
        with pytest.raises(ValueError, match="safe path"):
            WatchdogStateStore(tmp_path, robot_id)
