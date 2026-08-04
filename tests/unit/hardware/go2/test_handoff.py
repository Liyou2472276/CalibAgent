from __future__ import annotations

import pytest

from calibagent.hardware.go2.contracts import AttemptIdentity, ScientificUnitResult
from calibagent.hardware.go2.handoff import (
    AttemptSelection,
    HandoffIntegrityError,
    MonitorOutcome,
    PairedMetric,
    attempt_selection_sha256,
    derive_shift_detection,
    paired_method_differences,
    require_planned_outcomes,
    select_attempts,
    selection_rows,
    validate_handoff_cardinality,
    write_deterministic_jsonl,
)
from calibagent.hardware.go2.schedule import generate_nav_schedule, generate_shift_schedule

SHA = "a" * 64


def identity(index: int, *, role="PRIMARY", retry=None) -> AttemptIdentity:
    return AttemptIdentity(
        dataset_role="TEST_FIXTURE",
        attempt_role=role,
        run_id="run",
        session_id="NAV/run/block",
        block_id="block",
        method_id="B8_full",
        scientific_unit_id="NAV/run/block/B8_full/CAL/001",
        unit_type="nav_calibration",
        attempt_uid=f"attempt-{index}",
        attempt_index=index,
        retry_of_attempt_uid=retry,
        shift_id="NOT_APPLICABLE",
        map_id="NOT_APPLICABLE",
    )


def result(
    attempt_identity,
    *,
    complete,
    retry_permitted,
    selected,
    outcome="MEASURED",
) -> ScientificUnitResult:
    return ScientificUnitResult(
        identity=attempt_identity,
        physical_commit_event_sha256=SHA,
        physical_status="complete" if complete else "technical_abort",
        physical_terminal_reason="OK" if complete else "STORAGE_IO_FAILURE",
        status="complete" if complete else "technical_abort",
        terminal_reason="OK" if complete else "STORAGE_IO_FAILURE",
        technical_failure_code=None if complete else "STORAGE_IO_FAILURE",
        observation_sha256=SHA if complete else None,
        observation_available=complete,
        observation_valid=True if complete else None,
        prediction_available=complete,
        scientific_valid=complete,
        primary_invalid_reason=None if complete else "MEASUREMENT_WINDOW_UNAVAILABLE",
        invalid_reason_codes=() if complete else ("MEASUREMENT_WINDOW_UNAVAILABLE",),
        planner_decision_path=None,
        planner_decision_sha256=None,
        method_state_before_path="method/before.json",
        method_state_before_sha256=SHA,
        method_state_after_path="method/after.json",
        method_state_after_sha256=SHA,
        shift_state_before_path=None,
        shift_state_before_sha256=None,
        shift_state_after_path=None,
        shift_state_after_sha256=None,
        nominal_restore_reference_before_path=None,
        nominal_restore_reference_before_sha256=None,
        nominal_restore_reference_after_path=None,
        nominal_restore_reference_after_sha256=None,
        transition_trace_path="trace.json",
        transition_trace_sha256=SHA,
        update_enabled=True,
        model_update_applied=complete,
        posterior_transition_kind="MODEL_UPDATE" if complete else "NONE",
        posterior_transition_factor=None,
        posterior_before_sha256=SHA,
        posterior_after_sha256=SHA,
        posterior_before_version=0,
        posterior_after_version=1 if complete else 0,
        scientific_outcome=outcome,
        protocol_complete=complete,
        retry_permitted=retry_permitted,
        selected_for_export=selected,
        committed_monotonic_ns=attempt_identity.attempt_index,
    )


def test_attempt_selection_uses_first_protocol_complete_commit_not_metric_outcome() -> None:
    failed = result(identity(1), complete=False, retry_permitted=True, selected=False)
    complete = result(
        identity(2, role="RERUN_TECH", retry="attempt-1"),
        complete=True,
        retry_permitted=False,
        selected=True,
        outcome="VERY_BAD_RMSE_BUT_PROTOCOL_COMPLETE",
    )

    rows = select_attempts((failed, complete))

    assert [row.selected_for_export for row in rows] == [False, True]
    assert rows[0].exclusion_reason == "SUPERSEDED_TECHNICAL_ATTEMPT"
    assert attempt_selection_sha256(rows) == attempt_selection_sha256(tuple(reversed(rows)))


@pytest.mark.parametrize(
    "bad_results",
    [
        lambda: (
            result(identity(1), complete=False, retry_permitted=False, selected=False),
            result(identity(2, role="RERUN_TECH", retry="attempt-1"), complete=True, retry_permitted=False, selected=True),
        ),
        lambda: (result(identity(1, role="RERUN_TECH"), complete=True, retry_permitted=False, selected=True),),
        lambda: (
            result(identity(1), complete=True, retry_permitted=False, selected=True),
            result(identity(2, role="RERUN_TECH", retry="attempt-1"), complete=True, retry_permitted=False, selected=True),
        ),
    ],
)
def test_attempt_selection_rejects_ineligible_root_or_post_complete_retries(bad_results) -> None:
    with pytest.raises(HandoffIntegrityError):
        select_attempts(bad_results())


def test_deterministic_jsonl_export_has_stable_sort_and_bytes(tmp_path) -> None:
    rows = select_attempts(
        (
            result(identity(1), complete=False, retry_permitted=True, selected=False),
            result(identity(2, role="RERUN_TECH", retry="attempt-1"), complete=True, retry_permitted=False, selected=True),
        )
    )
    mappings = selection_rows(rows)
    first = tmp_path / "first.jsonl"
    second = tmp_path / "second.jsonl"
    def key(row):
        return row["scientific_unit_id"], row["attempt_index"]

    first_hash = write_deterministic_jsonl(first, mappings, sort_key=key)
    second_hash = write_deterministic_jsonl(second, tuple(reversed(mappings)), sort_key=key)

    assert first_hash == second_hash
    assert first.read_bytes() == second.read_bytes()


@pytest.mark.parametrize("role", ["DEV", "CONFIRM"])
def test_handoff_cardinality_preserves_initial_and_conditional_sentinel_counts(role) -> None:
    nav = generate_nav_schedule(
        dataset_role=role,
        run_id=f"RUN-{role}",
        robot_id="go2",
        schedule_seed=1,
        maximum_context_returns=2,
    )
    shift = generate_shift_schedule(
        dataset_role=role,
        run_id=f"RUN-{role}",
        robot_id="go2",
        schedule_seed=2,
        maximum_verification_sets=3,
        maximum_context_returns=2,
        maximum_changeover_attempts=2,
    )
    initial = 120 if role == "DEV" else 480

    cardinality = validate_handoff_cardinality(
        nav,
        shift,
        activated_conditional_sentinel_sets=3,
        actual_restore_sentinel_units=initial + 6,
        actual_restore_sentinel_attempts=initial + 8,
    )

    assert cardinality.actual_restore_sentinel_units == initial + 6
    with pytest.raises(HandoffIntegrityError, match="sentinel units"):
        validate_handoff_cardinality(
            nav,
            shift,
            activated_conditional_sentinel_sets=3,
            actual_restore_sentinel_units=initial,
            actual_restore_sentinel_attempts=initial,
        )


def outcomes(*, pre_alarm=False, invalid_pre=False, invalid_post=None, alarm_at=None):
    rows = []
    for index in range(1, 10):
        available = not (invalid_pre and index == 2) and index != invalid_post
        valid = True if available else None
        alarm = (pre_alarm and index == 4) or index == alarm_at
        rows.append(MonitorOutcome(index, available, valid, alarm))
    return tuple(rows)


@pytest.mark.parametrize(
    ("rows", "branch", "detected", "delay"),
    [
        (outcomes(pre_alarm=True), "PRE_ALARM", False, 6),
        (outcomes(invalid_pre=True), "INVALID_PRE_EVIDENCE", False, 6),
        (outcomes(invalid_post=5, alarm_at=6), "INVALID_POST_PREFIX", False, 6),
        (outcomes(), "MISS", False, 6),
        (outcomes(alarm_at=5), "DETECTED", True, 1),
        (outcomes(alarm_at=9), "DETECTED", True, 5),
    ],
)
def test_shift_detection_five_frozen_branches(rows, branch, detected, delay) -> None:
    endpoint = derive_shift_detection(rows)
    assert (endpoint.branch, endpoint.detected, endpoint.detection_delay_trials) == (
        branch,
        detected,
        delay,
    )


def test_shift_detection_and_paired_metrics_reject_missing_duplicate_or_nonfinite() -> None:
    with pytest.raises(HandoffIntegrityError, match="nine"):
        derive_shift_detection(outcomes()[:-1])
    with pytest.raises(ValueError, match="cannot claim"):
        MonitorOutcome(1, False, True, False)
    rows = (
        PairedMetric("b2", "full", 0.1),
        PairedMetric("b1", "passive", 0.4),
        PairedMetric("b1", "full", 0.2),
        PairedMetric("b2", "passive", 0.3),
    )
    assert paired_method_differences(
        rows, left_method_id="full", right_method_id="passive"
    ) == (("b1", -0.2), ("b2", -0.19999999999999998))
    with pytest.raises(HandoffIntegrityError, match="duplicated"):
        paired_method_differences(
            (*rows, PairedMetric("b2", "full", 0.2)),
            left_method_id="full",
            right_method_id="passive",
        )


def test_required_planned_outcomes_detect_missing_and_extra() -> None:
    schedule = generate_nav_schedule(
        dataset_role="DEV",
        run_id="run",
        robot_id="go2",
        schedule_seed=1,
        maximum_context_returns=1,
    )
    planned = [unit for row in schedule for unit in row.planned_unit_ids]
    selections = tuple(
        AttemptSelection(unit, f"attempt-{index}", 1, True, False, "OK", True, None)
        for index, unit in enumerate(planned)
    )
    require_planned_outcomes(schedule, selections)
    with pytest.raises(HandoffIntegrityError, match="mismatch"):
        require_planned_outcomes(schedule, selections[:-1])
