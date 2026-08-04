from __future__ import annotations

from dataclasses import replace

import numpy as np
import pytest

from calibagent.backends.go2_ros import Go2BackendConfig, Go2RosBackend
from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.clock import FakeMonotonicClock
from calibagent.hardware.go2.contracts import (
    ArmAuthorization,
    FrozenAttemptPlanning,
    PreflightRequest,
    SafetyFault,
    StartPoseGateResult,
)
from calibagent.hardware.go2.fake import (
    FakeGo2CommandDriver,
    FakeIndependentReferenceReader,
    FakeP8Journal,
    FakeP8Recorder,
    FakeP8SafetyPort,
    FakeSnapshotReader,
    FakeWatchdogClient,
)
from calibagent.hardware.go2.trial_executor import PHYSICAL_PHASE_TRACE
from calibagent.interfaces.types import RobotContext, TrialPolicy, VelocityCommand
from calibagent.measurement.pipeline import MeasurementPipeline

SHA = "a" * 64
COMMIT = "b" * 40


def _environment(attempt_identity, rich_state_factory):
    clock = FakeMonotonicClock(initial_ns=60_002_200)
    states = [rich_state_factory(index) for index in range(400)]
    snapshot = FakeSnapshotReader(states)
    reference = FakeIndependentReferenceReader([state.reference for state in states])
    context = RobotContext("flat", 0.0, 0.9, "trot", attempt_identity.session_id)
    config = Go2BackendConfig(
        expected_context=context,
        trial_policy=TrialPolicy(),
        command_lease_ns=100_000_000,
        maximum_start_pose_gate_age_ns=200_000_000,
        stationary_speed_limit_mps=0.03,
        source_commit=COMMIT,
        release_manifest_sha256=SHA,
        resolved_config_sha256=SHA,
        schedule_sha256=SHA,
        reference_extrinsic_path="configs/hardware/go2/reference_extrinsic.yaml",
        reference_extrinsic_sha256=SHA,
        required_transform_id="identity",
        required_transform_sha256=SHA,
    )
    dependencies = {
        "driver": FakeGo2CommandDriver(boot_id="boot-1", transform_scale=2.0),
        "snapshot_reader": snapshot,
        "reference_reader": reference,
        "recorder": FakeP8Recorder(),
        "journal": FakeP8Journal(),
        "safety_filter": FakeP8SafetyPort(),
        "watchdog": FakeWatchdogClient(boot_id="boot-1", transform_sha256=SHA),
        "clock": clock,
        "config": config,
    }
    backend = Go2RosBackend(**dependencies)
    backend.reset(context)
    return backend, dependencies, context


@pytest.mark.parametrize(
    ("field", "value", "message"),
    [
        ("command_lease_ns", 0, "lease"),
        ("stationary_speed_limit_mps", 0.0, "stationary"),
        ("precheck_min_s", 0.49, "precheck"),
        ("source_commit", "short", "source commit"),
        ("schedule_sha256", "bad", "SHA-256"),
        ("required_transform_id", "", "cannot be empty"),
    ],
)
def test_backend_config_rejects_unfrozen_runtime_values(field, value, message) -> None:
    context = RobotContext("flat", 0.0, 0.9, "trot", "session")
    values = {
        "expected_context": context,
        "trial_policy": TrialPolicy(),
        "command_lease_ns": 100_000_000,
        "maximum_start_pose_gate_age_ns": 1_000_000_000,
        "stationary_speed_limit_mps": 0.03,
        "source_commit": COMMIT,
        "release_manifest_sha256": SHA,
        "resolved_config_sha256": SHA,
        "schedule_sha256": SHA,
        "reference_extrinsic_path": "extrinsic.yaml",
        "reference_extrinsic_sha256": SHA,
        "required_transform_id": "identity",
        "required_transform_sha256": SHA,
        "precheck_min_s": 0.5,
    }
    values[field] = value
    with pytest.raises(ValueError, match=message):
        Go2BackendConfig(**values)


def _gate_and_planning(identity, now_ns: int):
    gate = StartPoseGateResult(
        identity=identity,
        pose_role="calibration",
        map_id="NOT_APPLICABLE",
        reference_cut_monotonic_ns=now_ns,
        expected_pose_se2=(0.0, 0.0, 0.0),
        measured_pose_se2=(0.0, 0.0, 0.0),
        position_error_m=0.0,
        yaw_error_rad=0.0,
        maximum_position_error_m=0.1,
        maximum_yaw_error_rad=0.1,
        stationary_window_s=1.0,
        maximum_stationary_speed_mps=0.03,
        measured_maximum_speed_mps=0.0,
        passed=True,
        reason_codes=(),
    )
    planning = FrozenAttemptPlanning(
        planning_kind="FIXED_TRIAL",
        safety_state_path="safety_states/state.json",
        safety_state_sha256=SHA,
        safety_boot_id="boot-1",
        safety_cut_monotonic_ns=now_ns,
        equivalent_motion_s=3.4,
        proposal_sha256=SHA,
        planner_history_before_sha256=SHA,
        command_preauthorization_path="preauthorization/command.json",
        command_preauthorization_sha256=SHA,
        planner_decision_candidate_sha256=None,
    )
    return gate, planning


def _prepare_and_arm(backend, dependencies, identity, context):
    gate, planning = _gate_and_planning(identity, dependencies["clock"].now_ns())
    prepared = backend.prepare_attempt(identity, context, gate, planning)
    prepared_sha = semantic_sha256(prepared)
    config = dependencies["config"]
    request = PreflightRequest(
        identity=identity,
        context=context,
        prepared_attempt_sha256=prepared_sha,
        source_commit=config.source_commit,
        release_manifest_sha256=config.release_manifest_sha256,
        resolved_config_sha256=config.resolved_config_sha256,
        schedule_sha256=config.schedule_sha256,
        reference_extrinsic_path=config.reference_extrinsic_path,
        reference_extrinsic_sha256=config.reference_extrinsic_sha256,
        required_transform_id=config.required_transform_id,
        required_transform_sha256=config.required_transform_sha256,
        requested_monotonic_ns=dependencies["clock"].now_ns(),
    )
    report = backend.preflight(request)
    assert report.ready
    authorization = ArmAuthorization(
        authorization_id="authorization-1",
        scope_authorization_sha256=SHA,
        identity=identity,
        prepared_attempt_sha256=prepared_sha,
        preflight_report_sha256=semantic_sha256(report),
        watchdog_receipt_sha256=report.watchdog_receipt_sha256,
        start_pose_gate_result_sha256=prepared.start_pose_gate_result_sha256 or "",
        attempt_gate_receipt_sha256=SHA,
        issued_monotonic_ns=dependencies["clock"].now_ns(),
        expires_monotonic_ns=dependencies["clock"].now_ns() + 10_000_000_000,
    )
    lease = backend.arm(authorization, identity)
    return prepared, lease


def test_fake_full_trial_is_measure_only_and_keeps_r1_out_of_model_input(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    backend.bind_prepared_attempt(prepared, lease)

    raw = backend.execute_trial(VelocityCommand(0.1, -0.02, 0.03, 2.0), TrialPolicy())

    assert raw.timestamps.shape[0] == raw.pose_se2.shape[0] == raw.command.shape[0]
    assert 95 <= raw.timestamps.shape[0] <= 101
    assert np.all(raw.command == np.asarray([0.1, -0.02, 0.03]))
    measure_receipts = [
        receipt
        for receipt in dependencies["driver"].receipts
        if receipt.logical_command == pytest.approx((0.1, -0.02, 0.03))
    ]
    assert measure_receipts
    assert measure_receipts[-1].post_transform_command == pytest.approx((0.2, -0.04, 0.06))
    assert tuple(raw.metadata["physical_phase_trace"]) == PHYSICAL_PHASE_TRACE
    assert dependencies["recorder"].attempts[0].finalize_count == 1
    assert dependencies["watchdog"].state == "DISARMED"
    assert dependencies["driver"].zero_publish_count >= 2
    observation = MeasurementPipeline().process(raw)
    assert observation.valid
    assert observation.command.as_array() == pytest.approx((0.1, -0.02, 0.03))
    assert observation.mean_velocity == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)


@pytest.mark.parametrize("publish_call", [1, 31, 71, 171])
def test_fault_at_every_motion_phase_zeroes_and_finalizes_once(
    publish_call, attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    backend.bind_prepared_attempt(prepared, lease)
    dependencies["driver"].fail_publish_calls[publish_call] = SafetyFault(
        "WIRE_COMMAND_OUT_OF_ENVELOPE", serious=False
    )

    with pytest.raises(SafetyFault) as caught:
        backend.execute_trial(VelocityCommand(0.1, 0.0, 0.0, 2.0), TrialPolicy())

    assert caught.value.physical_commit.result.status == "safety_abort"
    assert dependencies["recorder"].attempts[0].finalize_count == 1
    assert dependencies["watchdog"].state == "SAFETY_ABORT_LATCHED"
    assert dependencies["driver"].zero_publish_count >= 2


def test_invalid_policy_after_arm_still_zeroes_and_terminalizes(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    backend.bind_prepared_attempt(prepared, lease)

    with pytest.raises(ValueError, match="frozen trial policy") as caught:
        backend.execute_trial(
            VelocityCommand(0.1, 0.0, 0.0, 2.0),
            replace(TrialPolicy(), sample_rate_hz=100.0),
        )

    assert caught.value.physical_commit.result.terminal_reason == (
        "UNCLASSIFIED_INTERNAL_FAULT"
    )
    assert dependencies["recorder"].attempts[0].finalize_count == 1
    assert dependencies["watchdog"].state == "TECH_ABORT_DISARMED"


def test_reset_never_clears_external_abort_latch(attempt_identity, rich_state_factory) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    dependencies["watchdog"].state = "SAFETY_ABORT_LATCHED"

    with pytest.raises(RuntimeError, match="explicit reset authorization"):
        backend.reset(context)

    assert dependencies["watchdog"].state == "SAFETY_ABORT_LATCHED"


def test_emergency_stop_is_reentrant_and_independent_of_recorder(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, _ = _environment(attempt_identity, rich_state_factory)
    dependencies["recorder"].ready = False

    backend.emergency_stop("PHYSICAL_ESTOP")
    backend.emergency_stop("PHYSICAL_ESTOP")

    assert dependencies["watchdog"].state == "SAFETY_ABORT_LATCHED"
    assert dependencies["driver"].safe_mode_count == 2
    assert dependencies["driver"].zero_publish_count >= 4


def test_get_state_uses_fresh_snapshot_not_cached_value(attempt_identity, rich_state_factory) -> None:
    backend, dependencies, _ = _environment(attempt_identity, rich_state_factory)
    state = backend.get_state()
    dependencies["snapshot_reader"].states[-1] = replace(
        dependencies["snapshot_reader"].states[-1], reason_codes=("REFERENCE_STALE",)
    )
    dependencies["clock"].set_ns(dependencies["snapshot_reader"].states[-1].cut_monotonic_ns)
    stale = backend.get_state()

    assert state.localization_valid
    assert not stale.localization_valid


@pytest.mark.parametrize("reset_index", range(100))
def test_reset_zero_lane_is_repeatable_without_granting_motion(
    reset_index, attempt_identity, rich_state_factory
) -> None:
    del reset_index
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    before = len(dependencies["watchdog"].arm_leases)

    backend.reset(context)

    assert dependencies["driver"].receipts[-1].transmitted_command == (0.0, 0.0, 0.0)
    assert len(dependencies["watchdog"].arm_leases) == before
    assert dependencies["watchdog"].state == "DISARMED"


def test_precheck_failure_stays_before_attempt_boundary(attempt_identity, rich_state_factory) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    gate, planning = _gate_and_planning(attempt_identity, dependencies["clock"].now_ns())
    dependencies["safety_filter"].reject_monitor_calls[2] = ("REFERENCE_STALE",)

    with pytest.raises(SafetyFault, match="REFERENCE_STALE"):
        backend.prepare_attempt(attempt_identity, context, gate, planning)

    assert dependencies["journal"].reservations == []
    assert dependencies["recorder"].attempts == []
    assert dependencies["watchdog"].state == "DISARMED"


def test_preflight_failure_after_boundary_is_abandoned_once(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    gate, planning = _gate_and_planning(attempt_identity, dependencies["clock"].now_ns())
    prepared = backend.prepare_attempt(attempt_identity, context, gate, planning)
    dependencies["driver"].ready = False
    config = dependencies["config"]
    request = PreflightRequest(
        attempt_identity,
        context,
        semantic_sha256(prepared),
        config.source_commit,
        config.release_manifest_sha256,
        config.resolved_config_sha256,
        config.schedule_sha256,
        config.reference_extrinsic_path,
        config.reference_extrinsic_sha256,
        config.required_transform_id,
        config.required_transform_sha256,
        dependencies["clock"].now_ns(),
    )
    report = backend.preflight(request)
    assert not report.ready

    first = backend.abandon_prepared_attempt(
        prepared,
        reason="DRIVER_NOT_READY",
        kind="technical",
        technical_failure_code="DRIVER_NOT_READY",
    )
    second = backend.abandon_prepared_attempt(
        prepared,
        reason="DRIVER_NOT_READY",
        kind="technical",
        technical_failure_code="DRIVER_NOT_READY",
    )
    assert first == second
    assert first.result.status == "pre_measure_abort"
    assert dependencies["recorder"].attempts[0].finalize_count == 1


@pytest.mark.parametrize(
    ("kind", "reason", "technical_code", "status"),
    [
        ("operator_cancel", "OPERATOR_CANCELLED", None, "pre_measure_abort"),
        ("internal_fault", "UNCLASSIFIED_INTERNAL_FAULT", None, "pre_measure_abort"),
        ("safety", "WORKSPACE_LIMIT", None, "safety_abort"),
    ],
)
def test_prepared_abandon_preserves_frozen_terminal_classification(
    kind, reason, technical_code, status, attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    gate, planning = _gate_and_planning(attempt_identity, dependencies["clock"].now_ns())
    prepared = backend.prepare_attempt(attempt_identity, context, gate, planning)

    physical = backend.abandon_prepared_attempt(
        prepared,
        reason=reason,
        kind=kind,
        technical_failure_code=technical_code,
    )

    assert physical.result.status == status
    assert physical.result.terminal_reason == reason
    assert physical.result.technical_failure_code == technical_code


@pytest.mark.parametrize(
    ("kind", "reason", "technical_code"),
    [
        ("operator_cancel", "wrong", None),
        ("operator_cancel", "OPERATOR_CANCELLED", "fake"),
        ("internal_fault", "DRIVER_NOT_READY", None),
        ("technical", "DRIVER_NOT_READY", "RECORDER_NOT_READY"),
    ],
)
def test_prepared_abandon_rejects_terminal_reclassification(
    kind, reason, technical_code, attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    gate, planning = _gate_and_planning(attempt_identity, dependencies["clock"].now_ns())
    prepared = backend.prepare_attempt(attempt_identity, context, gate, planning)

    with pytest.raises(ValueError):
        backend.abandon_prepared_attempt(
            prepared,
            reason=reason,
            kind=kind,
            technical_failure_code=technical_code,
        )


def test_finalize_failure_is_not_retried_or_allowed_to_skip_zero(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    backend.bind_prepared_attempt(prepared, lease)
    dependencies["recorder"].attempts[0].finalize_error = RuntimeError("finalize failed")

    with pytest.raises(RuntimeError, match="finalize failed"):
        backend.execute_trial(VelocityCommand(0.1, 0.0, 0.0, 2.0), TrialPolicy())

    assert dependencies["recorder"].attempts[0].finalize_count == 1
    assert dependencies["watchdog"].state in {"DISARMED", "TECH_ABORT_DISARMED"}
    assert dependencies["driver"].receipts[-1].transmitted_command == (0.0, 0.0, 0.0)
