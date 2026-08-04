"""Fail-closed P8 Go2 execution backend over injected hardware ports.

The module intentionally contains no ROS or vendor-SDK imports.  Those adapters
implement the typed ports; this class owns attempt binding, absolute scheduling,
logical-safety evaluation, physical finalization, and emergency ordering.
"""

from __future__ import annotations

import math
import re
from contextlib import suppress
from dataclasses import asdict, dataclass, replace
from typing import Literal, Protocol, cast

import numpy as np

from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.command_path import trial_remaining_equivalent_motion_s
from calibagent.hardware.go2.contracts import (
    ArmAuthorization,
    ArmLease,
    AttemptIdentity,
    AttemptRecorder,
    AttemptResult,
    CommandIntent,
    CommandProposal,
    CommandReceipt,
    CommandSession,
    ExperimentEvent,
    FrozenAttemptPlanning,
    Go2CommandDriver,
    IndependentReferenceReader,
    JournalCommitRef,
    LogicalSafetyDecision,
    MonotonicClock,
    P8Journal,
    P8Recorder,
    P8SafetyPort,
    P8Sample,
    PhysicalAttemptCommit,
    PreflightReport,
    PreflightRequest,
    PreparedAttempt,
    RichRobotState,
    RunLevelEvent,
    SafetyFault,
    SensorSnapshotReader,
    StartPoseGateResult,
    TechnicalFault,
    WatchdogClient,
    WatchdogPreflightRequest,
    ZeroReceipt,
)
from calibagent.hardware.go2.trial_executor import (
    absolute_profile,
    phase_command_scale,
    validate_frozen_policy,
)
from calibagent.interfaces.types import (
    RawTrialData,
    RobotContext,
    RobotState,
    TrialPolicy,
    VelocityCommand,
)

SHA256_PATTERN = re.compile(r"^[0-9a-f]{64}$")
SOURCE_COMMIT_PATTERN = re.compile(r"^[0-9a-f]{40}$")


@dataclass(frozen=True)
class Go2BackendConfig:
    """Resolved, hash-bound subset needed by the execution boundary."""

    expected_context: RobotContext
    trial_policy: TrialPolicy
    command_lease_ns: int
    maximum_start_pose_gate_age_ns: int
    stationary_speed_limit_mps: float
    source_commit: str
    release_manifest_sha256: str
    resolved_config_sha256: str
    schedule_sha256: str
    reference_extrinsic_path: str
    reference_extrinsic_sha256: str
    required_transform_id: str
    required_transform_sha256: str
    precheck_min_s: float = 0.5

    def __post_init__(self) -> None:
        validate_frozen_policy(self.trial_policy, self.trial_policy)
        if self.command_lease_ns <= 0 or self.maximum_start_pose_gate_age_ns <= 0:
            raise ValueError("backend lease and start-pose ages must be positive")
        if not math.isfinite(self.stationary_speed_limit_mps) or (
            self.stationary_speed_limit_mps <= 0.0
        ):
            raise ValueError("stationary speed limit must be finite and positive")
        if not math.isfinite(self.precheck_min_s) or self.precheck_min_s < 0.5:
            raise ValueError("P8 precheck must last at least 0.5 seconds")
        if SOURCE_COMMIT_PATTERN.fullmatch(self.source_commit) is None:
            raise ValueError("source commit must be a full 40-hex commit")
        hashes = (
            self.release_manifest_sha256,
            self.resolved_config_sha256,
            self.schedule_sha256,
            self.reference_extrinsic_sha256,
            self.required_transform_sha256,
        )
        if any(SHA256_PATTERN.fullmatch(value) is None for value in hashes):
            raise ValueError("backend frozen references must use full lower-case SHA-256")
        if not self.reference_extrinsic_path or not self.required_transform_id:
            raise ValueError("backend frozen path and transform ID cannot be empty")


@dataclass
class _PreparedHandle:
    prepared: PreparedAttempt
    prepared_sha256: str
    context: RobotContext
    recorder: AttemptRecorder
    state: Literal["PREPARED", "BOUND", "CONSUMED", "ABANDONED", "FINALIZED"] = "PREPARED"
    lease: ArmLease | None = None
    finalized_signature: tuple[str, str, str | None, bool] | None = None
    physical_commit: PhysicalAttemptCommit | None = None
    finalize_attempted: bool = False


def _zero_is_confirmed(receipt: ZeroReceipt) -> bool:
    return receipt.zero_confirmed and receipt.robot_stationary


def _velocity_tuple(command: VelocityCommand) -> tuple[float, float, float]:
    return command.vx, command.vy, command.wz


def _scaled_command(command: VelocityCommand, scale: float) -> VelocityCommand:
    return VelocityCommand(
        command.vx * scale,
        command.vy * scale,
        command.wz * scale,
        command.duration_s,
        command.frame,
    )


def _yaw_error(left: float, right: float) -> float:
    return abs((left - right + math.pi) % (2.0 * math.pi) - math.pi)


def _require_logical_acceptance(decision: LogicalSafetyDecision) -> VelocityCommand:
    if not decision.accepted or decision.safe_command is None:
        reason = decision.reason_codes[0] if decision.reason_codes else "LOGICAL_SAFETY_REJECTED"
        raise SafetyFault(reason, serious=False)
    return decision.safe_command


def _attach_physical_commit(error: BaseException, physical: PhysicalAttemptCommit) -> None:
    cast(_PhysicalCommitCarrier, error).physical_commit = physical


class _PhysicalCommitCarrier(Protocol):
    physical_commit: PhysicalAttemptCommit


class _SecondaryErrorCarrier(Protocol):
    secondary_stop_error: BaseException
    secondary_terminalization_error: BaseException


class Go2RosBackend:
    """P8 attempt executor; starts UNBOUND and never owns an `armed` boolean."""

    def __init__(
        self,
        driver: Go2CommandDriver,
        snapshot_reader: SensorSnapshotReader,
        reference_reader: IndependentReferenceReader,
        recorder: P8Recorder,
        journal: P8Journal,
        safety_filter: P8SafetyPort,
        watchdog: WatchdogClient,
        clock: MonotonicClock,
        config: Go2BackendConfig,
    ) -> None:
        self.driver = driver
        self.snapshot_reader = snapshot_reader
        self.reference_reader = reference_reader
        self.recorder = recorder
        self.journal = journal
        self.safety_filter = safety_filter
        self.watchdog = watchdog
        self.clock = clock
        self.config = config
        self._context: RobotContext | None = None
        self._handles: dict[str, _PreparedHandle] = {}
        self._reports: dict[str, PreflightReport] = {}
        self._bound: _PreparedHandle | None = None
        self._active_session: _Go2CommandSession | None = None
        self._heartbeat_sequence = 0
        self.initial_watchdog_status = self.watchdog.readiness(self.clock.now_ns())
        self._heartbeat(None, None)

    def _heartbeat(self, command_sequence: int | None, lease_deadline_ns: int | None) -> None:
        self._heartbeat_sequence += 1
        self.watchdog.heartbeat(
            self._heartbeat_sequence,
            command_sequence=command_sequence,
            lease_deadline_ns=lease_deadline_ns,
        )

    def _event(
        self,
        identity: AttemptIdentity,
        event_type: str,
        phase: str,
        payload: dict[str, str | int | float | bool | None],
    ) -> ExperimentEvent:
        return ExperimentEvent(identity, event_type, phase, None, self.clock.now_ns(), payload)

    def _record_event(
        self,
        handle: _PreparedHandle,
        event_type: str,
        phase: str,
        payload: dict[str, str | int | float | bool | None] | None = None,
    ) -> JournalCommitRef:
        event = self._event(handle.prepared.identity, event_type, phase, payload or {})
        handle.recorder.mark(event)
        return self.journal.append_and_fsync(event)

    def _require_context(self, context: RobotContext) -> None:
        if context != self.config.expected_context:
            raise ValueError("RobotContext differs from the frozen backend context")

    def _status_requires_explicit_reset(self, state: str) -> bool:
        return state in {"SAFETY_ABORT_LATCHED", "TECH_ABORT_DISARMED", "PERSISTENCE_CORRUPT"}

    def reset(self, context: RobotContext) -> None:
        zero = self.driver.publish_zero("RESET")
        if not zero.accepted or zero.transmitted_command != (0.0, 0.0, 0.0):
            raise SafetyFault("FINAL_ZERO_NOT_CONFIRMED", serious=True)
        status = self.watchdog.readiness(self.clock.now_ns())
        if self._status_requires_explicit_reset(status.state):
            raise RuntimeError("watchdog state requires explicit reset authorization")
        if status.state != "DISARMED" or not status.zero_confirmed or not status.robot_stationary:
            raise RuntimeError("reset requires zero-confirmed stationary DISARMED watchdog")
        self._require_context(context)
        cut = self.snapshot_reader.latest_cut(self.clock.now_ns())
        decision = self.safety_filter.monitor_state(cut)
        if not decision.accepted:
            raise SafetyFault(decision.reason_codes[0], serious=False)
        driver = self.driver.health(self.clock.now_ns())
        recorder = self.recorder.readiness()
        if not driver.ready or driver.publisher_count != 1 or not recorder.ready:
            raise TechnicalFault("RECORDER_NOT_READY" if not recorder.ready else "DRIVER_NOT_READY")
        if self._bound is not None or self._active_session is not None:
            raise RuntimeError("reset cannot discard an active local attempt binding")
        self._context = context
        self._heartbeat(None, None)
        event = RunLevelEvent(
            run_id=context.session_id,
            event_type="BACKEND_RESET_READY",
            source_timestamp_ns=None,
            monotonic_ns=self.clock.now_ns(),
            payload={"gait_id": context.gait_id, "terrain_id": context.terrain_id},
        )
        self.journal.append_and_fsync(event)

    def get_state(self) -> RobotState:
        now_ns = self.clock.now_ns()
        rich = self.snapshot_reader.latest_cut(now_ns)
        decision = self.safety_filter.monitor_state(rich)
        return RobotState(
            timestamp=now_ns * 1e-9,
            position_xy=rich.reference.pose_se2[:2],
            yaw=rich.reference.pose_se2[2],
            roll=rich.onboard.roll,
            pitch=rich.onboard.pitch,
            base_height=rich.onboard.base_height_m,
            velocity=rich.causal_reference_body_twist,
            battery_ratio=rich.onboard.battery_ratio,
            localization_valid=(
                decision.accepted
                and rich.causal_velocity_valid
                and not rich.reason_codes
                and math.isfinite(rich.clock_offset_ms)
                and rich.clock_sync_locked
            ),
        )

    def _precheck_deadlines(self) -> tuple[int, ...]:
        rate_hz = self.config.trial_policy.sample_rate_hz
        count_float = self.config.precheck_min_s * rate_hz
        count = round(count_float)
        if not math.isclose(count_float, count, rel_tol=0.0, abs_tol=1e-12):
            raise ValueError("precheck duration must contain an integer number of ticks")
        period_ns = round(1_000_000_000 / rate_hz)
        origin = self.clock.now_ns()
        return tuple(origin + (index + 1) * period_ns for index in range(count))

    def prepare_attempt(
        self,
        identity: AttemptIdentity,
        context: RobotContext,
        start_pose_gate: StartPoseGateResult,
        planning: FrozenAttemptPlanning,
    ) -> PreparedAttempt:
        if self._bound is not None or self._active_session is not None:
            raise RuntimeError("backend is not UNBOUND")
        self._require_context(context)
        if self._context != context:
            raise RuntimeError("backend reset with the frozen context is required")
        now_ns = self.clock.now_ns()
        status = self.watchdog.readiness(now_ns)
        if status.state != "DISARMED":
            raise RuntimeError("prepare_attempt requires external watchdog DISARMED")
        if start_pose_gate.identity != identity or not start_pose_gate.passed:
            raise ValueError("start-pose gate is not a passing gate for this identity")
        if now_ns - start_pose_gate.reference_cut_monotonic_ns > (
            self.config.maximum_start_pose_gate_age_ns
        ):
            raise ValueError("start-pose gate is stale")
        if planning.safety_boot_id != status.boot_id:
            raise ValueError("planning safety boot differs from watchdog boot")
        if now_ns - planning.safety_cut_monotonic_ns > self.config.maximum_start_pose_gate_age_ns:
            raise ValueError("frozen planning safety cut is stale")
        zero = self.driver.publish_zero("PREPARE_ATTEMPT")
        if not zero.accepted or not status.zero_confirmed or not status.robot_stationary:
            raise SafetyFault("FINAL_ZERO_NOT_CONFIRMED", serious=True)

        prepared_start_ns = self.clock.now_ns()
        bag_group_id = f"{identity.run_id}/{identity.session_id}"
        self.recorder.ensure_group_open(bag_group_id)
        precheck_start_ns = self.clock.now_ns()
        samples: list[RichRobotState] = []
        for deadline_ns in self._precheck_deadlines():
            self.clock.sleep_until_ns(deadline_ns)
            state = self.snapshot_reader.latest_cut(self.clock.now_ns())
            monitor = self.safety_filter.monitor_state(state)
            if not monitor.accepted:
                raise SafetyFault(monitor.reason_codes[0], serious=False)
            if math.hypot(*state.causal_reference_body_twist[:2]) > (
                self.config.stationary_speed_limit_mps
            ):
                raise SafetyFault("ROBOT_NOT_STATIONARY", serious=False)
            if self.watchdog.readiness(self.clock.now_ns()).state != "DISARMED":
                raise RuntimeError("watchdog left DISARMED during precheck")
            self._heartbeat(None, None)
            samples.append(state)
        if not samples:
            raise RuntimeError("precheck did not acquire a state sample")
        precheck_end_ns = self.clock.now_ns()
        latest = samples[-1]
        measured = latest.reference.pose_se2
        expected = start_pose_gate.expected_pose_se2
        position_error = math.hypot(measured[0] - expected[0], measured[1] - expected[1])
        yaw_error = _yaw_error(measured[2], expected[2])
        fresh_gate = replace(
            start_pose_gate,
            reference_cut_monotonic_ns=latest.reference.monotonic_ns,
            measured_pose_se2=measured,
            position_error_m=position_error,
            yaw_error_rad=yaw_error,
            measured_maximum_speed_mps=max(
                math.hypot(*sample.causal_reference_body_twist[:2]) for sample in samples
            ),
            passed=(
                position_error <= start_pose_gate.maximum_position_error_m
                and yaw_error <= start_pose_gate.maximum_yaw_error_rad
            ),
            reason_codes=(),
        )
        if not fresh_gate.passed:
            self.driver.publish_zero("START_POSE_REFRESH_REQUIRED")
            raise RuntimeError("START_POSE_REFRESH_REQUIRED")
        precheck_hash = semantic_sha256(samples)
        reservation = self.journal.reserve_attempt_and_fsync(identity)
        attempt_recorder = self.recorder.begin_attempt(
            identity,
            precheck_start_monotonic_ns=precheck_start_ns,
            precheck_end_monotonic_ns=precheck_end_ns,
            precheck_snapshot_sha256=precheck_hash,
        )
        prepared = PreparedAttempt(
            identity=identity,
            execution_mode="ROBOT_MOTION",
            start_pose_gate_result=fresh_gate,
            start_pose_gate_result_sha256=semantic_sha256(fresh_gate),
            planning=planning,
            reservation_event_id=reservation.event_id,
            reservation_event_sha256=reservation.event_sha256,
            recorder_attempt_id=attempt_recorder.stable_attempt_id(),
            raw_uri=attempt_recorder.open_raw_uri(),
            bag_group_id=bag_group_id,
            segment_id=attempt_recorder.open_segment_id(),
            prepared_start_monotonic_ns=prepared_start_ns,
            precheck_start_monotonic_ns=precheck_start_ns,
            precheck_end_monotonic_ns=precheck_end_ns,
            precheck_snapshot_sha256=precheck_hash,
        )
        prepared_sha256 = semantic_sha256(prepared)
        event = self._event(
            identity,
            "PREPARED_ATTEMPT",
            "PRECHECK",
            {
                "prepared_attempt_sha256": prepared_sha256,
                "reservation_event_sha256": reservation.event_sha256,
            },
        )
        attempt_recorder.mark(event)
        self.journal.append_and_fsync(event)
        if prepared_sha256 in self._handles:
            raise RuntimeError("prepared attempt hash was already registered")
        self._handles[prepared_sha256] = _PreparedHandle(
            prepared, prepared_sha256, context, attempt_recorder
        )
        return prepared

    def _resolve_handle(self, prepared: PreparedAttempt) -> _PreparedHandle:
        digest = semantic_sha256(prepared)
        handle = self._handles.get(digest)
        if handle is None or handle.prepared != prepared:
            raise RuntimeError("prepared attempt has no matching instance-local handle")
        if (
            prepared.recorder_attempt_id != handle.recorder.stable_attempt_id()
            or prepared.raw_uri != handle.recorder.open_raw_uri()
            or prepared.segment_id != handle.recorder.open_segment_id()
        ):
            raise RuntimeError("prepared attempt recorder binding differs from its handle")
        return handle

    def preflight(self, request: PreflightRequest) -> PreflightReport:
        handle = self._handles.get(request.prepared_attempt_sha256)
        if handle is None or handle.state != "PREPARED":
            raise RuntimeError("preflight request does not reference a live prepared attempt")
        if request.identity != handle.prepared.identity or request.context != handle.context:
            raise ValueError("preflight identity or context differs from prepared attempt")
        if handle.prepared.execution_mode != "ROBOT_MOTION":
            raise ValueError("motion preflight rejects MANUAL_DISARMED attempts")
        expected = (
            request.source_commit == self.config.source_commit
            and request.release_manifest_sha256 == self.config.release_manifest_sha256
            and request.resolved_config_sha256 == self.config.resolved_config_sha256
            and request.schedule_sha256 == self.config.schedule_sha256
            and request.reference_extrinsic_path == self.config.reference_extrinsic_path
            and request.reference_extrinsic_sha256 == self.config.reference_extrinsic_sha256
            and request.required_transform_id == self.config.required_transform_id
            and request.required_transform_sha256 == self.config.required_transform_sha256
        )
        wire_request = WatchdogPreflightRequest(
            identity=request.identity,
            prepared_attempt_sha256=request.prepared_attempt_sha256,
            source_commit=request.source_commit,
            release_manifest_sha256=request.release_manifest_sha256,
            resolved_config_sha256=request.resolved_config_sha256,
            schedule_sha256=request.schedule_sha256,
            reference_extrinsic_path=request.reference_extrinsic_path,
            reference_extrinsic_sha256=request.reference_extrinsic_sha256,
            required_transform_id=request.required_transform_id,
            required_transform_sha256=request.required_transform_sha256,
            requested_monotonic_ns=request.requested_monotonic_ns,
        )
        watchdog_receipt = self.watchdog.run_preflight(wire_request)
        driver = self.driver.health(self.clock.now_ns())
        recorder = self.recorder.readiness()
        state = self.snapshot_reader.latest_cut(self.clock.now_ns())
        safety = self.safety_filter.monitor_state(state)
        context_matches = request.context == self.config.expected_context
        reasons: list[str] = []
        if not expected:
            reasons.append("PREFLIGHT_HASH_MISMATCH")
        if not driver.ready or driver.publisher_count != 1:
            reasons.append("DRIVER_NOT_READY")
        if not recorder.ready:
            reasons.append("RECORDER_NOT_READY")
        if not safety.accepted:
            reasons.extend(safety.reason_codes)
        if not watchdog_receipt.accepted:
            reasons.append(watchdog_receipt.primary_reason_code)
        if not context_matches:
            reasons.append("CONTEXT_MISMATCH")
        report = PreflightReport(
            request_sha256=semantic_sha256(request),
            prepared_attempt_sha256=request.prepared_attempt_sha256,
            watchdog_request_sha256=semantic_sha256(wire_request),
            watchdog_receipt_sha256=watchdog_receipt.watchdog_receipt_sha256,
            checked_monotonic_ns=self.clock.now_ns(),
            ready=not reasons,
            snapshot_cut_monotonic_ns=state.cut_monotonic_ns,
            reference_extrinsic_path=request.reference_extrinsic_path,
            reference_extrinsic_sha256=request.reference_extrinsic_sha256,
            driver=driver,
            recorder=recorder,
            watchdog=watchdog_receipt.status,
            hashes_verified=expected,
            schedule_unit_authorized=True,
            context_matches=context_matches,
            reason_codes=tuple(reasons),
        )
        self._reports[semantic_sha256(report)] = report
        return report

    def arm(self, authorization: ArmAuthorization, identity: AttemptIdentity) -> ArmLease:
        if identity != authorization.identity:
            raise ValueError("arm identity differs from authorization identity")
        handle = self._handles.get(authorization.prepared_attempt_sha256)
        report = self._reports.get(authorization.preflight_report_sha256)
        if handle is None or handle.state != "PREPARED" or report is None or not report.ready:
            raise RuntimeError("arm authorization lacks a live prepared attempt and ready report")
        if report.prepared_attempt_sha256 != handle.prepared_sha256:
            raise RuntimeError("preflight report is bound to another prepared attempt")
        if authorization.start_pose_gate_result_sha256 != (
            handle.prepared.start_pose_gate_result_sha256
        ):
            raise RuntimeError("authorization start-pose hash differs from prepared attempt")
        now_ns = self.clock.now_ns()
        if authorization.issued_monotonic_ns > now_ns or authorization.expires_monotonic_ns <= now_ns:
            raise RuntimeError("arm authorization is not currently valid")
        lease = self.watchdog.arm(authorization, identity)
        authorization_sha256 = semantic_sha256(authorization)
        if (
            lease.authorization_sha256 != authorization_sha256
            or (lease.run_id, lease.attempt_uid) != (identity.run_id, identity.attempt_uid)
            or lease.expires_monotonic_ns <= now_ns
        ):
            self.watchdog.technical_abort("ARM_LEASE_BINDING_INVALID")
            raise RuntimeError("watchdog returned a malformed arm lease")
        if handle.lease is not None and handle.lease != lease:
            self.watchdog.technical_abort("ARM_LEASE_REUSE")
            raise RuntimeError("prepared attempt already has another lease")
        handle.lease = lease
        return lease

    def bind_prepared_attempt(self, prepared: PreparedAttempt, lease: ArmLease) -> None:
        if self._bound is not None or self._active_session is not None:
            raise RuntimeError("backend already has an active prepared binding")
        handle = self._resolve_handle(prepared)
        if handle.state != "PREPARED" or handle.lease != lease:
            raise RuntimeError("prepared attempt or lease is not bindable")
        if (lease.run_id, lease.attempt_uid) != (
            prepared.identity.run_id,
            prepared.identity.attempt_uid,
        ):
            raise RuntimeError("lease identity differs from prepared attempt")
        handle.state = "BOUND"
        self._bound = handle

    def _stop_for_fault(self, *, safety: bool, reason: str, serious: bool) -> None:
        status = self.watchdog.readiness(self.clock.now_ns())
        if safety:
            if status.state != "SAFETY_ABORT_LATCHED":
                self.watchdog.latch_abort(reason, serious=serious)
        elif status.state in {"ARMED_IDLE", "EXECUTING", "READY"}:
            self.watchdog.technical_abort(reason)
        self.driver.publish_zero(reason)

    def _physical_event(
        self,
        handle: _PreparedHandle,
        event_type: str,
        phase: str,
    ) -> None:
        self._record_event(handle, event_type, phase)

    def _finalize(
        self,
        handle: _PreparedHandle,
        *,
        status: Literal[
            "complete", "pre_measure_abort", "technical_abort", "safety_abort", "timeout"
        ],
        reason: str,
        technical_failure_code: str | None,
        serious: bool,
        motion_completed: bool,
        measurement_constructed: bool,
    ) -> PhysicalAttemptCommit:
        signature = (status, reason, technical_failure_code, serious)
        if handle.physical_commit is not None:
            if handle.finalized_signature != signature:
                raise RuntimeError("attempt was finalized with a different terminal result")
            return handle.physical_commit
        if handle.finalize_attempted:
            raise RuntimeError("attempt finalization was already attempted and left an orphan")
        handle.finalize_attempted = True
        result = AttemptResult(
            identity=handle.prepared.identity,
            status=status,
            terminal_reason=reason,
            start_monotonic_ns=handle.prepared.prepared_start_monotonic_ns,
            end_monotonic_ns=self.clock.now_ns(),
            motion_completed=motion_completed,
            measurement_constructed=measurement_constructed,
            technical_failure_code=technical_failure_code,
            serious_safety_event=serious,
        )
        artifacts = handle.recorder.finalize(result)
        event = self._event(
            result.identity,
            "ATTEMPT_PHYSICAL_COMMIT",
            "TERMINAL",
            {
                "status": result.status,
                "terminal_reason": result.terminal_reason,
                "artifact_semantic_sha256": artifacts.attempt_artifact_ref.semantic_sha256,
            },
        )
        commit = self.journal.append_and_fsync(event)
        physical = PhysicalAttemptCommit(result, artifacts, commit)
        handle.finalized_signature = signature
        handle.physical_commit = physical
        handle.state = "FINALIZED"
        return physical

    def _failure_terminal(
        self, error: BaseException, *, motion_started: bool
    ) -> tuple[str, str | None, bool, bool]:
        if isinstance(error, SafetyFault):
            return error.code, None, True, error.serious
        if isinstance(error, TechnicalFault):
            return error.code, error.code, False, False
        return "UNCLASSIFIED_INTERNAL_FAULT", None, False, False

    def execute_trial(self, command: VelocityCommand, policy: TrialPolicy) -> RawTrialData:
        handle = self._bound
        motion_started = False
        measurement_constructed = False
        try:
            if handle is None or handle.state != "BOUND" or handle.lease is None:
                raise RuntimeError("execute_trial requires one bound prepared attempt and lease")
            handle.state = "CONSUMED"
            validate_frozen_policy(policy, self.config.trial_policy)
            identity = handle.prepared.identity
            lease = handle.lease
            status = self.watchdog.readiness(self.clock.now_ns())
            if status.state != "ARMED_IDLE" or status.boot_id != (
                handle.prepared.planning.safety_boot_id if handle.prepared.planning else ""
            ):
                raise RuntimeError("watchdog is not ARMED_IDLE on the prepared boot")
            if lease.expires_monotonic_ns <= self.clock.now_ns():
                raise TechnicalFault("COMMAND_LEASE_EXPIRED")
            initial_state = self.snapshot_reader.latest_cut(self.clock.now_ns())
            _require_logical_acceptance(
                self.safety_filter.preauthorize_trial(
                    command,
                    initial_state,
                    equivalent_motion_s=3.4,
                    logical_history=(),
                )
            )
            self._physical_event(handle, "PRECHECK_PASSED", "PRECHECK")
            self.watchdog.begin_execution(identity, lease.lease_id)
            motion_started = True
            trace: list[str] = ["PRECHECK_PASSED"]
            logical_history: list[VelocityCommand] = []
            measure_start_ns: int | None = None
            measure_end_ns: int | None = None
            model_input_vector = np.asarray(_velocity_tuple(command), dtype=np.float64)
            sample_index = 0
            profile_start_ns = self.clock.now_ns()
            completion = {
                "RAMP_IN": "RAMP_REACHED",
                "EXCITE": "SETTLED",
                "MEASURE": "MEASUREMENT_COMPLETE",
                "RAMP_OUT": "RAMPED_OUT",
            }
            for phase in absolute_profile(profile_start_ns, policy):
                self._physical_event(handle, f"{phase.name}_START", phase.name)
                for scheduler_deadline_ns in phase.deadlines_ns:
                    self.clock.sleep_until_ns(scheduler_deadline_ns)
                    state = self.snapshot_reader.latest_cut(self.clock.now_ns())
                    monitor = self.safety_filter.monitor_state(state)
                    if not monitor.accepted:
                        raise SafetyFault(monitor.reason_codes[0], serious=False)
                    elapsed_s = (scheduler_deadline_ns - phase.start_deadline_ns) / 1_000_000_000
                    candidate = _scaled_command(
                        command, phase_command_scale(phase.name, elapsed_s, policy)
                    )
                    horizon_phase = "SETTLE" if phase.name == "EXCITE" else phase.name
                    proposal = CommandProposal(
                        planned=command,
                        candidate=candidate,
                        phase=phase.name,
                        motion_horizon_s=trial_remaining_equivalent_motion_s(
                            horizon_phase,
                            elapsed_s,
                            ramp_in_s=policy.ramp_in_s,
                            settle_s=policy.settle_s,
                            measure_s=policy.measure_s,
                            ramp_out_s=policy.ramp_out_s,
                        ),
                        metadata={"scheduler_deadline_ns": scheduler_deadline_ns},
                    )
                    safe = _require_logical_acceptance(
                        self.safety_filter.evaluate_logical(
                            proposal,
                            state,
                            dt_s=1.0 / policy.sample_rate_hz,
                            logical_history=tuple(logical_history),
                        )
                    )
                    if phase.name == "MEASURE" and not np.array_equal(
                        safe.as_array(), model_input_vector
                    ):
                        raise SafetyFault("MODEL_INPUT_CHANGED_DURING_MEASURE", serious=False)
                    intent = CommandIntent(
                        planned=proposal.planned,
                        candidate=proposal.candidate,
                        safe=safe,
                        model_input=safe,
                        phase=proposal.phase,
                        motion_horizon_s=proposal.motion_horizon_s,
                        metadata=proposal.metadata,
                    )
                    lease_deadline_ns = min(
                        lease.expires_monotonic_ns,
                        self.clock.now_ns() + self.config.command_lease_ns,
                    )
                    receipt = self.driver.publish(
                        identity, lease, intent, lease_deadline_ns=lease_deadline_ns
                    )
                    if not receipt.accepted:
                        reason = receipt.reason_codes[0] if receipt.reason_codes else (
                            "WIRE_COMMAND_OUT_OF_ENVELOPE"
                        )
                        raise SafetyFault(reason, serious=False)
                    self._heartbeat(receipt.sequence, lease_deadline_ns)
                    handle.recorder.append_sample(
                        P8Sample(identity, phase.name, sample_index, state, intent, receipt)
                    )
                    sample_index += 1
                    logical_history.append(safe)
                    if phase.name == "MEASURE":
                        reference_ns = state.reference.monotonic_ns
                        measure_start_ns = reference_ns if measure_start_ns is None else measure_start_ns
                        measure_end_ns = reference_ns
                complete_event = completion[phase.name]
                self._physical_event(handle, complete_event, phase.name)
                trace.append(complete_event)
            zero = self.watchdog.complete_execution("TRIAL_COMPLETE")
            if not _zero_is_confirmed(zero):
                raise SafetyFault("FINAL_ZERO_NOT_CONFIRMED", serious=True)
            if measure_start_ns is None or measure_end_ns is None:
                raise TechnicalFault("REFERENCE_SAMPLE_COUNT_LOW")
            references = self.reference_reader.window(measure_start_ns, measure_end_ns)
            if len(references) < 2:
                raise TechnicalFault("REFERENCE_SAMPLE_COUNT_LOW")
            timestamps = np.asarray(
                [sample.source_timestamp_ns * 1e-9 for sample in references], dtype=np.float64
            )
            if not np.all(np.isfinite(timestamps)) or np.any(np.diff(timestamps) <= 0.0):
                raise TechnicalFault("TIMESTAMP_NON_MONOTONIC")
            poses = np.asarray([sample.pose_se2 for sample in references], dtype=np.float64)
            commands = np.repeat(model_input_vector.reshape(1, 3), len(references), axis=0)
            raw = RawTrialData(
                timestamps=timestamps,
                command=commands,
                pose_se2=poses,
                context=handle.context,
                metadata={
                    "physical_phase_trace": tuple(trace),
                    "model_input_boundary": "pre-R1",
                    "sample_count_all_phases": sample_index,
                },
                raw_ref=handle.recorder.open_raw_uri(),
            )
            measurement_constructed = True
            physical = self._finalize(
                handle,
                status="complete",
                reason="TRIAL_COMPLETE",
                technical_failure_code=None,
                serious=False,
                motion_completed=True,
                measurement_constructed=True,
            )
            raw.metadata["artifact_refs"] = asdict(physical.artifacts)
            raw.metadata["physical_commit_event_sha256"] = physical.commit.event_sha256
            return raw
        except BaseException as error:
            reason, technical_code, safety, serious = self._failure_terminal(
                error, motion_started=motion_started
            )
            try:
                self._stop_for_fault(safety=safety, reason=reason, serious=serious)
            except BaseException as stop_error:
                cast(_SecondaryErrorCarrier, error).secondary_stop_error = stop_error
            if (
                handle is not None
                and handle.state in {"BOUND", "CONSUMED"}
                and not handle.finalize_attempted
            ):
                status_value: Literal[
                    "pre_measure_abort", "technical_abort", "safety_abort"
                ]
                if safety:
                    status_value = "safety_abort"
                elif motion_started:
                    status_value = "technical_abort"
                else:
                    status_value = "pre_measure_abort"
                try:
                    physical = self._finalize(
                        handle,
                        status=status_value,
                        reason=reason,
                        technical_failure_code=technical_code,
                        serious=serious,
                        motion_completed=False,
                        measurement_constructed=measurement_constructed,
                    )
                    _attach_physical_commit(error, physical)
                except BaseException as terminalization_error:
                    cast(
                        _SecondaryErrorCarrier, error
                    ).secondary_terminalization_error = terminalization_error
            raise
        finally:
            self._bound = None
            with suppress(BaseException):
                self.driver.publish_zero("EXECUTE_TRIAL_FINALLY")

    def abandon_prepared_attempt(
        self,
        prepared: PreparedAttempt,
        *,
        reason: str,
        kind: Literal["technical", "safety", "operator_cancel", "internal_fault"],
        technical_failure_code: str | None,
    ) -> PhysicalAttemptCommit:
        status = self.watchdog.readiness(self.clock.now_ns())
        handle = self._resolve_handle(prepared)
        signature_status = "safety_abort" if kind == "safety" else "pre_measure_abort"
        signature = (signature_status, reason, technical_failure_code, kind == "safety")
        if handle.physical_commit is not None:
            if handle.finalized_signature != signature:
                raise RuntimeError("attempt was finalized with a different terminal result")
            return handle.physical_commit
        if handle.state not in {"PREPARED", "BOUND"}:
            raise RuntimeError("prepared attempt is no longer abandonable")
        if kind == "operator_cancel" and (reason != "OPERATOR_CANCELLED" or technical_failure_code):
            raise ValueError("operator cancellation must use its frozen terminal classification")
        if kind == "internal_fault" and (
            reason != "UNCLASSIFIED_INTERNAL_FAULT" or technical_failure_code
        ):
            raise ValueError("internal faults cannot acquire a technical retry code")
        if kind == "technical" and technical_failure_code != reason:
            raise ValueError("technical failure code must equal its allowlisted terminal reason")
        self._stop_for_fault(safety=kind == "safety", reason=reason, serious=False)
        if status.state == "EXECUTING":
            raise RuntimeError("executing attempt must be terminalized by its command owner")
        handle.state = "ABANDONED"
        return self._finalize(
            handle,
            status=cast(Literal["pre_measure_abort", "safety_abort"], signature_status),
            reason=reason,
            technical_failure_code=technical_failure_code,
            serious=kind == "safety",
            motion_completed=False,
            measurement_constructed=False,
        )

    def open_command_session(
        self, prepared: PreparedAttempt, context: RobotContext, lease: ArmLease
    ) -> CommandSession:
        if self._active_session is not None:
            raise RuntimeError("backend already has an active command session")
        self._require_context(context)
        self.bind_prepared_attempt(prepared, lease)
        handle = self._bound
        try:
            if handle is None:
                raise RuntimeError("command session binding disappeared")
            handle.state = "CONSUMED"
            self.watchdog.begin_execution(prepared.identity, lease.lease_id)
            session = _Go2CommandSession(self, handle, lease)
            self._active_session = session
            self._bound = None
            return session
        except BaseException as error:
            self._stop_for_fault(
                safety=False, reason="UNCLASSIFIED_INTERNAL_FAULT", serious=False
            )
            if handle is not None:
                physical = self._finalize(
                    handle,
                    status="pre_measure_abort",
                    reason="UNCLASSIFIED_INTERNAL_FAULT",
                    technical_failure_code=None,
                    serious=False,
                    motion_completed=False,
                    measurement_constructed=False,
                )
                _attach_physical_commit(error, physical)
            self._bound = None
            raise

    def emergency_stop(self, reason: str) -> None:
        self.watchdog.latch_abort(reason, serious=True)
        self.driver.publish_zero(reason)
        self.driver.enter_safe_mode(reason)


class _Go2CommandSession:
    def __init__(self, backend: Go2RosBackend, handle: _PreparedHandle, lease: ArmLease) -> None:
        self._backend = backend
        self._handle = handle
        self._lease = lease
        self._pending_controller_cut: int | None = None
        self._logical_history: list[VelocityCommand] = []
        self._sample_index = 0
        self._recorded_states: list[RichRobotState] = []
        self._terminal_signature: tuple[str, str, bool] | None = None
        self._physical: PhysicalAttemptCommit | None = None

    def _require_active(self) -> None:
        if self._physical is not None or self._backend._active_session is not self:
            raise RuntimeError("command session is not active")

    def snapshot(self) -> RichRobotState:
        self._require_active()
        if self._pending_controller_cut is not None:
            raise RuntimeError("previous command-session snapshot is still unconsumed")
        state = self._backend.snapshot_reader.latest_cut(self._backend.clock.now_ns())
        self._pending_controller_cut = state.cut_monotonic_ns
        return state

    def publish_tick(
        self,
        proposal: CommandProposal,
        *,
        controller_cut_monotonic_ns: int,
        scheduler_deadline_ns: int,
    ) -> CommandReceipt:
        self._require_active()
        if self._pending_controller_cut is None:
            raise RuntimeError("publish_tick requires one unconsumed snapshot")
        if controller_cut_monotonic_ns != self._pending_controller_cut:
            raise RuntimeError("controller cut differs from the unconsumed session snapshot")
        try:
            self._backend.clock.sleep_until_ns(scheduler_deadline_ns)
            safety_state = self._backend.snapshot_reader.latest_cut(self._backend.clock.now_ns())
            monitor = self._backend.safety_filter.monitor_state(safety_state)
            if not monitor.accepted:
                raise SafetyFault(monitor.reason_codes[0], serious=False)
            safe = _require_logical_acceptance(
                self._backend.safety_filter.evaluate_logical(
                    proposal,
                    safety_state,
                    dt_s=1.0 / self._backend.config.trial_policy.sample_rate_hz,
                    logical_history=tuple(self._logical_history),
                )
            )
            intent = CommandIntent(
                proposal.planned,
                proposal.candidate,
                safe,
                safe,
                proposal.phase,
                proposal.motion_horizon_s,
                {**proposal.metadata, "controller_cut_monotonic_ns": controller_cut_monotonic_ns},
            )
            lease_deadline_ns = min(
                self._lease.expires_monotonic_ns,
                self._backend.clock.now_ns() + self._backend.config.command_lease_ns,
            )
            receipt = self._backend.driver.publish(
                self._handle.prepared.identity,
                self._lease,
                intent,
                lease_deadline_ns=lease_deadline_ns,
            )
            if not receipt.accepted:
                reason = receipt.reason_codes[0] if receipt.reason_codes else (
                    "WIRE_COMMAND_OUT_OF_ENVELOPE"
                )
                raise SafetyFault(reason, serious=False)
            self._backend._heartbeat(receipt.sequence, lease_deadline_ns)
            self._handle.recorder.append_sample(
                P8Sample(
                    self._handle.prepared.identity,
                    proposal.phase,
                    self._sample_index,
                    safety_state,
                    intent,
                    receipt,
                )
            )
            self._recorded_states.append(safety_state)
            self._sample_index += 1
            self._logical_history.append(safe)
            self._pending_controller_cut = None
            return receipt
        except BaseException as error:
            if self._physical is None:
                safety = isinstance(error, SafetyFault)
                reason = error.code if isinstance(error, (SafetyFault, TechnicalFault)) else (
                    "UNCLASSIFIED_INTERNAL_FAULT"
                )
                physical = self.abort(
                    reason,
                    kind="safety" if safety else "internal_fault",
                    serious=error.serious if isinstance(error, SafetyFault) else False,
                )
                _attach_physical_commit(error, physical)
            raise

    def stabilize_zero(self, *, duration_s: float, first_deadline_ns: int) -> tuple[int, int]:
        self._require_active()
        if not math.isfinite(duration_s) or duration_s <= 0.0:
            raise ValueError("stabilization duration must be finite and positive")
        count_float = duration_s * self._backend.config.trial_policy.sample_rate_hz
        count = round(count_float)
        if not math.isclose(count_float, count, rel_tol=0.0, abs_tol=1e-12):
            raise ValueError("stabilization duration must contain an integer number of ticks")
        period_ns = round(1_000_000_000 / self._backend.config.trial_policy.sample_rate_hz)
        start_ns = first_deadline_ns
        zero = VelocityCommand(0.0, 0.0, 0.0, duration_s)
        for index in range(count):
            state = self.snapshot()
            deadline_ns = first_deadline_ns + index * period_ns
            self.publish_tick(
                CommandProposal(zero, zero, "STABILIZE", 0.0, {}),
                controller_cut_monotonic_ns=state.cut_monotonic_ns,
                scheduler_deadline_ns=deadline_ns,
            )
        return start_ns, first_deadline_ns + count * period_ns

    def assess_online_serious_event(self, reason: str) -> bool:
        del reason
        for state in self._recorded_states:
            if (
                state.health.collision_detected
                or not state.health.physical_estop_ready
                or bool(state.onboard.motor_faults)
                or any(
                    code in {"ROLL_LIMIT", "PITCH_LIMIT", "BASE_HEIGHT_LIMIT", "MOTOR_FAULT"}
                    for code in state.reason_codes
                )
            ):
                return True
        return False

    def close(self, terminal_reason: str) -> PhysicalAttemptCommit:
        signature = ("complete", terminal_reason, False)
        if self._physical is not None:
            if self._terminal_signature != signature:
                raise RuntimeError("command session already closed with a different terminal")
            return self._physical
        self._require_active()
        zero = self._backend.watchdog.complete_execution(terminal_reason)
        if not _zero_is_confirmed(zero):
            return self.abort("FINAL_ZERO_NOT_CONFIRMED", kind="safety", serious=True)
        self._backend.driver.publish_zero(terminal_reason)
        physical = self._backend._finalize(
            self._handle,
            status="complete",
            reason=terminal_reason,
            technical_failure_code=None,
            serious=False,
            motion_completed=True,
            measurement_constructed=False,
        )
        self._terminal_signature = signature
        self._physical = physical
        self._backend._active_session = None
        return physical

    def abort(
        self,
        reason: str,
        *,
        kind: Literal["safety", "technical", "operator_cancel", "internal_fault"],
        serious: bool = False,
    ) -> PhysicalAttemptCommit:
        signature = (kind, reason, serious)
        if self._physical is not None:
            if self._terminal_signature != signature:
                raise RuntimeError("command session already ended with a different terminal")
            return self._physical
        self._require_active()
        safety = kind == "safety"
        self._backend._stop_for_fault(safety=safety, reason=reason, serious=serious)
        status: Literal["technical_abort", "safety_abort"] = (
            "safety_abort" if safety else "technical_abort"
        )
        technical_code = reason if kind == "technical" else None
        physical = self._backend._finalize(
            self._handle,
            status=status,
            reason=reason,
            technical_failure_code=technical_code,
            serious=serious,
            motion_completed=False,
            measurement_constructed=False,
        )
        self._terminal_signature = signature
        self._physical = physical
        self._backend._active_session = None
        self._backend.driver.publish_zero("COMMAND_SESSION_ABORT_FINALLY")
        return physical
