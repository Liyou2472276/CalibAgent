"""Deterministic P8 fakes used by unit, integration, replay, and ROS graph tests."""

from __future__ import annotations

from dataclasses import dataclass, field

from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.clock import FakeMonotonicClock
from calibagent.hardware.go2.contracts import (
    ArmAuthorization,
    ArmLease,
    ArtifactRefs,
    AttemptIdentity,
    AttemptRecorder,
    AttemptResult,
    BagRangeInventoryRef,
    BagRangeRef,
    ChangeoverEvent,
    ChangeoverMarkerAck,
    ChangeoverMarkerRecord,
    CommandIntent,
    CommandProposal,
    CommandReceipt,
    ContentAddressedRef,
    DriverHealth,
    ExperimentEvent,
    JournalCommitRef,
    LogicalSafetyDecision,
    NavigationMarkerRecord,
    OperatorGateReceipt,
    P8Sample,
    RecorderReadiness,
    ReferenceSample,
    ResetAuthorization,
    RichRobotState,
    RunLevelEvent,
    ScopeAuthorization,
    SealedBagSegmentRef,
    WatchdogPreflightReceipt,
    WatchdogPreflightRequest,
    WatchdogReadiness,
    ZeroReceipt,
)
from calibagent.interfaces.types import VelocityCommand


@dataclass
class FakeIndependentReferenceReader:
    samples: list[ReferenceSample] = field(default_factory=list)

    def append(self, sample: ReferenceSample) -> None:
        if self.samples and sample.monotonic_ns <= self.samples[-1].monotonic_ns:
            raise ValueError("fake reference samples must be monotonic")
        self.samples.append(sample)

    def latest(self, now_ns: int) -> ReferenceSample:
        eligible = [sample for sample in self.samples if sample.monotonic_ns <= now_ns]
        if not eligible:
            raise LookupError("no causal reference sample is available")
        return eligible[-1]

    def window(self, start_monotonic_ns: int, end_monotonic_ns: int) -> tuple[ReferenceSample, ...]:
        if end_monotonic_ns < start_monotonic_ns:
            raise ValueError("reference window must be ordered")
        return tuple(
            sample
            for sample in self.samples
            if start_monotonic_ns <= sample.monotonic_ns <= end_monotonic_ns
        )


@dataclass
class FakeSnapshotReader:
    states: list[RichRobotState] = field(default_factory=list)
    requested_cuts: list[int] = field(default_factory=list)

    def append(self, state: RichRobotState) -> None:
        if self.states and state.cut_monotonic_ns <= self.states[-1].cut_monotonic_ns:
            raise ValueError("fake rich states must be monotonic")
        self.states.append(state)

    def latest_cut(self, cut_monotonic_ns: int) -> RichRobotState:
        self.requested_cuts.append(cut_monotonic_ns)
        eligible = [state for state in self.states if state.cut_monotonic_ns <= cut_monotonic_ns]
        if not eligible:
            raise LookupError("no causal rich state is available")
        return eligible[-1]


@dataclass
class FakeGo2CommandDriver:
    boot_id: str
    transform_scale: float = 1.0
    ready: bool = True
    publisher_count: int = 1
    receipts: list[CommandReceipt] = field(default_factory=list)
    lease_deadlines: list[int] = field(default_factory=list)
    fail_publish_calls: dict[int, BaseException] = field(default_factory=dict)
    zero_publish_count: int = 0
    safe_mode_count: int = 0
    _publish_calls: int = 0
    _sequence: int = 0

    def publish(
        self,
        identity: AttemptIdentity,
        lease: ArmLease,
        intent: CommandIntent,
        *,
        lease_deadline_ns: int,
    ) -> CommandReceipt:
        self._publish_calls += 1
        failure = self.fail_publish_calls.get(self._publish_calls)
        if failure is not None:
            raise failure
        if (identity.run_id, identity.attempt_uid) != (lease.run_id, lease.attempt_uid):
            raise RuntimeError("fake driver identity differs from lease")
        if lease_deadline_ns > lease.expires_monotonic_ns:
            raise RuntimeError("fake driver command deadline exceeds arm lease")
        self._sequence += 1
        logical = (intent.model_input.vx, intent.model_input.vy, intent.model_input.wz)
        transformed = (
            logical[0] * self.transform_scale,
            logical[1] * self.transform_scale,
            logical[2] * self.transform_scale,
        )
        receipt = CommandReceipt(
            boot_id=self.boot_id,
            sequence=self._sequence,
            requested_monotonic_ns=lease_deadline_ns - 1,
            relay_receive_monotonic_ns=lease_deadline_ns - 1,
            published_monotonic_ns=lease_deadline_ns,
            logical_command=logical,
            post_transform_command=transformed,
            transmitted_command=transformed,
            ack_command=None,
            ack_monotonic_ns=None,
            transform_id="fake-transform" if self.transform_scale != 1.0 else "identity",
            transform_sha256=semantic_sha256([self.transform_scale]),
            accepted=True,
            reason_codes=(),
        )
        self.receipts.append(receipt)
        self.lease_deadlines.append(lease_deadline_ns)
        return receipt

    def publish_zero(self, reason: str) -> CommandReceipt:
        self.zero_publish_count += 1
        self._sequence += 1
        receipt = CommandReceipt(
            boot_id=self.boot_id,
            sequence=self._sequence,
            requested_monotonic_ns=self._sequence,
            relay_receive_monotonic_ns=self._sequence,
            published_monotonic_ns=self._sequence,
            logical_command=(0.0, 0.0, 0.0),
            post_transform_command=(0.0, 0.0, 0.0),
            transmitted_command=(0.0, 0.0, 0.0),
            ack_command=None,
            ack_monotonic_ns=None,
            transform_id="identity",
            transform_sha256=semantic_sha256([1.0]),
            accepted=True,
            reason_codes=(reason,),
        )
        self.receipts.append(receipt)
        return receipt

    def enter_safe_mode(self, reason: str) -> CommandReceipt:
        self.safe_mode_count += 1
        return self.publish_zero(reason)

    def health(self, now_ns: int) -> DriverHealth:
        del now_ns
        return DriverHealth(
            ready=self.ready,
            publisher_count=self.publisher_count,
            bridge_heartbeat_age_ms=0.0,
            last_publish_echo_age_ms=0.0,
            ack_available=False,
            ack_age_ms=None,
            reason_codes=() if self.ready and self.publisher_count == 1 else ("DRIVER_NOT_READY",),
        )


@dataclass
class FakeP8SafetyPort:
    monitor_calls: int = 0
    preauthorize_calls: int = 0
    evaluate_calls: int = 0
    reject_monitor_calls: dict[int, tuple[str, ...]] = field(default_factory=dict)
    reject_evaluate_calls: dict[int, tuple[str, ...]] = field(default_factory=dict)

    def monitor_state(self, state: RichRobotState) -> LogicalSafetyDecision:
        self.monitor_calls += 1
        reasons = self.reject_monitor_calls.get(self.monitor_calls, state.reason_codes)
        return LogicalSafetyDecision(not reasons, None, tuple(reasons))

    def preauthorize_trial(
        self,
        command: VelocityCommand,
        state: RichRobotState,
        *,
        equivalent_motion_s: float,
        logical_history: tuple[VelocityCommand, ...],
    ) -> LogicalSafetyDecision:
        del logical_history
        self.preauthorize_calls += 1
        reasons = state.reason_codes
        accepted = not reasons and equivalent_motion_s > 0.0
        return LogicalSafetyDecision(accepted, command if accepted else None, tuple(reasons))

    def evaluate_logical(
        self,
        proposal: CommandProposal,
        state: RichRobotState,
        *,
        dt_s: float,
        logical_history: tuple[VelocityCommand, ...],
    ) -> LogicalSafetyDecision:
        del logical_history
        self.evaluate_calls += 1
        reasons = self.reject_evaluate_calls.get(self.evaluate_calls, state.reason_codes)
        accepted = not reasons and dt_s > 0.0
        return LogicalSafetyDecision(accepted, proposal.candidate if accepted else None, tuple(reasons))


@dataclass
class FakeAttemptRecorder:
    identity: AttemptIdentity
    precheck_start_ns: int
    precheck_end_ns: int
    precheck_snapshot_sha256: str
    marks: list[ExperimentEvent] = field(default_factory=list)
    navigation_marks: list[NavigationMarkerRecord] = field(default_factory=list)
    samples: list[P8Sample] = field(default_factory=list)
    finalize_count: int = 0
    finalized_result: AttemptResult | None = None
    finalized_artifacts: ArtifactRefs | None = None
    finalize_error: BaseException | None = None

    def stable_attempt_id(self) -> str:
        return self.identity.attempt_uid

    def open_segment_id(self) -> str:
        return f"segment-{self.identity.attempt_uid}"

    def open_raw_uri(self) -> str:
        return f"raw://{self.identity.attempt_uid}"

    def mark(self, event: ExperimentEvent) -> None:
        self.marks.append(event)

    def mark_navigation(self, marker: NavigationMarkerRecord) -> None:
        self.navigation_marks.append(marker)

    def append_sample(self, sample: P8Sample) -> None:
        self.samples.append(sample)

    def finalize(self, result: AttemptResult) -> ArtifactRefs:
        if self.finalized_result is not None:
            if result != self.finalized_result or self.finalized_artifacts is None:
                raise RuntimeError("fake recorder finalized with a different result")
            return self.finalized_artifacts
        self.finalize_count += 1
        if self.finalize_error is not None:
            raise self.finalize_error
        digest = semantic_sha256(result)
        start_ns = self.precheck_start_ns
        end_ns = max(result.end_monotonic_ns, self.precheck_end_ns)
        artifacts = ArtifactRefs(
            attempt_artifact_ref=ContentAddressedRef(
                relative_path=f"physical_attempt_artifacts/{digest}.json",
                semantic_sha256=digest,
                raw_sha256=digest,
                size_bytes=1,
                schema_version="p8.physical-attempt.v1",
            ),
            raw_uri=self.open_raw_uri(),
            bag_range=BagRangeRef(self.identity.run_id, self.open_segment_id(), start_ns, end_ns),
            video_uri=None,
            immutable_sha256_by_uri={self.open_raw_uri(): digest},
        )
        self.finalized_result = result
        self.finalized_artifacts = artifacts
        return artifacts


@dataclass
class FakeP8Recorder:
    ready: bool = True
    finalize_error: BaseException | None = None
    attempts: list[FakeAttemptRecorder] = field(default_factory=list)
    opened_groups: list[str] = field(default_factory=list)

    def readiness(self) -> RecorderReadiness:
        return RecorderReadiness(self.ready, True, 10**12, () if self.ready else ("RECORDER_NOT_READY",))

    def ensure_group_open(self, bag_group_id: str) -> None:
        if not self.ready:
            raise RuntimeError("fake recorder is not ready")
        self.opened_groups.append(bag_group_id)

    def begin_attempt(
        self,
        identity: AttemptIdentity,
        *,
        precheck_start_monotonic_ns: int,
        precheck_end_monotonic_ns: int,
        precheck_snapshot_sha256: str,
    ) -> AttemptRecorder:
        recorder = FakeAttemptRecorder(
            identity,
            precheck_start_monotonic_ns,
            precheck_end_monotonic_ns,
            precheck_snapshot_sha256,
            finalize_error=self.finalize_error,
        )
        self.attempts.append(recorder)
        return recorder

    def snapshot_bag_range_inventory(
        self, *, through_identity: AttemptIdentity, physical_commit_event_sha256: str
    ) -> BagRangeInventoryRef:
        return BagRangeInventoryRef(
            "inventory.json", physical_commit_event_sha256, 1, through_identity.run_id,
            through_identity.scientific_unit_id,
        )

    def commit_changeover_marker(
        self, result_commit: JournalCommitRef, marker: ChangeoverMarkerRecord
    ) -> ChangeoverMarkerAck:
        return ChangeoverMarkerAck(
            result_commit.event_id,
            result_commit.event_sha256,
            marker.identity.run_id,
            "segment-changeover",
            1,
            semantic_sha256(marker),
            marker.monotonic_ns,
            marker.monotonic_ns,
            False,
        )

    def seal_group(self, bag_group_id: str) -> tuple[SealedBagSegmentRef, ...]:
        del bag_group_id
        return ()


@dataclass
class FakeP8Journal:
    reservations: list[AttemptIdentity] = field(default_factory=list)
    events: list[ExperimentEvent | ChangeoverEvent | RunLevelEvent] = field(default_factory=list)
    fail_append_calls: dict[int, BaseException] = field(default_factory=dict)
    _sequence: int = 0

    def _ref(self, value: object) -> JournalCommitRef:
        self._sequence += 1
        return JournalCommitRef(f"event-{self._sequence:06d}", semantic_sha256(value))

    def reserve_attempt_and_fsync(self, identity: AttemptIdentity) -> JournalCommitRef:
        self.reservations.append(identity)
        return self._ref(identity)

    def append_and_fsync(
        self, event: ExperimentEvent | ChangeoverEvent | RunLevelEvent
    ) -> JournalCommitRef:
        call = len(self.events) + 1
        failure = self.fail_append_calls.get(call)
        if failure is not None:
            raise failure
        self.events.append(event)
        return self._ref(event)


def _zero_receipt(action: str, reason: str, state: str) -> ZeroReceipt:
    return ZeroReceipt(action, reason, 1, 2, None, 3, True, True, state, ())


@dataclass
class FakeWatchdogClient:
    boot_id: str
    transform_sha256: str
    state: str = "DISARMED"
    state_sequence: int = 0
    heartbeats: list[tuple[int, int | None, int | None]] = field(default_factory=list)
    arm_leases: list[ArmLease] = field(default_factory=list)
    zero_actions: list[str] = field(default_factory=list)
    fail_begin_error: BaseException | None = None
    _receipt_tail: str = "0" * 64

    def readiness(self, now_ns: int) -> WatchdogReadiness:
        return WatchdogReadiness(
            boot_id=self.boot_id,
            status_monotonic_ns=now_ns,
            state_sequence=self.state_sequence,
            state_sha256=semantic_sha256([self.state, self.state_sequence]),
            quota_state_sha256="0" * 64,
            operator_gate_receipt_tail_sha256=self._receipt_tail,
            active_scope_authorization_sha256=None,
            last_consumed_reset_authorization_sha256=None,
            last_reset_target_state_sha256=None,
            state=self.state,
            ready_to_arm=self.state in {"DISARMED", "READY"},
            zero_confirmed=self.state != "EXECUTING",
            robot_stationary=self.state != "EXECUTING",
            topic_ages_ms={},
            transform_id="identity",
            transform_sha256=self.transform_sha256,
            reason_codes=(),
        )

    def run_preflight(self, request: WatchdogPreflightRequest) -> WatchdogPreflightReceipt:
        request_hash = semantic_sha256(request)
        if self.state != "DISARMED":
            accepted = False
            reason = "WATCHDOG_NOT_DISARMED"
        else:
            accepted = True
            reason = "OK"
            self.state = "READY"
            self.state_sequence += 1
        status = self.readiness(request.requested_monotonic_ns)
        preimage = {
            "watchdog_request_sha256": request_hash,
            "checked_monotonic_ns": request.requested_monotonic_ns,
            "accepted": accepted,
            "fault_class": "none" if accepted else "technical",
            "primary_reason_code": reason,
            "status": status,
        }
        return WatchdogPreflightReceipt(
            watchdog_request_sha256=request_hash,
            watchdog_receipt_sha256=semantic_sha256(preimage),
            checked_monotonic_ns=request.requested_monotonic_ns,
            accepted=accepted,
            fault_class="none" if accepted else "technical",
            primary_reason_code=reason,
            status=status,
        )

    def register_scope_authorization(self, authorization: ScopeAuthorization) -> str:
        return semantic_sha256(authorization)

    def register_operator_gate_receipt(self, receipt: OperatorGateReceipt) -> str:
        self._receipt_tail = receipt.receipt_sha256
        return receipt.receipt_sha256

    def operator_gate_receipt_tail(self) -> tuple[int, str]:
        return self.state_sequence, self._receipt_tail

    def arm(self, authorization: ArmAuthorization, identity: AttemptIdentity) -> ArmLease:
        if self.state != "READY" or identity != authorization.identity:
            raise RuntimeError("fake watchdog cannot arm from current state or identity")
        authorization_hash = semantic_sha256(authorization)
        lease = ArmLease(
            f"lease-{len(self.arm_leases) + 1}",
            authorization_hash,
            identity.run_id,
            identity.attempt_uid,
            authorization.issued_monotonic_ns,
            authorization.expires_monotonic_ns,
        )
        self.arm_leases.append(lease)
        self.state = "ARMED_IDLE"
        self.state_sequence += 1
        return lease

    def disarm(self, reason: str) -> ZeroReceipt:
        self.zero_actions.append(reason)
        self.state = "DISARMED"
        self.state_sequence += 1
        return _zero_receipt("DISARM", reason, self.state)

    def begin_execution(self, identity: AttemptIdentity, lease_id: str) -> None:
        if self.fail_begin_error is not None:
            raise self.fail_begin_error
        if self.state != "ARMED_IDLE" or not self.arm_leases:
            raise RuntimeError("fake watchdog is not armed")
        lease = self.arm_leases[-1]
        if (identity.run_id, identity.attempt_uid, lease_id) != (
            lease.run_id,
            lease.attempt_uid,
            lease.lease_id,
        ):
            raise RuntimeError("fake watchdog execution binding mismatch")
        self.state = "EXECUTING"
        self.state_sequence += 1

    def complete_execution(self, reason: str) -> ZeroReceipt:
        if self.state != "EXECUTING":
            raise RuntimeError("fake watchdog is not executing")
        self.zero_actions.append(reason)
        self.state = "DISARMED"
        self.state_sequence += 1
        return _zero_receipt("COMPLETE", reason, self.state)

    def heartbeat(
        self,
        heartbeat_sequence: int,
        *,
        command_sequence: int | None,
        lease_deadline_ns: int | None,
    ) -> None:
        self.heartbeats.append((heartbeat_sequence, command_sequence, lease_deadline_ns))

    def latch_abort(self, reason: str, *, serious: bool) -> ZeroReceipt:
        del serious
        self.zero_actions.append(reason)
        self.state = "SAFETY_ABORT_LATCHED"
        self.state_sequence += 1
        return _zero_receipt("LATCH_ABORT", reason, self.state)

    def technical_abort(self, reason: str) -> ZeroReceipt:
        self.zero_actions.append(reason)
        self.state = "TECH_ABORT_DISARMED"
        self.state_sequence += 1
        return _zero_receipt("TECHNICAL_ABORT", reason, self.state)

    def reset_latch(self, authorization: ResetAuthorization) -> WatchdogReadiness:
        del authorization
        self.state = "DISARMED"
        return self.readiness(0)

    def acknowledge_technical_abort(
        self, authorization: ResetAuthorization
    ) -> WatchdogReadiness:
        del authorization
        self.state = "DISARMED"
        return self.readiness(0)


__all__ = [
    "FakeAttemptRecorder",
    "FakeGo2CommandDriver",
    "FakeIndependentReferenceReader",
    "FakeMonotonicClock",
    "FakeP8Journal",
    "FakeP8Recorder",
    "FakeP8SafetyPort",
    "FakeSnapshotReader",
    "FakeWatchdogClient",
]
