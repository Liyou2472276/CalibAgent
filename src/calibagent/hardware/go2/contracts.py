"""Typed P8 hardware contracts.

This module is deliberately free of ROS and vendor SDK imports.  Every object
that crosses a persistence, safety, or process boundary has a frozen shape;
runners must not replace these types with ad-hoc dictionaries.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Literal, Protocol, TypeAlias

from calibagent.interfaces.protocols import RobotBackend
from calibagent.interfaces.types import (
    RawTrialData,
    RobotContext,
    RobotState,
    TrialPolicy,
    VelocityCommand,
)

JSONScalar: TypeAlias = str | int | float | bool | None
JSONValue: TypeAlias = JSONScalar | list["JSONValue"] | dict[str, "JSONValue"]

DatasetRole: TypeAlias = Literal["DEV", "CONFIRM", "TEST_FIXTURE"]
AttemptRole: TypeAlias = Literal["PRIMARY", "RERUN_TECH"]
UnitType: TypeAlias = Literal[
    "nav_calibration",
    "nav_validation",
    "nav_episode",
    "shift_pre_calibration",
    "shift_pre_monitor",
    "shift_post_monitor",
    "shift_recovery",
    "shift_recovery_validation",
    "restore_sentinel",
    "context_return",
]


@dataclass(frozen=True)
class ReferenceSample:
    source_timestamp_ns: int
    receive_timestamp_ns: int
    monotonic_ns: int
    frame_id: str
    child_frame_id: str
    pose_se2: tuple[float, float, float]
    covariance_se2: tuple[float, ...]
    tracking_state: str


@dataclass(frozen=True)
class OnboardSample:
    source_timestamp_ns: int
    receive_timestamp_ns: int
    monotonic_ns: int
    roll: float
    pitch: float
    base_height_m: float
    body_velocity: tuple[float, float, float]
    battery_ratio: float
    control_mode: str
    gait_id: str
    onboard_pose_se2: tuple[float, float, float] | None
    motor_faults: tuple[str, ...]
    maximum_motor_temperature_c: float


@dataclass(frozen=True)
class RobotHealthSample:
    source_timestamp_ns: int
    receive_timestamp_ns: int
    monotonic_ns: int
    state_age_ms: float
    imu_age_ms: float
    bms_age_ms: float
    fault_age_ms: float
    network_age_ms: float
    imu_valid: bool
    bms_valid: bool
    network_ok: bool
    physical_estop_ready: bool
    collision_detected: bool
    recorder_ready: bool
    storage_ready: bool
    yaw_rate: float
    battery_voltage_v: float
    bms_faults: tuple[str, ...]
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class CommandReceipt:
    boot_id: str
    sequence: int
    requested_monotonic_ns: int
    relay_receive_monotonic_ns: int
    published_monotonic_ns: int
    logical_command: tuple[float, float, float]
    post_transform_command: tuple[float, float, float]
    transmitted_command: tuple[float, float, float]
    ack_command: tuple[float, float, float] | None
    ack_monotonic_ns: int | None
    transform_id: str
    transform_sha256: str
    accepted: bool
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class ZeroReceipt:
    action: str
    reason: str
    decision_monotonic_ns: int
    zero_publish_monotonic_ns: int
    bridge_ack_monotonic_ns: int | None
    measured_stop_monotonic_ns: int | None
    zero_confirmed: bool
    robot_stationary: bool
    watchdog_state: str
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class DriverHealth:
    ready: bool
    publisher_count: int
    bridge_heartbeat_age_ms: float
    last_publish_echo_age_ms: float
    ack_available: bool
    ack_age_ms: float | None
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class RichRobotState:
    cut_monotonic_ns: int
    reference: ReferenceSample
    onboard: OnboardSample
    health: RobotHealthSample
    causal_reference_body_twist: tuple[float, float, float]
    causal_velocity_valid: bool
    command_ack_age_ms: float | None
    runner_heartbeat_age_ms: float
    clock_offset_ms: float
    clock_sync_locked: bool
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class AttemptIdentity:
    dataset_role: DatasetRole
    attempt_role: AttemptRole
    run_id: str
    session_id: str
    block_id: str
    method_id: str
    scientific_unit_id: str
    unit_type: UnitType
    attempt_uid: str
    attempt_index: int
    retry_of_attempt_uid: str | None
    shift_id: str
    map_id: str


@dataclass(frozen=True)
class ExperimentEvent:
    identity: AttemptIdentity
    event_type: str
    phase: str
    source_timestamp_ns: int | None
    monotonic_ns: int
    payload: Mapping[str, JSONValue]


@dataclass(frozen=True)
class ChangeoverIdentity:
    dataset_role: DatasetRole
    run_id: str
    session_id: str
    block_id: str
    method_id: str
    shift_id: str
    changeover_unit_id: str
    changeover_kind: Literal["APPLY", "RESTORE", "RECOVER_NOMINAL"]
    changeover_attempt_index: int
    changeover_uid: str
    retry_of_changeover_uid: str | None
    parent_changeover_uid: str | None
    action: Literal["apply", "restore"]
    phase: Literal["precheck", "actuate", "postcheck"]


@dataclass(frozen=True)
class ChangeoverEvent:
    identity: ChangeoverIdentity
    event_type: str
    phase: str
    source_timestamp_ns: int | None
    monotonic_ns: int
    payload: Mapping[str, JSONValue]


@dataclass(frozen=True)
class RunLevelEvent:
    run_id: str
    event_type: str
    source_timestamp_ns: int | None
    monotonic_ns: int
    payload: Mapping[str, JSONValue]


@dataclass(frozen=True)
class CommandIntent:
    planned: VelocityCommand
    candidate: VelocityCommand
    safe: VelocityCommand
    model_input: VelocityCommand
    phase: str
    motion_horizon_s: float
    metadata: Mapping[str, JSONValue]


@dataclass(frozen=True)
class CommandProposal:
    planned: VelocityCommand
    candidate: VelocityCommand
    phase: str
    motion_horizon_s: float
    metadata: Mapping[str, JSONValue]


@dataclass(frozen=True)
class LogicalSafetyDecision:
    accepted: bool
    safe_command: VelocityCommand | None
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class P8Sample:
    identity: AttemptIdentity
    phase: str
    sample_index: int
    snapshot: RichRobotState
    intent: CommandIntent
    receipt: CommandReceipt


@dataclass(frozen=True)
class AttemptResult:
    identity: AttemptIdentity
    status: Literal["complete", "pre_measure_abort", "technical_abort", "safety_abort", "timeout"]
    terminal_reason: str
    start_monotonic_ns: int
    end_monotonic_ns: int
    motion_completed: bool
    measurement_constructed: bool
    technical_failure_code: str | None
    serious_safety_event: bool


@dataclass(frozen=True)
class ScientificUnitResult:
    identity: AttemptIdentity
    physical_commit_event_sha256: str
    physical_status: Literal[
        "complete", "pre_measure_abort", "technical_abort", "safety_abort", "timeout"
    ]
    physical_terminal_reason: str
    status: Literal["complete", "pre_measure_abort", "technical_abort", "safety_abort", "timeout"]
    terminal_reason: str
    technical_failure_code: str | None
    observation_sha256: str | None
    observation_available: bool
    observation_valid: bool | None
    prediction_available: bool
    scientific_valid: bool
    primary_invalid_reason: str | None
    invalid_reason_codes: tuple[str, ...]
    planner_decision_path: str | None
    planner_decision_sha256: str | None
    method_state_before_path: str | None
    method_state_before_sha256: str | None
    method_state_after_path: str | None
    method_state_after_sha256: str | None
    shift_state_before_path: str | None
    shift_state_before_sha256: str | None
    shift_state_after_path: str | None
    shift_state_after_sha256: str | None
    nominal_restore_reference_before_path: str | None
    nominal_restore_reference_before_sha256: str | None
    nominal_restore_reference_after_path: str | None
    nominal_restore_reference_after_sha256: str | None
    transition_trace_path: str
    transition_trace_sha256: str
    update_enabled: bool
    model_update_applied: bool
    posterior_transition_kind: Literal["NONE", "MODEL_UPDATE", "ALARM_INFLATION"]
    posterior_transition_factor: float | None
    posterior_before_sha256: str
    posterior_after_sha256: str
    posterior_before_version: int
    posterior_after_version: int
    scientific_outcome: str
    protocol_complete: bool
    retry_permitted: bool
    selected_for_export: bool
    committed_monotonic_ns: int


@dataclass(frozen=True)
class ContentAddressedRef:
    relative_path: str
    semantic_sha256: str
    raw_sha256: str
    size_bytes: int
    schema_version: str


@dataclass(frozen=True)
class BagRangeRef:
    bag_group_id: str
    segment_id: str
    start_monotonic_ns: int
    end_monotonic_ns: int


@dataclass(frozen=True)
class ArtifactRefs:
    attempt_artifact_ref: ContentAddressedRef
    raw_uri: str
    bag_range: BagRangeRef
    video_uri: str | None
    immutable_sha256_by_uri: Mapping[str, str]


@dataclass(frozen=True)
class JournalCommitRef:
    event_id: str
    event_sha256: str


@dataclass(frozen=True)
class PhysicalAttemptCommit:
    result: AttemptResult
    artifacts: ArtifactRefs
    commit: JournalCommitRef


@dataclass(frozen=True)
class SealedBagSegmentRef:
    bag_group_id: str
    segment_id: str
    segment_ordinal: int
    uri: str
    start_monotonic_ns: int
    end_monotonic_ns: int
    segment_sha256: str
    metadata_sha256: str


@dataclass(frozen=True)
class BagRangeInventoryRef:
    path: str
    sha256: str
    inventory_sequence: int
    bag_group_id: str
    through_scientific_unit_id: str


@dataclass(frozen=True)
class ChangeoverMarkerAck:
    result_event_id: str
    result_event_sha256: str
    bag_group_id: str
    segment_id: str
    marker_sequence: int
    marker_sha256: str
    range_start_monotonic_ns: int
    range_end_monotonic_ns: int
    replayed: bool


@dataclass(frozen=True)
class ChangeoverMarkerRecord:
    identity: ChangeoverIdentity
    changeover_attempt_identity_sha256: str
    changeover_phase_identity_sha256: str
    result_event_id: str
    result_event_sha256: str
    evidence_bundle_sha256: str | None
    actuation_receipt_sha256: str | None
    shift_receipt_sha256: str
    monotonic_ns: int


@dataclass(frozen=True)
class NavigationMarkerRecord:
    identity: AttemptIdentity
    event_sequence: int
    event_type: str
    source_timestamp_ns: int
    monotonic_ns: int
    waypoint_index: int | None
    target_xy: tuple[float, float] | None
    terminal_reason: str | None
    navigation_elapsed_s: float
    posterior_sha256: str


@dataclass(frozen=True)
class RecorderReadiness:
    ready: bool
    output_write_once: bool
    free_bytes: int
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class WatchdogReadiness:
    boot_id: str
    status_monotonic_ns: int
    state_sequence: int
    state_sha256: str
    quota_state_sha256: str
    operator_gate_receipt_tail_sha256: str
    active_scope_authorization_sha256: str | None
    last_consumed_reset_authorization_sha256: str | None
    last_reset_target_state_sha256: str | None
    state: str
    ready_to_arm: bool
    zero_confirmed: bool
    robot_stationary: bool
    topic_ages_ms: Mapping[str, float]
    transform_id: str
    transform_sha256: str
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class WatchdogPreflightReceipt:
    watchdog_request_sha256: str
    watchdog_receipt_sha256: str
    checked_monotonic_ns: int
    accepted: bool
    fault_class: Literal["none", "config", "technical", "safety"]
    primary_reason_code: str
    status: WatchdogReadiness


@dataclass(frozen=True)
class StartPoseGateResult:
    identity: AttemptIdentity
    pose_role: Literal["calibration", "map", "context_return"]
    map_id: str
    reference_cut_monotonic_ns: int
    expected_pose_se2: tuple[float, float, float]
    measured_pose_se2: tuple[float, float, float]
    position_error_m: float
    yaw_error_rad: float
    maximum_position_error_m: float
    maximum_yaw_error_rad: float
    stationary_window_s: float
    maximum_stationary_speed_mps: float
    measured_maximum_speed_mps: float
    passed: bool
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class FrozenAttemptPlanning:
    planning_kind: Literal[
        "FIXED_TRIAL", "ADAPTIVE_SAFE_SELECTION", "ADAPTIVE_ALL_REJECTED", "NAV_EPISODE"
    ]
    safety_state_path: str
    safety_state_sha256: str
    safety_boot_id: str
    safety_cut_monotonic_ns: int
    equivalent_motion_s: float
    proposal_sha256: str | None
    planner_history_before_sha256: str
    command_preauthorization_path: str | None
    command_preauthorization_sha256: str | None
    planner_decision_candidate_sha256: str | None


@dataclass(frozen=True)
class PreparedAttempt:
    identity: AttemptIdentity
    execution_mode: Literal["ROBOT_MOTION", "MANUAL_DISARMED"]
    start_pose_gate_result: StartPoseGateResult | None
    start_pose_gate_result_sha256: str | None
    planning: FrozenAttemptPlanning | None
    reservation_event_id: str
    reservation_event_sha256: str
    recorder_attempt_id: str
    raw_uri: str
    bag_group_id: str
    segment_id: str
    prepared_start_monotonic_ns: int
    precheck_start_monotonic_ns: int
    precheck_end_monotonic_ns: int
    precheck_snapshot_sha256: str


@dataclass(frozen=True)
class WatchdogPreflightRequest:
    identity: AttemptIdentity
    prepared_attempt_sha256: str
    source_commit: str
    release_manifest_sha256: str
    resolved_config_sha256: str
    schedule_sha256: str
    reference_extrinsic_path: str
    reference_extrinsic_sha256: str
    required_transform_id: str
    required_transform_sha256: str
    requested_monotonic_ns: int


@dataclass(frozen=True)
class PreflightRequest:
    identity: AttemptIdentity
    context: RobotContext
    prepared_attempt_sha256: str
    source_commit: str
    release_manifest_sha256: str
    resolved_config_sha256: str
    schedule_sha256: str
    reference_extrinsic_path: str
    reference_extrinsic_sha256: str
    required_transform_id: str
    required_transform_sha256: str
    requested_monotonic_ns: int


@dataclass(frozen=True)
class PreflightReport:
    request_sha256: str
    prepared_attempt_sha256: str
    watchdog_request_sha256: str
    watchdog_receipt_sha256: str
    checked_monotonic_ns: int
    ready: bool
    snapshot_cut_monotonic_ns: int
    reference_extrinsic_path: str
    reference_extrinsic_sha256: str
    driver: DriverHealth
    recorder: RecorderReadiness
    watchdog: WatchdogReadiness
    hashes_verified: bool
    schedule_unit_authorized: bool
    context_matches: bool
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class ScopeAuthorizationRequest:
    scope_authorization_id: str
    authorization_purpose: Literal[
        "PRIMARY_BATCH", "RERUN_TECH", "RESUME_RENEWAL", "CONDITIONAL_SENTINEL", "CONTEXT_RETURN"
    ]
    cli_arm_requested: bool
    run_id: str
    session_id: str
    shift_id: str
    scope_id: str
    parent_scope_authorization_sha256: str | None
    lineage_root_scope_authorization_sha256: str | None
    retry_request_uuid: str | None
    activation_event_sha256: str | None
    eligibility_checkpoint_sha256: str
    eligibility_journal_tail_sha256: str
    allowed_scientific_unit_ids: tuple[str, ...]
    source_commit: str
    config_sha256: str
    schedule_sha256: str
    issued_monotonic_ns: int
    expires_monotonic_ns: int
    maximum_attempts: int


@dataclass(frozen=True)
class ScopeAuthorization:
    request: ScopeAuthorizationRequest
    scope_request_sha256: str
    operator_id: str
    safety_operator_id: str
    operator_gate_receipt_sha256: str


@dataclass(frozen=True)
class OperatorGateReceipt:
    receipt_id: str
    receipt_sequence: int
    action: str
    identity_kind: Literal["scope", "attempt", "changeover", "context_return", "reset"]
    identity_id: str
    operator_id: str
    safety_operator_id: str
    operator_approval_path: str
    operator_approval_sha256: str
    safety_operator_approval_path: str
    safety_operator_approval_sha256: str
    accepted: bool
    referenced_report_sha256: str
    evidence_sha256: str | None
    payload_schema: Literal[
        "p8.gate.scope.v1",
        "p8.gate.attempt.v1",
        "p8.gate.changeover.v1",
        "p8.gate.context-return.v1",
        "p8.gate.reset.v1",
    ]
    payload: Mapping[str, JSONValue]
    payload_sha256: str
    created_utc: str
    created_monotonic_ns: int
    previous_receipt_sha256: str
    receipt_sha256: str


@dataclass(frozen=True)
class ArmAuthorization:
    authorization_id: str
    scope_authorization_sha256: str
    identity: AttemptIdentity
    prepared_attempt_sha256: str
    preflight_report_sha256: str
    watchdog_receipt_sha256: str
    start_pose_gate_result_sha256: str
    attempt_gate_receipt_sha256: str
    issued_monotonic_ns: int
    expires_monotonic_ns: int


@dataclass(frozen=True)
class ArmLease:
    lease_id: str
    authorization_sha256: str
    run_id: str
    attempt_uid: str
    issued_monotonic_ns: int
    expires_monotonic_ns: int


@dataclass(frozen=True)
class ResetAuthorizationRequest:
    robot_id: str
    reason: str
    robot_stationary_confirmed: bool
    latch_reason: str
    watchdog_state_before_reset: Literal["TECH_ABORT_DISARMED", "SAFETY_ABORT_LATCHED"]
    watchdog_boot_id: str
    watchdog_state_sequence: int
    watchdog_state_sha256: str
    issued_monotonic_ns: int
    expires_monotonic_ns: int


@dataclass(frozen=True)
class ResetAuthorization:
    request: ResetAuthorizationRequest
    reset_request_sha256: str
    operator_id: str
    safety_operator_id: str
    operator_gate_receipt_sha256: str


class SafetyFault(RuntimeError):
    def __init__(self, code: str, *, serious: bool, message: str = "") -> None:
        super().__init__(message or code)
        self.code = code
        self.serious = serious


class TechnicalFault(RuntimeError):
    def __init__(self, code: str, message: str = "") -> None:
        super().__init__(message or code)
        self.code = code


class MonotonicClock(Protocol):
    def now_ns(self) -> int: ...

    def sleep_until_ns(self, deadline_ns: int) -> None: ...


class Go2CommandDriver(Protocol):
    def publish(
        self,
        identity: AttemptIdentity,
        lease: ArmLease,
        intent: CommandIntent,
        *,
        lease_deadline_ns: int,
    ) -> CommandReceipt: ...

    def publish_zero(self, reason: str) -> CommandReceipt: ...

    def enter_safe_mode(self, reason: str) -> CommandReceipt: ...

    def health(self, now_ns: int) -> DriverHealth: ...


class SensorSnapshotReader(Protocol):
    def latest_cut(self, cut_monotonic_ns: int) -> RichRobotState: ...


class IndependentReferenceReader(Protocol):
    def latest(self, now_ns: int) -> ReferenceSample: ...

    def window(
        self, start_monotonic_ns: int, end_monotonic_ns: int
    ) -> tuple[ReferenceSample, ...]: ...


class AttemptRecorder(Protocol):
    def stable_attempt_id(self) -> str: ...

    def open_segment_id(self) -> str: ...

    def open_raw_uri(self) -> str: ...

    def mark(self, event: ExperimentEvent) -> None: ...

    def mark_navigation(self, marker: NavigationMarkerRecord) -> None: ...

    def append_sample(self, sample: P8Sample) -> None: ...

    def finalize(self, result: AttemptResult) -> ArtifactRefs: ...


class P8Recorder(Protocol):
    def readiness(self) -> RecorderReadiness: ...

    def ensure_group_open(self, bag_group_id: str) -> None: ...

    def begin_attempt(
        self,
        identity: AttemptIdentity,
        *,
        precheck_start_monotonic_ns: int,
        precheck_end_monotonic_ns: int,
        precheck_snapshot_sha256: str,
    ) -> AttemptRecorder: ...

    def snapshot_bag_range_inventory(
        self,
        *,
        through_identity: AttemptIdentity,
        physical_commit_event_sha256: str,
    ) -> BagRangeInventoryRef: ...

    def commit_changeover_marker(
        self, result_commit: JournalCommitRef, marker: ChangeoverMarkerRecord
    ) -> ChangeoverMarkerAck: ...

    def seal_group(self, bag_group_id: str) -> tuple[SealedBagSegmentRef, ...]: ...


class P8Journal(Protocol):
    def reserve_attempt_and_fsync(self, identity: AttemptIdentity) -> JournalCommitRef: ...

    def append_and_fsync(
        self, event: ExperimentEvent | ChangeoverEvent | RunLevelEvent
    ) -> JournalCommitRef: ...


class P8SafetyPort(Protocol):
    def monitor_state(self, state: RichRobotState) -> LogicalSafetyDecision: ...

    def preauthorize_trial(
        self,
        command: VelocityCommand,
        state: RichRobotState,
        *,
        equivalent_motion_s: float,
        logical_history: tuple[VelocityCommand, ...],
    ) -> LogicalSafetyDecision: ...

    def evaluate_logical(
        self,
        proposal: CommandProposal,
        state: RichRobotState,
        *,
        dt_s: float,
        logical_history: tuple[VelocityCommand, ...],
    ) -> LogicalSafetyDecision: ...


class WatchdogClient(Protocol):
    def readiness(self, now_ns: int) -> WatchdogReadiness: ...

    def run_preflight(self, request: WatchdogPreflightRequest) -> WatchdogPreflightReceipt: ...

    def register_scope_authorization(self, authorization: ScopeAuthorization) -> str: ...

    def register_operator_gate_receipt(self, receipt: OperatorGateReceipt) -> str: ...

    def operator_gate_receipt_tail(self) -> tuple[int, str]: ...

    def arm(self, authorization: ArmAuthorization, identity: AttemptIdentity) -> ArmLease: ...

    def disarm(self, reason: str) -> ZeroReceipt: ...

    def begin_execution(self, identity: AttemptIdentity, lease_id: str) -> None: ...

    def complete_execution(self, reason: str) -> ZeroReceipt: ...

    def heartbeat(
        self,
        heartbeat_sequence: int,
        *,
        command_sequence: int | None,
        lease_deadline_ns: int | None,
    ) -> None: ...

    def latch_abort(self, reason: str, *, serious: bool) -> ZeroReceipt: ...

    def technical_abort(self, reason: str) -> ZeroReceipt: ...

    def reset_latch(self, authorization: ResetAuthorization) -> WatchdogReadiness: ...

    def acknowledge_technical_abort(
        self, authorization: ResetAuthorization
    ) -> WatchdogReadiness: ...


class OperatorGate(Protocol):
    def check_start_pose(
        self,
        identity: AttemptIdentity,
        *,
        pose_role: Literal["calibration", "map", "context_return"],
        map_id: str,
    ) -> StartPoseGateResult: ...

    def authorize_scope(self, request: ScopeAuthorizationRequest) -> ScopeAuthorization: ...

    def authorize_attempt(
        self,
        identity: AttemptIdentity,
        report: PreflightReport,
        *,
        scope_authorization: ScopeAuthorization,
        start_pose_gate: StartPoseGateResult,
    ) -> ArmAuthorization: ...

    def authorize_context_return(
        self,
        identity: AttemptIdentity,
        *,
        return_mode: Literal["manual_reposition_disarmed", "approved_controlled_return"],
        trajectory_sha256: str | None,
    ) -> OperatorGateReceipt: ...

    def authorize_changeover(
        self, identity: ChangeoverIdentity, *, evidence_sha256: str
    ) -> OperatorGateReceipt: ...

    def authorize_reset(self, request: ResetAuthorizationRequest) -> ResetAuthorization: ...

    def load_receipt(self, receipt_sha256: str) -> OperatorGateReceipt: ...


class CommandSession(Protocol):
    def snapshot(self) -> RichRobotState: ...

    def publish_tick(
        self,
        proposal: CommandProposal,
        *,
        controller_cut_monotonic_ns: int,
        scheduler_deadline_ns: int,
    ) -> CommandReceipt: ...

    def stabilize_zero(self, *, duration_s: float, first_deadline_ns: int) -> tuple[int, int]: ...

    def assess_online_serious_event(self, reason: str) -> bool: ...

    def close(self, terminal_reason: str) -> PhysicalAttemptCommit: ...

    def abort(
        self,
        reason: str,
        *,
        kind: Literal["safety", "technical", "operator_cancel", "internal_fault"],
        serious: bool = False,
    ) -> PhysicalAttemptCommit: ...


class ContinuousCommandBackend(Protocol):
    def open_command_session(
        self, prepared: PreparedAttempt, context: RobotContext, lease: ArmLease
    ) -> CommandSession: ...


class P8ExecutionBackend(RobotBackend, ContinuousCommandBackend, Protocol):
    def prepare_attempt(
        self,
        identity: AttemptIdentity,
        context: RobotContext,
        start_pose_gate: StartPoseGateResult,
        planning: FrozenAttemptPlanning,
    ) -> PreparedAttempt: ...

    def abandon_prepared_attempt(
        self,
        prepared: PreparedAttempt,
        *,
        reason: str,
        kind: Literal["technical", "safety", "operator_cancel", "internal_fault"],
        technical_failure_code: str | None,
    ) -> PhysicalAttemptCommit: ...

    def preflight(self, request: PreflightRequest) -> PreflightReport: ...

    def arm(self, authorization: ArmAuthorization, identity: AttemptIdentity) -> ArmLease: ...

    def bind_prepared_attempt(self, prepared: PreparedAttempt, lease: ArmLease) -> None: ...

    def reset(self, context: RobotContext) -> None: ...

    def get_state(self) -> RobotState: ...

    def execute_trial(self, command: VelocityCommand, policy: TrialPolicy) -> RawTrialData: ...

    def emergency_stop(self, reason: str) -> None: ...
