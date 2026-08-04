"""Stage-blind P8-SHIFT policy, sequence plans, recovery, and sentinels."""

from __future__ import annotations

import copy
import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, replace
from types import MappingProxyType
from typing import Literal, TypeAlias, cast

import numpy as np
from numpy.typing import NDArray

from calibagent.core.models.bayesian import BayesianBasisModel
from calibagent.core.shift.detector import (
    DomainShiftConfig,
    DomainShiftDetector,
    DomainShiftState,
    ShiftDetection,
)
from calibagent.hardware.go2.methods import SHIFT_METHOD_IDS
from calibagent.hardware.go2.schedule import SHIFT_IDS, ScheduleRow
from calibagent.interfaces.types import (
    PredictiveDistribution,
    RobotContext,
    TrialObservation,
    VelocityCommand,
)

JSONScalar: TypeAlias = str | int | float | bool | None
ShiftMethod: TypeAlias = Literal["frozen", "passive", "full"]
ShiftStage: TypeAlias = Literal[
    "PRE_CAL", "PRE_MONITOR", "POST_MONITOR", "RECOVERY", "VALID", "SENTINEL"
]


def _finite_vector(value: Sequence[float], size: int, name: str) -> tuple[float, ...]:
    result = tuple(float(item) for item in value)
    if len(result) != size or not all(math.isfinite(item) for item in result):
        raise ValueError(f"{name} must contain {size} finite values")
    return result


def _covariance(
    value: Sequence[float], name: str, *, require_psd: bool = True
) -> NDArray[np.float64]:
    flat = np.asarray(value, dtype=np.float64)
    if flat.shape != (9,) or not np.all(np.isfinite(flat)):
        raise ValueError(f"{name} must be a finite row-major 3x3 covariance")
    matrix = flat.reshape(3, 3)
    symmetric = 0.5 * (matrix + matrix.T)
    if not np.allclose(matrix, symmetric, rtol=1e-12, atol=1e-12):
        raise ValueError(f"{name} must be symmetric")
    if require_psd and float(np.min(np.linalg.eigvalsh(symmetric))) < -1e-12:
        raise ValueError(f"{name} must be positive semidefinite")
    return symmetric


@dataclass(frozen=True)
class PolicyObservation:
    command: tuple[float, float, float]
    command_duration_s: float
    command_frame: Literal["base"]
    mean_velocity: tuple[float, float, float]
    observation_covariance: tuple[float, ...]
    timestamps_s: tuple[float, float]
    quality: Mapping[str, JSONScalar]
    valid: bool
    invalid_reason_codes: tuple[str, ...]

    def __post_init__(self) -> None:
        _finite_vector(self.command, 3, "policy command")
        _finite_vector(self.mean_velocity, 3, "policy mean velocity")
        _covariance(self.observation_covariance, "policy observation covariance")
        if (
            not math.isfinite(self.command_duration_s)
            or self.command_duration_s <= 0.0
            or len(self.timestamps_s) != 2
            or not all(math.isfinite(value) for value in self.timestamps_s)
            or self.timestamps_s[1] < self.timestamps_s[0]
        ):
            raise ValueError("policy duration or timestamps are invalid")
        quality = dict(self.quality)
        if bool(quality.get("valid")) != self.valid:
            raise ValueError("policy quality.valid must equal the top-level valid flag")
        if any(
            isinstance(value, float) and not math.isfinite(value) for value in quality.values()
        ):
            raise ValueError("policy quality contains a non-finite value")
        object.__setattr__(self, "quality", MappingProxyType(quality))
        if self.valid and self.invalid_reason_codes:
            raise ValueError("valid policy observations cannot have invalid reason codes")
        if not self.valid and not self.invalid_reason_codes:
            raise ValueError("invalid policy observations require reason codes")


def blind_policy_observation(
    observation: TrialObservation, *, invalid_reason_codes: tuple[str, ...] = ()
) -> PolicyObservation:
    """Copy a full observation into the only view accepted by SHIFT policy."""

    valid = observation.valid
    reasons = () if valid else invalid_reason_codes
    if not valid and not reasons:
        reasons = ("MEASUREMENT_QUALITY_INVALID",)
    mean = tuple(float(value) for value in observation.mean_velocity)
    return PolicyObservation(
        command=(
            observation.command.vx,
            observation.command.vy,
            observation.command.wz,
        ),
        command_duration_s=observation.command.duration_s,
        command_frame="base",
        mean_velocity=(mean[0], mean[1], mean[2]),
        observation_covariance=tuple(float(value) for value in observation.covariance.ravel()),
        timestamps_s=observation.timestamps,
        quality=dict(observation.quality),
        valid=valid,
        invalid_reason_codes=reasons,
    )


class BlindModelAdapter:
    """Bayesian model API that never accepts or returns a physical context."""

    def __init__(self, model: BayesianBasisModel) -> None:
        self._model = model

    @property
    def posterior_version(self) -> int:
        return self._model.posterior_version

    @property
    def model_id(self) -> str:
        return self._model.model_id

    def detached_copy(self) -> BlindModelAdapter:
        return BlindModelAdapter(copy.deepcopy(self._model))

    def update(self, observation: PolicyObservation) -> None:
        if not observation.valid:
            raise ValueError("invalid blind observations cannot update the posterior")
        quality: dict[str, float | bool | str] = {}
        for key, value in observation.quality.items():
            if value is None:
                raise ValueError("blind model quality cannot contain null values")
            quality[key] = float(value) if isinstance(value, int) and not isinstance(value, bool) else value
        quality["valid"] = True
        self._model.update(
            TrialObservation(
                command=VelocityCommand(
                    *observation.command,
                    observation.command_duration_s,
                    observation.command_frame,
                ),
                mean_velocity=np.asarray(observation.mean_velocity, dtype=np.float64),
                covariance=np.asarray(
                    observation.observation_covariance, dtype=np.float64
                ).reshape(3, 3),
                timestamps=observation.timestamps_s,
                context=RobotContext("BLINDED", 0.0, 1.0, "BLINDED", "BLINDED"),
                quality=quality,
                safety_events=[],
                raw_ref=None,
            )
        )

    def predict(self, command: Sequence[float]) -> PredictiveDistribution:
        values = np.asarray(_finite_vector(command, 3, "blind prediction command"))
        return self._model.predict(values)

    def predict_batch(
        self, commands: Sequence[Sequence[float]], *, include_noise: bool = True
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        values = np.asarray(commands, dtype=np.float64)
        if values.ndim != 2 or values.shape[1:] != (3,) or not np.all(np.isfinite(values)):
            raise ValueError("blind batch commands must have shape (n, 3) and be finite")
        means, variances = self._model.predict_batch(values, include_noise=include_noise)
        return means.copy(), variances.copy()

    def inflate_covariance(self, factor: float) -> None:
        self._model.inflate_posterior(factor)


@dataclass(frozen=True)
class ResidualEvidence:
    residual: tuple[float, float, float]
    prediction_covariance: tuple[float, ...]
    observation_covariance: tuple[float, ...]
    innovation_covariance: tuple[float, ...]
    scheduled_monitor_index: int

    def __post_init__(self) -> None:
        _finite_vector(self.residual, 3, "monitor residual")
        prediction = _covariance(self.prediction_covariance, "prediction covariance")
        observation = _covariance(self.observation_covariance, "observation covariance")
        innovation = _covariance(self.innovation_covariance, "innovation covariance")
        if not np.allclose(innovation, prediction + observation, rtol=1e-12, atol=1e-12):
            raise ValueError("innovation covariance is not prediction plus observation")
        if self.scheduled_monitor_index < 1:
            raise ValueError("scheduled monitor index must be positive")


def build_residual_evidence(
    model: BlindModelAdapter,
    observation: PolicyObservation,
    *,
    scheduled_monitor_index: int,
) -> ResidualEvidence:
    if not observation.valid:
        raise ValueError("invalid observations have a scheduled gap, not residual evidence")
    prediction = model.predict(observation.command)
    prediction_covariance = 0.5 * (prediction.covariance + prediction.covariance.T)
    observation_covariance = _covariance(
        observation.observation_covariance, "observation covariance"
    )
    innovation = prediction_covariance + observation_covariance
    residual = np.asarray(observation.mean_velocity) - prediction.mean
    residual_values = tuple(float(value) for value in residual)
    return ResidualEvidence(
        (residual_values[0], residual_values[1], residual_values[2]),
        tuple(float(value) for value in prediction_covariance.ravel()),
        observation.observation_covariance,
        tuple(float(value) for value in innovation.ravel()),
        scheduled_monitor_index,
    )


@dataclass(frozen=True)
class ValidationSlot:
    scheduled_index: int
    observation_sha256: str | None
    observation_available: bool
    observation_valid: bool | None
    q_mps_equivalent_squared: float
    invalid_reason: str | None

    def __post_init__(self) -> None:
        if self.scheduled_index < 1 or not math.isfinite(self.q_mps_equivalent_squared):
            raise ValueError("validation slot index or q is invalid")
        if self.q_mps_equivalent_squared < 0.0:
            raise ValueError("validation q cannot be negative")
        if self.observation_available:
            if self.observation_valid is None or self.observation_sha256 is None:
                raise ValueError("available validation slots require validity and hash")
        elif self.observation_valid is not None or self.observation_sha256 is not None:
            raise ValueError("unavailable validation slots cannot claim validity or a hash")
        if self.observation_valid is True and self.invalid_reason is not None:
            raise ValueError("valid validation slots cannot have an invalid reason")
        if self.observation_valid is not True and self.invalid_reason is None:
            raise ValueError("invalid or unavailable validation slots require a reason")


@dataclass(frozen=True)
class ShiftPolicyState:
    detector_state: DomainShiftState
    alarm_handled: bool
    recovered_at: int | None
    rolling_validation_slots: tuple[ValidationSlot, ...]

    def __post_init__(self) -> None:
        if self.recovered_at is not None and not 4 <= self.recovered_at <= 12:
            raise ValueError("recovered_at must be a validation index from 4 through 12")
        if len(self.rolling_validation_slots) > 4:
            raise ValueError("rolling validation state cannot retain more than four slots")


@dataclass(frozen=True)
class MonitorCandidate:
    model: BlindModelAdapter
    policy_state: ShiftPolicyState
    detection: ShiftDetection | None
    posterior_transition_kind: Literal["NONE", "ALARM_INFLATION"]
    posterior_transition_factor: float | None


@dataclass(frozen=True)
class RecoveryDecision:
    recovery_index: int
    command: tuple[float, float, float]
    source: Literal["post_recovery_monitor", "active", "fixed"]
    update_enabled: bool


@dataclass(frozen=True)
class RollingValidationResult:
    scheduled_index: int
    rolling_rmse_mps_equivalent: float
    recovery_qualified: bool
    recovered_at: int | None
    slots: tuple[ValidationSlot, ...]


class ShiftPolicy:
    """Policy boundary whose public API contains no shift/stage/context identity."""

    def __init__(
        self,
        method_id: ShiftMethod,
        detector_config: DomainShiftConfig,
        *,
        inflation_factor: float = 8.0,
        invalid_penalty: float = 0.25,
    ) -> None:
        if method_id not in SHIFT_METHOD_IDS:
            raise ValueError(f"unknown SHIFT method: {method_id}")
        if not math.isfinite(inflation_factor) or inflation_factor <= 1.0:
            raise ValueError("posterior inflation factor must be finite and greater than one")
        if not math.isfinite(invalid_penalty) or invalid_penalty <= 0.0:
            raise ValueError("validation invalid penalty must be finite and positive")
        self.method_id = method_id
        self.detector_config = detector_config
        self.inflation_factor = inflation_factor
        self.invalid_penalty = invalid_penalty

    def fresh_state(self) -> ShiftPolicyState:
        return ShiftPolicyState(DomainShiftDetector(self.detector_config).state, False, None, ())

    def monitor(
        self,
        prior: ShiftPolicyState,
        model: BlindModelAdapter,
        evidence: ResidualEvidence | None,
        *,
        scheduled_monitor_index: int,
    ) -> MonitorCandidate:
        detector = DomainShiftDetector.from_state(prior.detector_state, self.detector_config)
        candidate_model = model.detached_copy()
        detection: ShiftDetection | None = None
        if evidence is None:
            detector.mark_scheduled_gap(trial=scheduled_monitor_index)
        else:
            if evidence.scheduled_monitor_index != scheduled_monitor_index:
                raise ValueError("residual evidence scheduled index differs from the monitor")
            detection = detector.update(
                np.asarray(evidence.residual, dtype=np.float64),
                np.asarray(evidence.innovation_covariance, dtype=np.float64).reshape(3, 3),
                trial=scheduled_monitor_index,
            )
        alarm_handled = prior.alarm_handled
        kind: Literal["NONE", "ALARM_INFLATION"] = "NONE"
        factor: float | None = None
        if detection is not None and detection.alarm and not alarm_handled:
            if self.method_id in {"passive", "full"}:
                candidate_model.inflate_covariance(self.inflation_factor)
                kind = "ALARM_INFLATION"
                factor = self.inflation_factor
            alarm_handled = True
        state = replace(prior, detector_state=detector.state, alarm_handled=alarm_handled)
        return MonitorCandidate(candidate_model, state, detection, kind, factor)

    def recovery_decision(
        self,
        prior: ShiftPolicyState,
        *,
        recovery_index: int,
        passive_commands: Sequence[Sequence[float]],
        active_selector: Callable[[], Sequence[float]],
    ) -> RecoveryDecision:
        if not 1 <= recovery_index <= 12 or len(passive_commands) != 12:
            raise ValueError("SHIFT recovery requires an index and exactly twelve passive rows")
        detector_latched = prior.detector_state.latched
        if prior.recovered_at is not None:
            command = passive_commands[recovery_index - 1]
            source: Literal["post_recovery_monitor", "active", "fixed"] = (
                "post_recovery_monitor"
            )
            update_enabled = False
        elif self.method_id == "full" and detector_latched:
            command = active_selector()
            source = "active"
            update_enabled = True
        else:
            command = passive_commands[recovery_index - 1]
            source = "fixed"
            update_enabled = self.method_id == "passive" and detector_latched
        values = _finite_vector(command, 3, "recovery command")
        return RecoveryDecision(
            recovery_index,
            (values[0], values[1], values[2]),
            source,
            update_enabled,
        )

    def update_recovery(
        self,
        model: BlindModelAdapter,
        observation: PolicyObservation,
        decision: RecoveryDecision,
        *,
        detector_latched: bool,
    ) -> BlindModelAdapter:
        candidate = model.detached_copy()
        if (
            self.method_id in {"passive", "full"}
            and detector_latched
            and decision.update_enabled
            and observation.valid
        ):
            candidate.update(observation)
        return candidate

    def append_validation(
        self,
        prior: ShiftPolicyState,
        *,
        scheduled_index: int,
        observation_sha256: str | None,
        observation_available: bool,
        observation_valid: bool | None,
        residual: Sequence[float] | None,
        invalid_reason: str | None,
        target_rmse: float,
    ) -> RollingValidationResult:
        previous_index = (
            prior.rolling_validation_slots[-1].scheduled_index
            if prior.rolling_validation_slots
            else 0
        )
        if scheduled_index != previous_index + 1:
            raise ValueError("rolling validation indices must be scheduled and consecutive")
        if observation_available and observation_valid:
            if residual is None:
                raise ValueError("valid validation observations require a residual")
            values = _finite_vector(residual, 3, "validation residual")
            q = (values[0] ** 2 + values[1] ** 2 + (0.30 * values[2]) ** 2) / 3.0
        else:
            q = self.invalid_penalty**2
            if invalid_reason is None:
                invalid_reason = "ATTEMPT_ABORTED_BEFORE_OBSERVATION"
        slot = ValidationSlot(
            scheduled_index,
            observation_sha256,
            observation_available,
            observation_valid,
            q,
            invalid_reason,
        )
        slots = (*prior.rolling_validation_slots, slot)[-4:]
        rmse = math.sqrt(sum(item.q_mps_equivalent_squared for item in slots) / len(slots))
        consecutive = tuple(item.scheduled_index for item in slots) == tuple(
            range(scheduled_index - len(slots) + 1, scheduled_index + 1)
        )
        qualified = bool(
            scheduled_index >= 4
            and len(slots) == 4
            and consecutive
            and all(item.observation_available and item.observation_valid for item in slots)
            and rmse <= target_rmse
        )
        recovered_at = prior.recovered_at
        if recovered_at is None and qualified:
            recovered_at = scheduled_index
        return RollingValidationResult(
            scheduled_index, rmse, qualified, recovered_at, slots
        )


@dataclass(frozen=True)
class PreMonitorTarget:
    pre_monitor_rmse_mps_equivalent: float
    target_rmse_mps_equivalent: float
    recovery_eligible: bool


def pre_monitor_target(slots: Sequence[ValidationSlot]) -> PreMonitorTarget:
    if len(slots) != 4 or tuple(slot.scheduled_index for slot in slots) != (1, 2, 3, 4):
        raise ValueError("pre-monitor target requires exactly four scheduled slots")
    rmse = math.sqrt(sum(slot.q_mps_equivalent_squared for slot in slots) / 4.0)
    return PreMonitorTarget(
        rmse,
        float(np.clip(rmse * 1.30, 0.075, 0.140)),
        all(slot.observation_available and slot.observation_valid for slot in slots),
    )


@dataclass(frozen=True)
class ShiftSequenceUnit:
    scientific_unit_id: str
    stage: ShiftStage
    stage_index: int
    primary_motion: bool
    initial_planned_sentinel: bool


def materialize_shift_sequence(row: ScheduleRow) -> tuple[ShiftSequenceUnit, ...]:
    if row.shift_id not in SHIFT_IDS or row.method_id not in SHIFT_METHOD_IDS:
        raise ValueError("SHIFT sequence row has an invalid shift or method")
    units: list[ShiftSequenceUnit] = []
    for unit_id in row.planned_unit_ids:
        matched = [stage for stage in ("PRE_CAL", "PRE_MONITOR", "POST_MONITOR", "RECOVERY", "VALID") if f"/{stage}/" in unit_id]
        if matched:
            stage = cast(ShiftStage, matched[0])
            units.append(
                ShiftSequenceUnit(unit_id, stage, int(unit_id.rsplit("/", 1)[1]), True, False)
            )
        elif "/SENTINEL/SET_01/" in unit_id:
            units.append(
                ShiftSequenceUnit(
                    unit_id, "SENTINEL", int(unit_id.rsplit("/", 1)[1]), False, True
                )
            )
        else:
            raise ValueError(f"unknown SHIFT sequence unit: {unit_id}")
    expected = (
        ("PRE_CAL", 12),
        ("PRE_MONITOR", 4),
        ("POST_MONITOR", 5),
        ("RECOVERY", 12),
        ("VALID", 12),
        ("SENTINEL", 2),
    )
    if tuple((stage, sum(unit.stage == stage for unit in units)) for stage, _ in expected) != expected:
        raise ValueError("SHIFT sequence does not contain the exact 45+2 frozen units")
    frozen_stage_order = (
        *("PRE_CAL" for _ in range(12)),
        *("PRE_MONITOR" for _ in range(4)),
        *("POST_MONITOR" for _ in range(5)),
        *(stage for _ in range(12) for stage in ("RECOVERY", "VALID")),
        "SENTINEL",
        "SENTINEL",
    )
    if tuple(unit.stage for unit in units) != frozen_stage_order:
        raise ValueError("SHIFT recovery and validation units are not strictly interleaved")
    return tuple(units)


@dataclass(frozen=True)
class ShiftPlanSummary:
    dataset_role: Literal["DEV", "CONFIRM"]
    shifts: int
    blocks_per_shift: int
    methods: int
    sequences: int
    primary_motion_trials: int
    initial_planned_restore_sentinel_units: int
    planned_motion_units: int


def build_shift_plan(rows: Sequence[ScheduleRow]) -> ShiftPlanSummary:
    if not rows:
        raise ValueError("SHIFT plan requires schedule rows")
    role = rows[0].dataset_role
    if role not in {"DEV", "CONFIRM"} or any(row.dataset_role != role for row in rows):
        raise ValueError("SHIFT plan rows must share one supported dataset role")
    keys = {(row.shift_id, row.block_id, row.method_id) for row in rows}
    if len(keys) != len(rows):
        raise ValueError("SHIFT plan contains duplicate sequence identities")
    sequences = [materialize_shift_sequence(row) for row in rows]
    primary = sum(unit.primary_motion for sequence in sequences for unit in sequence)
    sentinels = sum(unit.initial_planned_sentinel for sequence in sequences for unit in sequence)
    blocks_by_shift = {
        shift_id: len({row.block_id for row in rows if row.shift_id == shift_id})
        for shift_id in SHIFT_IDS
    }
    if len(set(blocks_by_shift.values())) != 1:
        raise ValueError("SHIFT plan blocks are not balanced across shifts")
    summary = ShiftPlanSummary(
        role,
        len({row.shift_id for row in rows}),
        next(iter(blocks_by_shift.values())),
        len({row.method_id for row in rows}),
        len(rows),
        primary,
        sentinels,
        primary + sentinels,
    )
    expected = (
        (4, 5, 3, 60, 2700, 120, 2820)
        if role == "DEV"
        else (4, 20, 3, 240, 10800, 480, 11280)
    )
    actual = (
        summary.shifts,
        summary.blocks_per_shift,
        summary.methods,
        summary.sequences,
        summary.primary_motion_trials,
        summary.initial_planned_restore_sentinel_units,
        summary.planned_motion_units,
    )
    if actual != expected:
        raise ValueError(f"SHIFT plan cardinality differs: actual={actual}, expected={expected}")
    return summary


@dataclass(frozen=True)
class NominalRestoreThresholds:
    maximum_joint_rmse_mps_equivalent: float
    maximum_abs_axis_residual_vx_vy_wz: tuple[float, float, float]
    maximum_start_position_error_m: float
    maximum_start_yaw_error_rad: float
    maximum_stationary_speed_mps: float
    maximum_reference_gap_s: float
    required_control_mode: str
    required_gait_id: str
    forbid_any_safety_event: bool = True

    def __post_init__(self) -> None:
        values = (
            self.maximum_joint_rmse_mps_equivalent,
            *self.maximum_abs_axis_residual_vx_vy_wz,
            self.maximum_start_position_error_m,
            self.maximum_start_yaw_error_rad,
            self.maximum_stationary_speed_mps,
            self.maximum_reference_gap_s,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in values):
            raise ValueError("nominal restore thresholds must be finite and positive")
        if not self.required_control_mode or not self.required_gait_id:
            raise ValueError("nominal restore mode and gait cannot be empty")


@dataclass(frozen=True)
class SentinelEndpointEvidence:
    observation_valid: bool
    residual: tuple[float, float, float]
    start_position_error_m: float
    start_yaw_error_rad: float
    maximum_stationary_speed_mps: float
    reference_gap_s: float
    control_mode: str
    gait_id: str
    safety_event: bool


@dataclass(frozen=True)
class SentinelSetVerdict:
    verification_set_id: int
    set_passed: bool
    joint_rmse_mps_equivalent: float
    maximum_abs_axis_residual_vx_vy_wz: tuple[float, float, float]
    reason_codes: tuple[str, ...]


def evaluate_nominal_restore_set(
    verification_set_id: int,
    endpoints: Sequence[SentinelEndpointEvidence],
    thresholds: NominalRestoreThresholds,
) -> SentinelSetVerdict:
    if verification_set_id < 1 or len(endpoints) != 2:
        raise ValueError("nominal restore verification requires one ID and two sentinels")
    residual = np.asarray([endpoint.residual for endpoint in endpoints], dtype=np.float64)
    if residual.shape != (2, 3) or not np.all(np.isfinite(residual)):
        raise ValueError("sentinel residuals must be a finite 2x3 matrix")
    equivalent = residual.copy()
    equivalent[:, 2] *= 0.30
    joint_rmse = float(np.sqrt(np.mean(equivalent**2)))
    axis_maximum = np.max(np.abs(residual), axis=0)
    reasons: list[str] = []
    if not all(endpoint.observation_valid for endpoint in endpoints):
        reasons.append("SENTINEL_OBSERVATION_INVALID")
    if joint_rmse > thresholds.maximum_joint_rmse_mps_equivalent:
        reasons.append("SENTINEL_JOINT_RMSE_HIGH")
    if np.any(axis_maximum > np.asarray(thresholds.maximum_abs_axis_residual_vx_vy_wz)):
        reasons.append("SENTINEL_AXIS_RESIDUAL_HIGH")
    if any(
        endpoint.start_position_error_m > thresholds.maximum_start_position_error_m
        or endpoint.start_yaw_error_rad > thresholds.maximum_start_yaw_error_rad
        or endpoint.maximum_stationary_speed_mps > thresholds.maximum_stationary_speed_mps
        or endpoint.reference_gap_s > thresholds.maximum_reference_gap_s
        or endpoint.control_mode != thresholds.required_control_mode
        or endpoint.gait_id != thresholds.required_gait_id
        or (thresholds.forbid_any_safety_event and endpoint.safety_event)
        for endpoint in endpoints
    ):
        reasons.append("SENTINEL_ENDPOINT_GATE_FAILED")
    return SentinelSetVerdict(
        verification_set_id,
        not reasons,
        joint_rmse,
        (float(axis_maximum[0]), float(axis_maximum[1]), float(axis_maximum[2])),
        tuple(reasons),
    )


@dataclass(frozen=True)
class SentinelActivationDecision:
    next_verification_set_id: int | None
    activated_conditional_units: tuple[str, ...]
    exhausted: bool


def next_sentinel_verification_set(
    row: ScheduleRow,
    verdict: SentinelSetVerdict,
    *,
    maximum_verification_sets: int,
) -> SentinelActivationDecision:
    if verdict.set_passed:
        return SentinelActivationDecision(None, (), False)
    next_set = verdict.verification_set_id + 1
    if next_set > maximum_verification_sets:
        return SentinelActivationDecision(None, (), True)
    token = f"/SENTINEL/SET_{next_set:02d}/"
    units = tuple(unit for unit in row.conditional_sentinel_unit_ids if token in unit)
    if len(units) != 2:
        raise ValueError("conditional sentinel registry lacks the complete next set")
    return SentinelActivationDecision(next_set, units, False)
