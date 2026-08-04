"""Locked same-cut fusion of independent reference and onboard state."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from threading import RLock
from typing import TypeVar

from calibagent.hardware.go2.contracts import (
    OnboardSample,
    ReferenceSample,
    RichRobotState,
    RobotHealthSample,
    TechnicalFault,
)
from calibagent.hardware.go2.reference import estimate_body_twist_causal
from calibagent.interfaces.types import RobotState

SampleT = TypeVar("SampleT", ReferenceSample, OnboardSample, RobotHealthSample)


class SnapshotUnavailable(TechnicalFault):
    def __init__(self, reason_codes: tuple[str, ...]) -> None:
        if not reason_codes:
            raise ValueError("snapshot failure requires at least one reason code")
        self.reason_codes = reason_codes
        super().__init__(reason_codes[0], ",".join(reason_codes))


@dataclass(frozen=True)
class SnapshotLimits:
    reference_max_age_ms: float
    onboard_max_age_ms: float
    health_max_age_ms: float
    command_ack_max_age_ms: float
    runner_heartbeat_max_age_ms: float
    maximum_clock_offset_ms: float
    maximum_cross_stream_skew_ms: float
    causal_window_s: float
    causal_minimum_samples: int = 3
    causal_maximum_gap_s: float = 0.10
    allowed_control_modes: tuple[str, ...] = ()
    allowed_gait_ids: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        numeric = (
            self.reference_max_age_ms,
            self.onboard_max_age_ms,
            self.health_max_age_ms,
            self.command_ack_max_age_ms,
            self.runner_heartbeat_max_age_ms,
            self.maximum_clock_offset_ms,
            self.maximum_cross_stream_skew_ms,
            self.causal_window_s,
            self.causal_maximum_gap_s,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in numeric):
            raise ValueError("snapshot limits must be finite and positive")


def _latest_not_after(samples: deque[SampleT], cut_ns: int) -> SampleT | None:
    for sample in reversed(samples):
        if sample.monotonic_ns <= cut_ns:
            return sample
    return None


class LockedSensorSnapshotReader:
    """Maintain bounded buffers and construct one causally consistent cut."""

    def __init__(self, limits: SnapshotLimits, *, capacity: int = 2048) -> None:
        if capacity < 3:
            raise ValueError("snapshot buffers require capacity >= 3")
        self._limits = limits
        self._reference: deque[ReferenceSample] = deque(maxlen=capacity)
        self._onboard: deque[OnboardSample] = deque(maxlen=capacity)
        self._health: deque[RobotHealthSample] = deque(maxlen=capacity)
        self._command_ack_monotonic_ns: int | None = None
        self._runner_heartbeat_monotonic_ns: int | None = None
        self._clock_offset_ms = math.inf
        self._clock_sync_locked = False
        self._lock = RLock()

    def push_reference(self, sample: ReferenceSample) -> None:
        with self._lock:
            self._reference.append(sample)

    def push_onboard(self, sample: OnboardSample) -> None:
        with self._lock:
            self._onboard.append(sample)

    def push_health(self, sample: RobotHealthSample) -> None:
        with self._lock:
            self._health.append(sample)

    def update_command_ack(self, monotonic_ns: int | None) -> None:
        with self._lock:
            self._command_ack_monotonic_ns = monotonic_ns

    def update_runner_heartbeat(self, monotonic_ns: int) -> None:
        with self._lock:
            self._runner_heartbeat_monotonic_ns = monotonic_ns

    def update_clock_sync(self, *, offset_ms: float, locked: bool) -> None:
        with self._lock:
            self._clock_offset_ms = offset_ms
            self._clock_sync_locked = locked

    def latest_cut(self, cut_monotonic_ns: int) -> RichRobotState:
        if cut_monotonic_ns < 0:
            raise ValueError("snapshot cut cannot be negative")
        with self._lock:
            reference = _latest_not_after(self._reference, cut_monotonic_ns)
            onboard = _latest_not_after(self._onboard, cut_monotonic_ns)
            health = _latest_not_after(self._health, cut_monotonic_ns)
            ack_ns = self._command_ack_monotonic_ns
            heartbeat_ns = self._runner_heartbeat_monotonic_ns
            clock_offset_ms = self._clock_offset_ms
            clock_sync_locked = self._clock_sync_locked
            history = tuple(
                sample
                for sample in self._reference
                if sample.monotonic_ns <= cut_monotonic_ns
                and sample.source_timestamp_ns
                >= (reference.source_timestamp_ns if reference else 0)
                - round(self._limits.causal_window_s * 1_000_000_000)
            )

        missing: list[str] = []
        if reference is None:
            missing.append("REFERENCE_MISSING")
        if onboard is None:
            missing.append("ONBOARD_STATE_MISSING")
        if health is None:
            missing.append("ROBOT_HEALTH_MISSING")
        if heartbeat_ns is None:
            missing.append("RUNNER_HEARTBEAT_MISSING")
        if missing:
            raise SnapshotUnavailable(tuple(missing))
        assert reference is not None and onboard is not None and health is not None
        assert heartbeat_ns is not None

        reasons: list[str] = []

        def age_ms(timestamp_ns: int) -> float:
            return (cut_monotonic_ns - timestamp_ns) / 1_000_000

        if age_ms(reference.monotonic_ns) > self._limits.reference_max_age_ms:
            reasons.append("REFERENCE_STALE")
        if age_ms(onboard.monotonic_ns) > self._limits.onboard_max_age_ms:
            reasons.append("ONBOARD_STATE_STALE")
        if age_ms(health.monotonic_ns) > self._limits.health_max_age_ms:
            reasons.append("ROBOT_HEALTH_STALE")
        heartbeat_age_ms = age_ms(heartbeat_ns)
        if heartbeat_age_ms > self._limits.runner_heartbeat_max_age_ms:
            reasons.append("RUNNER_HEARTBEAT_STALE")
        ack_age_ms = age_ms(ack_ns) if ack_ns is not None else None
        if ack_age_ms is not None and ack_age_ms > self._limits.command_ack_max_age_ms:
            reasons.append("ACK_STALE")
        source_times = (
            reference.source_timestamp_ns,
            onboard.source_timestamp_ns,
            health.source_timestamp_ns,
        )
        source_skew_ms = (max(source_times) - min(source_times)) / 1_000_000
        if source_skew_ms > self._limits.maximum_cross_stream_skew_ms:
            reasons.append("CROSS_STREAM_SKEW")
        if (
            not clock_sync_locked
            or not math.isfinite(clock_offset_ms)
            or abs(clock_offset_ms) > self._limits.maximum_clock_offset_ms
        ):
            reasons.append("TIME_SYNC_OFFSET_EXCEEDED")
        finite_values = (
            *reference.pose_se2,
            *reference.covariance_se2,
            onboard.roll,
            onboard.pitch,
            onboard.base_height_m,
            *onboard.body_velocity,
            onboard.battery_ratio,
            onboard.maximum_motor_temperature_c,
            health.yaw_rate,
            health.battery_voltage_v,
        )
        if not all(math.isfinite(value) for value in finite_values):
            reasons.append("NONFINITE_VALUE")
        if reference.tracking_state != "TRACKING":
            reasons.append("REFERENCE_INVALID")
        if (
            self._limits.allowed_control_modes
            and onboard.control_mode not in self._limits.allowed_control_modes
        ):
            reasons.append("CONTROL_MODE_INVALID")
        if self._limits.allowed_gait_ids and onboard.gait_id not in self._limits.allowed_gait_ids:
            reasons.append("GAIT_INVALID")
        if onboard.motor_faults:
            reasons.append("MOTOR_FAULT")
        if health.bms_faults or not health.bms_valid:
            reasons.append("BMS_FAULT")
        if not health.imu_valid:
            reasons.append("IMU_INVALID")
        if not health.network_ok:
            reasons.append("NETWORK_INVALID")
        if not health.physical_estop_ready:
            reasons.append("PHYSICAL_ESTOP_NOT_READY")
        if health.collision_detected:
            reasons.append("COLLISION")
        if not health.recorder_ready:
            reasons.append("RECORDER_NOT_READY")
        if not health.storage_ready:
            reasons.append("STORAGE_NOT_READY")
        reasons.extend(health.reason_codes)

        vx, vy, wz, velocity_quality = estimate_body_twist_causal(
            history,
            self._limits.causal_window_s,
            minimum_samples=self._limits.causal_minimum_samples,
            maximum_gap_s=self._limits.causal_maximum_gap_s,
        )
        reasons.extend(velocity_quality.reason_codes)
        ordered_reasons = tuple(dict.fromkeys(reasons))
        return RichRobotState(
            cut_monotonic_ns=cut_monotonic_ns,
            reference=reference,
            onboard=onboard,
            health=health,
            causal_reference_body_twist=(vx, vy, wz),
            causal_velocity_valid=velocity_quality.valid,
            command_ack_age_ms=ack_age_ms,
            runner_heartbeat_age_ms=heartbeat_age_ms,
            clock_offset_ms=clock_offset_ms,
            clock_sync_locked=clock_sync_locked,
            reason_codes=ordered_reasons,
        )


def rich_state_to_robot_state(state: RichRobotState) -> RobotState:
    """Project the rich safety state into the intentionally small public API."""

    return RobotState(
        timestamp=state.cut_monotonic_ns / 1_000_000_000,
        position_xy=(state.reference.pose_se2[0], state.reference.pose_se2[1]),
        yaw=state.reference.pose_se2[2],
        roll=state.onboard.roll,
        pitch=state.onboard.pitch,
        base_height=state.onboard.base_height_m,
        velocity=state.causal_reference_body_twist,
        battery_ratio=state.onboard.battery_ratio,
        localization_valid=state.causal_velocity_valid and not state.reason_codes,
    )
