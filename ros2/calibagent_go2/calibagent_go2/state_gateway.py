"""Mechanical RobotHealth and RecorderStatus same-cut projection."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class RobotHealthView:
    source_timestamp_ns: int
    receive_timestamp_ns: int
    receive_monotonic_ns: int
    state_age_ms: float
    imu_age_ms: float
    bms_age_ms: float
    fault_age_ms: float
    network_age_ms: float
    roll: float
    pitch: float
    yaw_rate: float
    base_height_m: float
    body_velocity: tuple[float, float, float]
    onboard_pose: tuple[float, float, float]
    onboard_pose_available: bool
    battery_ratio: float
    battery_voltage_v: float
    maximum_motor_temperature_c: float
    control_mode: str
    gait_id: str
    state_finite: bool
    imu_valid: bool
    bms_valid: bool
    network_ok: bool
    physical_estop_ready: bool
    collision_detected: bool
    motor_faults: tuple[str, ...]
    bms_faults: tuple[str, ...]
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class RecorderStatusView:
    receive_monotonic_ns: int
    ready: bool
    storage_ready: bool


@dataclass(frozen=True)
class OnboardSampleView:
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
    onboard_pose_se2: Optional[tuple[float, float, float]]
    motor_faults: tuple[str, ...]
    maximum_motor_temperature_c: float


@dataclass(frozen=True)
class RobotHealthSampleView:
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


def project_health(
    message: RobotHealthView, recorder: RecorderStatusView, *, maximum_cut_skew_ns: int
) -> tuple[OnboardSampleView, RobotHealthSampleView]:
    if maximum_cut_skew_ns < 0 or abs(message.receive_monotonic_ns - recorder.receive_monotonic_ns) > maximum_cut_skew_ns:
        raise RuntimeError("robot health and recorder status do not form one allowed cut")
    if not message.state_finite:
        raise RuntimeError("robot health contains a non-finite state")
    onboard = OnboardSampleView(
        message.source_timestamp_ns,
        message.receive_timestamp_ns,
        message.receive_monotonic_ns,
        message.roll,
        message.pitch,
        message.base_height_m,
        message.body_velocity,
        message.battery_ratio,
        message.control_mode,
        message.gait_id,
        message.onboard_pose if message.onboard_pose_available else None,
        message.motor_faults,
        message.maximum_motor_temperature_c,
    )
    health = RobotHealthSampleView(
        message.source_timestamp_ns,
        message.receive_timestamp_ns,
        message.receive_monotonic_ns,
        message.state_age_ms,
        message.imu_age_ms,
        message.bms_age_ms,
        message.fault_age_ms,
        message.network_age_ms,
        message.imu_valid,
        message.bms_valid,
        message.network_ok,
        message.physical_estop_ready,
        message.collision_detected,
        recorder.ready,
        recorder.storage_ready,
        message.yaw_rate,
        message.battery_voltage_v,
        message.bms_faults,
        message.reason_codes,
    )
    return onboard, health
