from __future__ import annotations

import math

import pytest

from calibagent.hardware.go2.contracts import (
    AttemptIdentity,
    OnboardSample,
    ReferenceSample,
    RobotHealthSample,
)


@pytest.fixture
def reference_factory():
    def build(
        index: int,
        *,
        pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
        step_ns: int = 20_000_000,
        frame_id: str = "world",
        child_frame_id: str = "reference",
        tracking_state: str = "TRACKING",
    ) -> ReferenceSample:
        timestamp = index * step_ns
        return ReferenceSample(
            source_timestamp_ns=timestamp,
            receive_timestamp_ns=timestamp + 1_000,
            monotonic_ns=timestamp + 2_000,
            frame_id=frame_id,
            child_frame_id=child_frame_id,
            pose_se2=pose,
            covariance_se2=(0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.001),
            tracking_state=tracking_state,
        )

    return build


@pytest.fixture
def onboard_factory():
    def build(index: int, *, step_ns: int = 20_000_000) -> OnboardSample:
        timestamp = index * step_ns
        return OnboardSample(
            source_timestamp_ns=timestamp,
            receive_timestamp_ns=timestamp + 1_000,
            monotonic_ns=timestamp + 2_100,
            roll=0.0,
            pitch=0.0,
            base_height_m=0.31,
            body_velocity=(0.0, 0.0, 0.0),
            battery_ratio=0.9,
            control_mode="sport",
            gait_id="trot",
            onboard_pose_se2=None,
            motor_faults=(),
            maximum_motor_temperature_c=35.0,
        )

    return build


@pytest.fixture
def health_factory():
    def build(index: int, *, step_ns: int = 20_000_000) -> RobotHealthSample:
        timestamp = index * step_ns
        return RobotHealthSample(
            source_timestamp_ns=timestamp,
            receive_timestamp_ns=timestamp + 1_000,
            monotonic_ns=timestamp + 2_200,
            state_age_ms=0.0,
            imu_age_ms=0.0,
            bms_age_ms=0.0,
            fault_age_ms=0.0,
            network_age_ms=0.0,
            imu_valid=True,
            bms_valid=True,
            network_ok=True,
            physical_estop_ready=True,
            collision_detected=False,
            recorder_ready=True,
            storage_ready=True,
            yaw_rate=0.0,
            battery_voltage_v=28.0,
            bms_faults=(),
            reason_codes=(),
        )

    return build


@pytest.fixture
def attempt_identity() -> AttemptIdentity:
    return AttemptIdentity(
        dataset_role="TEST_FIXTURE",
        attempt_role="PRIMARY",
        run_id="run-fixture",
        session_id="NAV/run-fixture/BLOCK_01",
        block_id="BLOCK_01",
        method_id="B8_full",
        scientific_unit_id="NAV/BLOCK_01/B8_full/CAL/001",
        unit_type="nav_calibration",
        attempt_uid="attempt-001",
        attempt_index=1,
        retry_of_attempt_uid=None,
        shift_id="NOT_APPLICABLE",
        map_id="NOT_APPLICABLE",
    )


def se2_constant_twist_pose(
    time_s: float, vx: float, vy: float, wz: float
) -> tuple[float, float, float]:
    theta = wz * time_s
    if math.isclose(theta, 0.0, abs_tol=1e-14):
        return vx * time_s, vy * time_s, theta
    a = math.sin(theta) / theta
    b = (1.0 - math.cos(theta)) / theta
    return time_s * (a * vx - b * vy), time_s * (b * vx + a * vy), theta
