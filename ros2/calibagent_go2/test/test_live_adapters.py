from types import SimpleNamespace

import pytest
from calibagent_go2.fast_lio_reference_adapter import (
    covariance_se2,
    parse_localization_health,
    project_reference,
)
from calibagent_go2.static_live_probe import (
    _evaluate_health,
    _evaluate_reference,
    _evaluate_watchdog,
    _evaluate_zero,
)
from calibagent_go2.unitree_state_adapter import (
    project_robot_health,
    sample_low_state,
    sample_sport_state,
)


def _imu():
    return SimpleNamespace(
        quaternion=[0.0, 0.0, 0.0, 1.0],
        gyroscope=[0.0, 0.0, 0.0],
        accelerometer=[0.0, 0.0, 9.81],
        rpy=[0.1, -0.2, 0.3],
        temperature=42,
    )


def _low_state(*, status=8, serial=(0, 0), version=(0, 0), lost=0):
    motors = [
        SimpleNamespace(temperature=35 + index, lost=lost if index == 2 else 0)
        for index in range(20)
    ]
    return SimpleNamespace(
        motor_state=motors,
        imu_state=_imu(),
        sn=list(serial),
        version=list(version),
        tick=100,
        bms_state=SimpleNamespace(soc=56, status=status),
        power_v=29.5,
    )


def _sport_state(*, error_code=100):
    return SimpleNamespace(
        stamp=SimpleNamespace(sec=10, nanosec=20),
        error_code=error_code,
        imu_state=_imu(),
        yaw_speed=0.0,
        body_height=0.31,
        velocity=[0.0, 0.0, 0.0],
        position=[1.0, 2.0, 0.31],
        mode=0,
        gait_type=0,
    )


def _odometry(*, covariance_diagonal=0.1, frame="map", child="base_link"):
    covariance = [0.0] * 36
    covariance[0] = covariance_diagonal
    covariance[7] = covariance_diagonal
    covariance[35] = covariance_diagonal
    return SimpleNamespace(
        header=SimpleNamespace(
            stamp=SimpleNamespace(sec=10, nanosec=0),
            frame_id=frame,
        ),
        child_frame_id=child,
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=1.0, y=2.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
            covariance=covariance,
        ),
    )


def test_unitree_projection_preserves_values_but_unmapped_safety_fails_closed():
    low = sample_low_state(
        _low_state(lost=3),
        receive_timestamp_ns=10_000,
        receive_monotonic_ns=900_000_000,
    )
    sport = sample_sport_state(
        _sport_state(),
        receive_timestamp_ns=20_000,
        receive_monotonic_ns=950_000_000,
    )
    view = project_robot_health(sport, low, now_monotonic_ns=1_000_000_000)

    assert view.battery_ratio == pytest.approx(0.56)
    assert view.battery_voltage_v == pytest.approx(29.5)
    assert view.maximum_motor_temperature_c == 46.0
    assert view.position == (1.0, 2.0, 0.3)
    assert view.state_finite and view.imu_valid
    assert not view.bms_valid
    assert not view.network_ok
    assert not view.physical_estop_ready
    assert view.reason_codes == tuple(sorted(view.reason_codes))
    assert "BMS_STATUS_UNMAPPED_8" in view.reason_codes
    assert "FIRMWARE_VERSION_UNAVAILABLE" in view.reason_codes
    assert "MOTOR_2_LOST_3" in view.reason_codes
    assert "PHYSICAL_ESTOP_NOT_COMMISSIONED" in view.reason_codes
    assert "UNITREE_SPORT_ERROR_100" in view.reason_codes


def test_unitree_bms_can_be_valid_without_promoting_missing_independent_inputs():
    low = sample_low_state(
        _low_state(status=0, serial=(1, 2), version=(3, 4)),
        receive_timestamp_ns=10_000,
        receive_monotonic_ns=999_000_000,
    )
    sport = sample_sport_state(
        _sport_state(error_code=0),
        receive_timestamp_ns=20_000,
        receive_monotonic_ns=999_000_000,
    )
    view = project_robot_health(sport, low, now_monotonic_ns=1_000_000_000)

    assert view.bms_valid
    assert "BMS_STATUS_UNMAPPED_0" not in view.reason_codes
    assert "PHYSICAL_ESTOP_NOT_COMMISSIONED" in view.reason_codes
    assert "NETWORK_DIAGNOSTICS_NOT_COMMISSIONED" in view.reason_codes


def test_unitree_projection_rejects_reverse_monotonic_cut():
    low = sample_low_state(_low_state(), receive_timestamp_ns=1, receive_monotonic_ns=20)
    sport = sample_sport_state(_sport_state(), receive_timestamp_ns=1, receive_monotonic_ns=20)
    with pytest.raises(ValueError, match="precedes"):
        project_robot_health(sport, low, now_monotonic_ns=19)


def test_reference_projection_ready_requires_fresh_health_and_real_covariance():
    odometry = _odometry()
    view = project_reference(
        odometry,
        receive_timestamp_ns=10_001_000_000,
        receive_monotonic_ns=950_000_000,
        now_monotonic_ns=1_000_000_000,
        health_value="READY|rate=20.0Hz gap=0.050s match=40.0%",
        health_receive_monotonic_ns=960_000_000,
    )

    assert view.valid
    assert view.tracking_state == "TRACKING"
    assert view.covariance_se2 == covariance_se2(odometry.pose.covariance)
    assert view.reason_codes == ()


def test_reference_projection_fails_closed_on_stale_health_and_zero_covariance():
    view = project_reference(
        _odometry(covariance_diagonal=0.0, child="body"),
        receive_timestamp_ns=10_001_000_000,
        receive_monotonic_ns=950_000_000,
        now_monotonic_ns=1_500_000_000,
        health_value="NOT_READY|tracking stale",
        health_receive_monotonic_ns=960_000_000,
    )

    assert not view.valid
    assert "LOCALIZATION_HEALTH_STALE" in view.reason_codes
    assert "LOCALIZATION_NOT_READY" in view.reason_codes
    assert "REFERENCE_CHILD_FRAME_MISMATCH" in view.reason_codes
    assert "REFERENCE_COVARIANCE_UNCOMMISSIONED" in view.reason_codes
    assert "REFERENCE_ODOMETRY_STALE" in view.reason_codes


@pytest.mark.parametrize(
    ("value", "ready", "detail"),
    (
        ("READY|ok", True, "ok"),
        ("NOT_READY|bad", False, "bad"),
        ("READY", False, "MALFORMED"),
        ("UNKNOWN|bad", False, "MALFORMED"),
    ),
)
def test_localization_health_parser_is_closed(value, ready, detail):
    assert parse_localization_health(value) == (ready, detail)


def test_static_probe_health_checks_exact_frozen_limits():
    safety = {
        "state_limits": {
            "minimum_battery_ratio": 0.25,
            "maximum_motor_temperature_c": 70.0,
            "allowed_control_modes": ["unitree_mode_0"],
            "allowed_gait_ids": ["unitree_gait_0"],
        },
        "freshness": {
            "reference_max_age_ms": 100.0,
            "state_max_age_ms": 50.0,
            "imu_max_age_ms": 50.0,
            "bms_max_age_ms": 250.0,
            "fault_max_age_ms": 100.0,
            "network_max_age_ms": 250.0,
            "ack_max_age_ms": 100.0,
            "runner_heartbeat_max_age_ms": 100.0,
            "recorder_status_max_age_ms": 500.0,
        },
    }
    health = SimpleNamespace(
        receive_monotonic_ns=990_000_000,
        reason_codes=[],
        physical_estop_ready=True,
        state_finite=True,
        imu_valid=True,
        state_age_ms=1.0,
        imu_age_ms=1.0,
        bms_age_ms=1.0,
        fault_age_ms=1.0,
        roll=0.0,
        pitch=0.0,
        yaw_rate=0.0,
        base_height_m=0.3,
        body_velocity_vx=0.0,
        body_velocity_vy=0.0,
        body_velocity_wz=0.0,
        control_mode="unitree_mode_0",
        gait_id="unitree_gait_0",
        battery_ratio=0.56,
        battery_voltage_v=29.5,
        maximum_motor_temperature_c=46.0,
        bms_valid=True,
        bms_faults=[],
        motor_faults=[],
    )
    assert _evaluate_health(health, safety, 1_000_000_000) == (True, True, True)

    health.reason_codes = ["FIRMWARE_VERSION_UNAVAILABLE"]
    health.bms_faults = ["BMS_STATUS_UNMAPPED_8"]
    assert _evaluate_health(health, safety, 1_000_000_000) == (True, False, False)
    assert _evaluate_health(None, safety, 1_000_000_000) == (False, False, False)


def test_static_probe_reference_watchdog_and_zero_fail_closed():
    freshness = {
        "reference_max_age_ms": 100.0,
        "state_max_age_ms": 50.0,
        "imu_max_age_ms": 50.0,
        "bms_max_age_ms": 250.0,
        "fault_max_age_ms": 100.0,
        "network_max_age_ms": 250.0,
        "ack_max_age_ms": 100.0,
        "runner_heartbeat_max_age_ms": 100.0,
        "recorder_status_max_age_ms": 500.0,
    }
    safety = {"freshness": freshness}
    now = 1_000_000_000
    reference = SimpleNamespace(
        boot_id="boot",
        source_timestamp_ns=1,
        receive_timestamp_ns=1,
        receive_monotonic_ns=990_000_000,
        frame_id="map",
        child_frame_id="base_link",
        valid=True,
        tracking_state="TRACKING",
        reason_codes=[],
        x=1.0,
        y=2.0,
        yaw=0.1,
        covariance_se2=[0.1] * 9,
    )
    assert _evaluate_reference(reference, safety, now) == (True, True)
    reference.reason_codes = ["REFERENCE_CLOCK_SKEW"]
    assert _evaluate_reference(reference, safety, now) == (False, False)
    assert _evaluate_reference(None, safety, now) == (False, False)

    watchdog = SimpleNamespace(
        monotonic_ns=990_000_000,
        boot_id="boot",
        state_sequence=1,
        state_sha256="a" * 64,
        quota_state_sha256="b" * 64,
        operator_gate_receipt_tail_sha256="0" * 64,
        active_scope_authorization_sha256="",
        last_consumed_reset_authorization_sha256="",
        last_reset_target_state_sha256="",
        state="DISARMED",
        armed=False,
        executing=False,
        lease_id="",
        lease_deadline_ns=0,
        reference_age_ms=1.0,
        state_age_ms=1.0,
        imu_age_ms=1.0,
        bms_age_ms=1.0,
        fault_age_ms=1.0,
        network_age_ms=1.0,
        heartbeat_age_ms=1.0,
        recorder_age_ms=1.0,
        ack_age_ms=0.0,
        ack_available=False,
        single_vendor_writer=True,
        zero_confirmed=True,
        robot_stationary=True,
        recorder_ready=True,
        storage_ready=True,
        transform_id="IDENTITY",
        transform_sha256="c" * 64,
        latch_reason="",
        reason_codes=[],
        physical_estop_ready=True,
    )
    assert _evaluate_watchdog(watchdog, safety, now) == (True, True)
    watchdog.state = "SAFETY_ABORT_LATCHED"
    watchdog.latch_reason = "PHYSICAL_ESTOP"
    assert _evaluate_watchdog(watchdog, safety, now) == (False, True)
    assert _evaluate_watchdog(None, safety, now) == (False, False)

    zero = SimpleNamespace(
        boot_id="boot",
        hil_case_nonce_hex="",
        action="STATIC_NO_MOTION",
        reason="GATE_B_STATIC_ZERO_CHALLENGE",
        decision_monotonic_ns=101,
        zero_publish_monotonic_ns=102,
        bridge_ack_available=False,
        bridge_ack_monotonic_ns=0,
        measured_stop_available=True,
        measured_stop_monotonic_ns=103,
        zero_confirmed=True,
        robot_stationary=True,
        watchdog_state="DISARMED",
        reason_codes=[],
    )
    assert _evaluate_zero(zero, 100)
    zero.action = "EXECUTION"
    assert not _evaluate_zero(zero, 100)
    assert not _evaluate_zero(None, 100)
