from __future__ import annotations

from dataclasses import replace

import pytest

from calibagent.hardware.go2.state_reader import (
    LockedSensorSnapshotReader,
    SnapshotLimits,
    SnapshotUnavailable,
    rich_state_to_robot_state,
)


@pytest.fixture
def limits() -> SnapshotLimits:
    return SnapshotLimits(
        reference_max_age_ms=50.0,
        onboard_max_age_ms=50.0,
        health_max_age_ms=50.0,
        command_ack_max_age_ms=50.0,
        runner_heartbeat_max_age_ms=50.0,
        maximum_clock_offset_ms=10.0,
        maximum_cross_stream_skew_ms=5.0,
        causal_window_s=0.04,
        causal_minimum_samples=3,
        causal_maximum_gap_s=0.03,
        allowed_control_modes=("sport",),
        allowed_gait_ids=("trot",),
    )


def populate(reader, reference_factory, onboard_factory, health_factory) -> None:
    for index in range(4):
        reader.push_reference(reference_factory(index, pose=(index * 0.01, 0.0, 0.0)))
        reader.push_onboard(onboard_factory(index))
        reader.push_health(health_factory(index))
    reader.update_runner_heartbeat(60_002_000)
    reader.update_command_ack(60_002_000)
    reader.update_clock_sync(offset_ms=2.0, locked=True)


def test_snapshot_uses_one_cut_and_never_selects_future_samples(
    limits, reference_factory, onboard_factory, health_factory
) -> None:
    reader = LockedSensorSnapshotReader(limits)
    populate(reader, reference_factory, onboard_factory, health_factory)
    reader.push_reference(reference_factory(4, pose=(99.0, 0.0, 0.0)))
    state = reader.latest_cut(60_002_200)
    assert state.reference.pose_se2 == (0.03, 0.0, 0.0)
    assert state.onboard.monotonic_ns == 60_002_100
    assert state.health.monotonic_ns == 60_002_200
    assert state.causal_reference_body_twist == pytest.approx((0.5, 0.0, 0.0))
    assert not state.reason_codes


@pytest.mark.parametrize(
    ("cut_ns", "reason"),
    [
        (120_002_200, "REFERENCE_STALE"),
        (60_000_000_000, "RUNNER_HEARTBEAT_STALE"),
    ],
)
def test_staleness_is_measured_from_the_same_cut(
    limits, reference_factory, onboard_factory, health_factory, cut_ns, reason
) -> None:
    reader = LockedSensorSnapshotReader(limits)
    populate(reader, reference_factory, onboard_factory, health_factory)
    state = reader.latest_cut(cut_ns)
    assert reason in state.reason_codes


def test_cross_stream_source_skew_fails_closed(
    limits, reference_factory, onboard_factory, health_factory
) -> None:
    reader = LockedSensorSnapshotReader(limits)
    populate(reader, reference_factory, onboard_factory, health_factory)
    reader.push_onboard(onboard_factory(4, step_ns=30_000_000))
    state = reader.latest_cut(120_002_100)
    assert "CROSS_STREAM_SKEW" in state.reason_codes


def test_clock_unlock_fails_closed(
    limits, reference_factory, onboard_factory, health_factory
) -> None:
    reader = LockedSensorSnapshotReader(limits)
    populate(reader, reference_factory, onboard_factory, health_factory)
    reader.update_clock_sync(offset_ms=2.0, locked=False)
    state = reader.latest_cut(60_002_200)
    assert "TIME_SYNC_OFFSET_EXCEEDED" in state.reason_codes


def test_nonfinite_required_state_is_reported(
    limits, reference_factory, onboard_factory, health_factory
) -> None:
    reader = LockedSensorSnapshotReader(limits)
    populate(reader, reference_factory, onboard_factory, health_factory)
    reader.push_onboard(replace(onboard_factory(4), roll=float("nan")))
    state = reader.latest_cut(80_002_100)
    assert "NONFINITE_VALUE" in state.reason_codes


@pytest.mark.parametrize(
    ("field", "value", "reason"),
    [
        ("control_mode", "wrong-mode", "CONTROL_MODE_INVALID"),
        ("gait_id", "wrong-gait", "GAIT_INVALID"),
        ("motor_faults", ("overcurrent",), "MOTOR_FAULT"),
    ],
)
def test_onboard_health_contracts_are_not_claimed_by_the_small_public_state(
    limits, reference_factory, onboard_factory, health_factory, field, value, reason
) -> None:
    reader = LockedSensorSnapshotReader(limits)
    populate(reader, reference_factory, onboard_factory, health_factory)
    reader.push_onboard(replace(onboard_factory(4), **{field: value}))
    state = reader.latest_cut(80_002_100)
    assert reason in state.reason_codes
    assert not rich_state_to_robot_state(state).localization_valid


def test_rich_state_projection_uses_independent_reference_and_causal_velocity(
    limits, reference_factory, onboard_factory, health_factory
) -> None:
    reader = LockedSensorSnapshotReader(limits)
    populate(reader, reference_factory, onboard_factory, health_factory)
    rich = reader.latest_cut(60_002_200)
    public = rich_state_to_robot_state(rich)
    assert public.position_xy == rich.reference.pose_se2[:2]
    assert public.velocity == rich.causal_reference_body_twist
    assert public.localization_valid


@pytest.mark.parametrize(
    ("channel", "reason"),
    [
        ("reference", "REFERENCE_MISSING"),
        ("onboard", "ONBOARD_STATE_MISSING"),
        ("health", "ROBOT_HEALTH_MISSING"),
        ("heartbeat", "RUNNER_HEARTBEAT_MISSING"),
    ],
)
def test_missing_required_stream_has_an_exact_reason(
    limits, reference_factory, onboard_factory, health_factory, channel, reason
) -> None:
    reader = LockedSensorSnapshotReader(limits)
    if channel != "reference":
        reader.push_reference(reference_factory(1))
    if channel != "onboard":
        reader.push_onboard(onboard_factory(1))
    if channel != "health":
        reader.push_health(health_factory(1))
    if channel != "heartbeat":
        reader.update_runner_heartbeat(20_002_000)
    reader.update_clock_sync(offset_ms=0.0, locked=True)
    with pytest.raises(SnapshotUnavailable) as caught:
        reader.latest_cut(20_002_200)
    assert reason in caught.value.reason_codes
