from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from calibagent.hardware.go2.command_path import (
    ZERO_VECTOR,
    CommandEnvelope,
    CommandPacket,
    R1Transform,
    RelayArmBinding,
    RelayCommandLane,
    packet_from_intent,
    trial_remaining_equivalent_motion_s,
)
from calibagent.hardware.go2.contracts import CommandIntent
from calibagent.interfaces.types import VelocityCommand


def envelope(**changes) -> CommandEnvelope:
    values = {
        "lower_vx_vy_wz": (-0.6, -0.6, -0.6),
        "upper_vx_vy_wz": (0.6, 0.6, 0.6),
        "maximum_linear_norm": 0.5,
        "coupled_load_weights": (1.0, 1.0, 1.0),
        "maximum_coupled_load": 0.8,
        "maximum_slew_vx_vy_wz_per_s": (1.0, 1.0, 1.0),
        "allowed_polygon_xy": ((-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)),
        "forbidden_polygons_xy": (),
        "footprint_margin_m": 0.05,
    }
    values.update(changes)
    return CommandEnvelope(**values)


def packet(attempt_identity, **changes) -> CommandPacket:
    values = {
        "monotonic_ns": 500_000_000,
        "boot_id": "boot-1",
        "sequence": 1,
        "identity": attempt_identity,
        "phase": "MEASURE",
        "logical_command": (0.1, 0.0, 0.0),
        "motion_horizon_s": 0.5,
        "lease_id": "lease-1",
        "lease_deadline_ns": 2_000_000_000,
    }
    values.update(changes)
    return CommandPacket(**values)


def armed_lane(attempt_identity, *, command_envelope: CommandEnvelope | None = None):
    lane = RelayCommandLane(
        boot_id="boot-1",
        envelope=command_envelope or envelope(),
    )
    lane.arm(
        RelayArmBinding(
            "boot-1",
            attempt_identity.run_id,
            attempt_identity.attempt_uid,
            "a" * 64,
            "lease-1",
            2_000_000_000,
        ),
        now_ns=0,
    )
    lane.begin_execution(attempt_identity)
    return lane


@pytest.mark.parametrize(
    ("phase", "elapsed", "expected"),
    [
        ("RAMP_IN", 0.0, 3.4),
        ("RAMP_IN", 0.6, 3.1),
        ("SETTLE", 0.0, 3.1),
        ("SETTLE", 0.8, 2.3),
        ("MEASURE", 0.0, 2.3),
        ("MEASURE", 2.0, 0.3),
        ("RAMP_OUT", 0.0, 0.3),
        ("RAMP_OUT", 0.6, 0.0),
        ("DONE", 0.0, 0.0),
    ],
)
def test_remaining_equivalent_motion_golden_points(phase, elapsed, expected) -> None:
    assert trial_remaining_equivalent_motion_s(phase, elapsed) == pytest.approx(expected, abs=1e-12)


def test_remaining_equivalent_motion_matches_piecewise_linear_integral() -> None:
    times = np.asarray([0.0, 0.6, 1.4, 3.4, 4.0])
    scales = np.asarray([0.0, 1.0, 1.0, 1.0, 0.0])
    assert np.trapz(scales, times) == pytest.approx(
        trial_remaining_equivalent_motion_s("RAMP_IN", 0.0), abs=1e-12
    )


@pytest.mark.parametrize(
    "arguments",
    [
        ("RAMP_IN", -0.1),
        ("RAMP_IN", math.nan),
        ("UNKNOWN", 0.0),
    ],
)
def test_remaining_equivalent_motion_rejects_invalid_inputs(arguments) -> None:
    with pytest.raises(ValueError):
        trial_remaining_equivalent_motion_s(*arguments)


def test_r1_transform_is_finite_invertible_conditioned_and_hash_bound() -> None:
    matrix = (0.9, 0.1, 0.0, -0.05, 1.1, 0.0, 0.0, 0.0, 0.95)
    transform = R1Transform.create("R1", matrix, maximum_condition_number=2.0)
    assert transform.apply((0.2, -0.1, 0.3)) == pytest.approx((0.17, -0.12, 0.285))
    rebound = R1Transform.create(
        "R1", matrix, maximum_condition_number=2.0, expected_sha256=transform.transform_sha256
    )
    assert rebound == transform


@pytest.mark.parametrize(
    "matrix",
    [
        (1.0,) * 8,
        (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
        (math.nan, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
        (1e-9, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
    ],
)
def test_invalid_r1_transform_fails_closed(matrix) -> None:
    with pytest.raises(ValueError):
        R1Transform.create("R1", matrix, maximum_condition_number=10.0)


def test_transform_activation_requires_disarmed_zero_inhibition() -> None:
    lane = RelayCommandLane(boot_id="boot-1", envelope=envelope())
    transform = R1Transform.create(
        "R1",
        (0.9, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
        maximum_condition_number=2.0,
    )
    with pytest.raises(RuntimeError):
        lane.activate_transform(transform, zero_confirmed=False, motion_inhibited=True)
    lane.activate_transform(transform, zero_confirmed=True, motion_inhibited=True)
    assert lane.transform == transform


def test_r1_post_transform_is_recorded_but_model_input_is_unchanged(attempt_identity) -> None:
    transform = R1Transform.create(
        "R1",
        (0.9, 0.1, 0.0, -0.05, 1.1, 0.0, 0.0, 0.0, 0.95),
        maximum_condition_number=2.0,
    )
    lane = RelayCommandLane(boot_id="boot-1", envelope=envelope(), transform=transform)
    lane.arm(
        RelayArmBinding("boot-1", attempt_identity.run_id, attempt_identity.attempt_uid, "a" * 64, "lease-1", 2_000_000_000),
        now_ns=0,
    )
    lane.begin_execution(attempt_identity)
    telemetry = lane.process(
        packet(attempt_identity, logical_command=(0.2, -0.1, 0.3)),
        now_ns=1_000_000_000,
        reference_pose_se2=(0.0, 0.0, 0.0),
    )
    assert telemetry.accepted
    assert telemetry.logical_command == (0.2, -0.1, 0.3)
    assert telemetry.post_transform_command == pytest.approx((0.17, -0.12, 0.285))
    assert telemetry.transmitted_command == telemetry.post_transform_command


def test_packet_builder_uses_only_pre_r1_model_input(attempt_identity) -> None:
    planned = VelocityCommand(0.3, 0.0, 0.0, 1.0)
    candidate = VelocityCommand(0.2, 0.0, 0.0, 1.0)
    safe = VelocityCommand(0.1, 0.0, 0.0, 1.0)
    model_input = VelocityCommand(0.08, 0.01, 0.0, 1.0)
    intent = CommandIntent(planned, candidate, safe, model_input, "MEASURE", 2.3, {})
    built = packet_from_intent(
        attempt_identity,
        intent,
        monotonic_ns=1,
        boot_id="boot-1",
        sequence=1,
        lease_id="lease-1",
        lease_deadline_ns=2,
    )
    assert built.logical_command == (0.08, 0.01, 0.0)


def invalid_case(attempt_identity, case: int):
    kind = case % 14
    lane = armed_lane(attempt_identity)
    candidate = packet(attempt_identity)
    now_ns = 1_000_000_000
    pose = (0.0, 0.0, 0.0)
    if kind == 0:
        lane = RelayCommandLane(boot_id="boot-1", envelope=envelope())
    elif kind == 1:
        candidate = replace(candidate, boot_id="other-boot")
    elif kind == 2:
        candidate = replace(candidate, identity=replace(attempt_identity, attempt_uid="other"))
    elif kind == 3:
        candidate = replace(candidate, lease_id="old-lease")
    elif kind == 4:
        candidate = replace(candidate, lease_deadline_ns=now_ns)
    elif kind == 5:
        candidate = replace(candidate, sequence=0)
    elif kind == 6:
        candidate = replace(candidate, monotonic_ns=now_ns + 1)
    elif kind == 7:
        candidate = replace(candidate, motion_horizon_s=math.nan)
    elif kind == 8:
        candidate = replace(candidate, logical_command=(math.nan, 0.0, 0.0))
    elif kind == 9:
        candidate = replace(candidate, logical_command=(0.7, 0.0, 0.0))
    elif kind == 10:
        candidate = replace(candidate, logical_command=(0.4, 0.4, 0.0))
    elif kind == 11:
        candidate = replace(candidate, logical_command=(0.3, 0.3, 0.3))
    elif kind == 12:
        lane = armed_lane(
            attempt_identity,
            command_envelope=envelope(maximum_slew_vx_vy_wz_per_s=(0.1, 0.1, 0.1)),
        )
        candidate = replace(candidate, logical_command=(0.2, 0.0, 0.0))
        now_ns = 500_000_000
    else:
        pose = (1.9, 0.0, 0.0)
        candidate = replace(candidate, logical_command=(0.2, 0.0, 0.0), motion_horizon_s=1.0)
    return lane, candidate, now_ns, pose


@pytest.mark.parametrize("case", range(100))
def test_every_wire_rejection_uses_priority_zero_and_latches(attempt_identity, case: int) -> None:
    lane, candidate, now_ns, pose = invalid_case(attempt_identity, case)
    telemetry = lane.process(candidate, now_ns=now_ns, reference_pose_se2=pose)
    assert not telemetry.accepted
    assert telemetry.transmitted_command == ZERO_VECTOR
    assert lane.zero_publish_count == 1
    assert lane.state == "SAFETY_ABORT_LATCHED"
    assert lane.latch_reason == telemetry.reason_codes[0]


def test_priority_zero_never_requires_a_valid_lease_or_armed_state(attempt_identity) -> None:
    lane = RelayCommandLane(boot_id="boot-1", envelope=envelope())
    telemetry = lane.process(
        packet(
            attempt_identity,
            boot_id="wrong",
            sequence=0,
            logical_command=ZERO_VECTOR,
            lease_id="",
            lease_deadline_ns=0,
        ),
        now_ns=100,
        reference_pose_se2=(0.0, 0.0, 0.0),
    )
    assert telemetry.accepted
    assert telemetry.transmitted_command == ZERO_VECTOR
    assert lane.state == "DISARMED"


def test_valid_packets_require_global_monotonic_sequence(attempt_identity) -> None:
    lane = armed_lane(attempt_identity)
    first = lane.process(
        packet(attempt_identity, sequence=7),
        now_ns=1_000_000_000,
        reference_pose_se2=(0.0, 0.0, 0.0),
    )
    assert first.accepted
    second = lane.process(
        packet(attempt_identity, sequence=7),
        now_ns=1_100_000_000,
        reference_pose_se2=(0.0, 0.0, 0.0),
    )
    assert not second.accepted
    assert second.reason_codes == ("COMMAND_SEQUENCE_INVALID",)


def test_forbidden_polygon_is_checked_over_the_full_horizon(attempt_identity) -> None:
    command_envelope = envelope(
        forbidden_polygons_xy=(((0.25, -0.2), (0.5, -0.2), (0.5, 0.2), (0.25, 0.2)),)
    )
    lane = armed_lane(attempt_identity, command_envelope=command_envelope)
    telemetry = lane.process(
        packet(attempt_identity, logical_command=(0.3, 0.0, 0.0), motion_horizon_s=1.0),
        now_ns=1_000_000_000,
        reference_pose_se2=(0.0, 0.0, 0.0),
    )
    assert not telemetry.accepted
    assert telemetry.reason_codes == ("WORKSPACE_LIMIT",)
