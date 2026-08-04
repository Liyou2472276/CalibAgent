from __future__ import annotations

import hashlib
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from calibagent.core.navigation.controller_state import (
    InverseSolveResult,
    NavigationControllerConfig,
    NavigationControllerInput,
    advance_navigation_controller_state,
    initial_navigation_controller_state,
)


def controller_config(**changes) -> NavigationControllerConfig:
    config = NavigationControllerConfig(
        control_rate_hz=50,
        planner_rate_hz=10,
        initial_stabilization_s=0.02,
        waypoints=((1.0, 0.0),),
        waypoint_radius_m=0.25,
        goal_radius_m=0.10,
        cruise_speed_mps=0.18,
        position_gain=1.0,
        maximum_lateral_speed_mps=0.14,
        heading_gain=1.0,
        maximum_yaw_rate_rps=0.25,
        maximum_linear_accel_mps2=10.0,
        maximum_angular_accel_rps2=10.0,
        feedback_ema_alpha=0.5,
        feedback_startup_delay_s=0.2,
        feedback_recovery_reengagement_delay_s=0.2,
        feedback_gain=0.5,
        feedback_maximum_correction=(0.1, 0.1, 0.1),
        feedback_activation_threshold=0.02,
        stall_minimum_desired_speed_mps=0.10,
        stall_maximum_actual_speed_mps=0.01,
        stall_maximum_base_height_m=0.35,
        stall_emergency_base_height_m=0.20,
        stall_detection_s=0.3,
        stall_zero_command_s=0.2,
        stall_emergency_zero_command_s=0.1,
        stall_maximum_attempts=2,
        stall_maximum_emergency_attempts=1,
        height_guard_hold_s=0.2,
        height_guard_activation_height_m=0.28,
        height_guard_minimum_drop_m=0.01,
        height_guard_maximum_linear_norm=0.05,
        high_rate_interlock_enabled=True,
        high_rate_activation_height_m=0.25,
        high_rate_release_height_m=0.30,
        high_rate_minimum_clearance_m=0.02,
        high_rate_prediction_steps=2,
        safety_minimum_base_height_m=0.18,
    )
    return replace(config, **changes)


def controller_input(
    *,
    pose=(0.0, 0.0),
    velocity=(0.0, 0.0, 0.0),
    height=0.31,
    finished=False,
) -> NavigationControllerInput:
    return NavigationControllerInput(
        np.asarray(pose, dtype=np.float64),
        0.0,
        np.asarray(velocity, dtype=np.float64),
        height,
        finished,
    )


def active_state(config: NavigationControllerConfig):
    state = initial_navigation_controller_state(config, reset_base_height_m=0.31)
    for _ in range(config.warmup_steps):
        state = advance_navigation_controller_state(
            state,
            controller_input(),
            config,
            method_id="B0_raw",
            inverse_solver=None,
        ).state
    return state


def test_config_rejects_noninteger_decimation_and_state_vectors_are_immutable() -> None:
    with pytest.raises(ValueError, match="integer multiple"):
        replace(controller_config(), control_rate_hz=55)

    state = active_state(controller_config())
    with pytest.raises(ValueError, match="read-only"):
        state.compensated[0] = 1.0


def test_config_from_mapping_freezes_all_nested_controller_values() -> None:
    navigation = {
        "control_rate_hz": 50,
        "planner_rate_hz": 10,
        "initial_stabilization_s": 0.02,
        "waypoint_radius_m": 0.25,
        "goal_radius_m": 0.10,
        "cruise_speed_mps": 0.18,
        "position_gain": 1.0,
        "maximum_lateral_speed_mps": 0.14,
        "heading_gain": 1.0,
        "maximum_yaw_rate_rps": 0.25,
        "maximum_linear_accel_mps2": 1.0,
        "maximum_angular_accel_rps2": 1.0,
        "velocity_feedback": {
            "ema_alpha": 0.5,
            "startup_delay_s": 0.2,
            "recovery_reengagement_delay_s": 0.2,
            "gain": 0.5,
            "maximum_correction": [0.1, 0.1, 0.1],
            "activation_threshold": 0.02,
        },
        "stall_recovery": {
            "minimum_desired_speed_mps": 0.10,
            "maximum_actual_speed_mps": 0.01,
            "maximum_base_height_m": 0.35,
            "emergency_base_height_m": 0.20,
            "detection_s": 0.3,
            "zero_command_s": 0.2,
            "emergency_zero_command_s": 0.1,
            "maximum_attempts": 2,
            "maximum_emergency_attempts": 1,
        },
        "height_rate_guard": {
            "hold_s": 0.2,
            "activation_height_m": 0.28,
            "minimum_drop_per_planner_tick_m": 0.01,
            "maximum_linear_command_norm": 0.05,
            "high_rate_interlock": {
                "enabled": True,
                "activation_height_m": 0.25,
                "release_height_m": 0.30,
                "minimum_clearance_m": 0.02,
                "prediction_steps": 2,
            },
        },
    }

    config = NavigationControllerConfig.from_mapping(
        navigation, waypoints=((1.0, 0.0),), safety_minimum_base_height_m=0.18
    )

    assert (config.control_rate_hz, config.planner_rate_hz, config.decimation) == (50, 10, 5)
    assert config.feedback_maximum_correction == (0.1, 0.1, 0.1)
    bad = {**navigation, "velocity_feedback": {**navigation["velocity_feedback"], "maximum_correction": [0.1]}}
    with pytest.raises(ValueError, match="three values"):
        NavigationControllerConfig.from_mapping(
            bad, waypoints=((1.0, 0.0),), safety_minimum_base_height_m=0.18
        )


def test_warmup_preserves_reset_height_and_b0_matches_p7_raw_branch() -> None:
    config = controller_config()
    state = initial_navigation_controller_state(config, reset_base_height_m=0.31)
    warmup = advance_navigation_controller_state(
        state,
        controller_input(height=0.27),
        config,
        method_id="B0_raw",
        inverse_solver=None,
    )

    assert warmup.state.phase == "ACTIVE"
    assert warmup.state.active_sample_index == 0
    assert warmup.state.previous_planner_height_m == 0.31
    assert np.array_equal(warmup.candidate, np.zeros(3))

    output = advance_navigation_controller_state(
        warmup.state,
        controller_input(velocity=(0.2, 0.0, 0.0)),
        config,
        method_id="B0_raw",
        inverse_solver=None,
    )
    assert output.planner_tick
    assert output.inverse_request is None
    assert output.state.inverse_objective != output.state.inverse_objective
    assert output.state.desired == pytest.approx((0.18, 0.0, 0.0))
    assert output.state.inverse_target == pytest.approx(output.state.desired)
    assert output.candidate == pytest.approx(output.state.desired)


def test_non_b0_inverse_gets_previous_history_and_feedback_after_delay() -> None:
    config = controller_config(feedback_startup_delay_s=0.0)
    state = active_state(config)
    requests = []

    def solve(request):
        requests.append(request)
        return InverseSolveResult(request.inverse_target + 0.01, 7.0)

    output = advance_navigation_controller_state(
        state,
        controller_input(velocity=(0.05, 0.0, 0.0)),
        config,
        method_id="B8_full",
        inverse_solver=solve,
    )

    assert len(requests) == 1
    assert np.array_equal(requests[0].previous_compensated, np.zeros(3))
    assert output.state.filtered_velocity == pytest.approx((0.025, 0.0, 0.0))
    assert output.state.feedback_active
    assert output.state.feedback_updates == 1
    assert output.state.inverse_objective == 7.0


def test_regular_recovery_keeps_exact_two_planner_intervals_and_does_not_use_total_budget() -> None:
    config = controller_config(stall_detection_s=0.1, stall_zero_command_s=0.2)
    state = active_state(config)
    first = advance_navigation_controller_state(
        state,
        controller_input(),
        config,
        method_id="B0_raw",
        inverse_solver=None,
    )
    assert first.state.recovery_active
    assert first.state.recovery_ticks == 1
    assert first.state.recovery_attempts == first.state.regular_recovery_attempts == 1
    assert np.array_equal(first.candidate, np.zeros(3))

    state = first.state
    for _ in range(4):
        state = advance_navigation_controller_state(
            state,
            controller_input(velocity=(0.2, 0.0, 0.0)),
            config,
            method_id="B0_raw",
            inverse_solver=None,
        ).state
    final_zero = advance_navigation_controller_state(
        state,
        controller_input(velocity=(0.2, 0.0, 0.0)),
        config,
        method_id="B0_raw",
        inverse_solver=None,
    )
    assert final_zero.state.recovery_active
    assert final_zero.state.recovery_ticks == 0
    assert np.array_equal(final_zero.candidate, np.zeros(3))


def test_height_interlock_zeroes_persistent_candidate_at_nonplanner_rate() -> None:
    config = controller_config()
    first = advance_navigation_controller_state(
        active_state(config),
        controller_input(velocity=(0.2, 0.0, 0.0)),
        config,
        method_id="B0_raw",
        inverse_solver=None,
    )
    assert np.linalg.norm(first.state.compensated) > 0.0

    interlocked = advance_navigation_controller_state(
        first.state,
        controller_input(velocity=(0.2, 0.0, 0.0), height=0.24),
        config,
        method_id="B0_raw",
        inverse_solver=None,
    )
    assert not interlocked.planner_tick
    assert interlocked.state.high_rate_interlock_active
    assert interlocked.state.high_rate_interlock_updates == 1
    assert np.array_equal(interlocked.state.compensated, np.zeros(3))


def test_terminal_nonplanner_sample_zeroes_output_but_preserves_internal_slew_history() -> None:
    config = controller_config(high_rate_interlock_enabled=False)
    first = advance_navigation_controller_state(
        active_state(config),
        controller_input(velocity=(0.2, 0.0, 0.0)),
        config,
        method_id="B0_raw",
        inverse_solver=None,
    )
    history = first.state.compensated.copy()
    terminal = advance_navigation_controller_state(
        first.state,
        controller_input(finished=True),
        config,
        method_id="B0_raw",
        inverse_solver=None,
    )

    assert terminal.state.phase == "TERMINAL"
    assert np.array_equal(terminal.state.compensated, history)
    assert np.array_equal(terminal.candidate, np.zeros(3))


def test_goal_success_wins_at_planner_tick_and_never_calls_inverse() -> None:
    config = controller_config()
    terminal = advance_navigation_controller_state(
        active_state(config),
        controller_input(pose=(1.0, 0.0)),
        config,
        method_id="B8_full",
        inverse_solver=lambda request: pytest.fail(f"unexpected inverse request {request}"),
    )

    assert terminal.goal_reached
    assert terminal.state.phase == "TERMINAL"
    assert np.array_equal(terminal.candidate, np.zeros(3))


def test_frozen_p7_golden_trace_is_hash_bound_and_bitwise_equal() -> None:
    root = Path(__file__).resolve().parents[4]
    fixture_path = root / "tests/fixtures/p7_navigation_controller_golden_v1.json"
    manifest_path = (
        root / "tests/fixtures/p7_navigation_controller_fixture_manifest_v1.json"
    )
    raw = fixture_path.read_bytes()
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert hashlib.sha256(raw).hexdigest() == manifest["artifacts"][0]["raw_sha256"]
    fixture = json.loads(raw)
    config = controller_config()
    state = active_state(config)

    for row in fixture["samples"]:
        input_row = row["input"]
        output = advance_navigation_controller_state(
            state,
            controller_input(
                pose=tuple(input_row["pose_xy"]),
                velocity=tuple(input_row["velocity"]),
                height=input_row["base_height_m"],
            ),
            config,
            method_id=fixture["method_id"],
            inverse_solver=None,
        )
        expected = row["expected"]
        assert output.planner_tick is expected["planner_tick"]
        assert output.state.active_sample_index == expected["active_sample_index"]
        for field in ("filtered_velocity", "desired", "compensated"):
            assert np.array_equal(
                getattr(output.state, field), np.asarray(expected[field], dtype=np.float64)
            )
        assert np.array_equal(
            output.candidate, np.asarray(expected["candidate"], dtype=np.float64)
        )
        assert (
            output.state.high_rate_interlock_active
            is expected["high_rate_interlock_active"]
        )
        assert (
            output.state.high_rate_interlock_updates
            == expected["high_rate_interlock_updates"]
        )
        state = output.state
