from __future__ import annotations

import inspect
from dataclasses import fields, replace

import numpy as np
import pytest

from calibagent.core.models.bayesian import BayesianBasisModel
from calibagent.core.models.features import BasisTransformer
from calibagent.core.shift.detector import DomainShiftConfig, DomainShiftState
from calibagent.hardware.go2.schedule import generate_shift_schedule
from calibagent.hardware.go2.shift_runner import (
    BlindModelAdapter,
    NominalRestoreThresholds,
    PolicyObservation,
    SentinelEndpointEvidence,
    ShiftPolicy,
    ShiftPolicyState,
    ValidationSlot,
    blind_policy_observation,
    build_residual_evidence,
    build_shift_plan,
    evaluate_nominal_restore_set,
    materialize_shift_sequence,
    next_sentinel_verification_set,
    pre_monitor_target,
)
from calibagent.interfaces.types import RobotContext, TrialObservation, VelocityCommand


def blind_model() -> BlindModelAdapter:
    rng = np.random.default_rng(8006)
    reference = rng.uniform((-0.4, -0.3, -0.7), (0.4, 0.3, 0.7), size=(64, 3))
    transformer = BasisTransformer("m2_affine_cross_hinge", (0.0, 0.0, 0.0)).fit(reference)
    return BlindModelAdapter(BayesianBasisModel(transformer, prior_scale=0.2))


def policy_observation(
    model: BlindModelAdapter,
    *,
    command=(0.1, 0.0, 0.0),
    residual=(0.0, 0.0, 0.0),
    valid=True,
) -> PolicyObservation:
    prediction = model.predict(command)
    full = TrialObservation(
        command=VelocityCommand(*command, 2.0),
        mean_velocity=prediction.mean + np.asarray(residual),
        covariance=np.eye(3) * 0.01,
        timestamps=(1.0, 3.0),
        context=RobotContext("SECRET_SURFACE", 3.2, 0.8, "SECRET_GAIT", "SECRET_SESSION"),
        quality={"valid": valid, "sample_count": 100.0},
        safety_events=["SECRET_EVENT"],
        raw_ref="secret://raw",
    )
    return blind_policy_observation(full, invalid_reason_codes=("LOW_QUALITY",))


def test_policy_api_and_observation_view_exclude_all_context_leakage_tokens() -> None:
    forbidden = {"shift_id", "context_stage", "matrix", "payload", "surface", "activation_time"}
    public = (
        ShiftPolicy.monitor,
        ShiftPolicy.recovery_decision,
        ShiftPolicy.update_recovery,
        ShiftPolicy.append_validation,
    )
    assert all(not (forbidden & set(inspect.signature(method).parameters)) for method in public)
    assert not (forbidden & {field.name for field in fields(PolicyObservation)})

    view = policy_observation(blind_model())
    assert not hasattr(view, "context")
    assert "SECRET" not in repr(view)
    with pytest.raises(TypeError):
        view.quality["stage"] = "post"  # type: ignore[index]


def test_blind_adapter_updates_with_constant_dummy_context_only() -> None:
    model = blind_model()
    view = policy_observation(model)
    before = model.posterior_version

    model.update(view)

    assert model.posterior_version == before + 1
    invalid = replace(view, valid=False, quality={"valid": False}, invalid_reason_codes=("BAD",))
    with pytest.raises(ValueError, match="invalid"):
        model.update(invalid)
    null_quality = replace(view, quality={"valid": True, "nullable": None})
    with pytest.raises(ValueError, match="null"):
        model.update(null_quality)
    with pytest.raises(ValueError, match="shape"):
        model.predict_batch(((0.1, 0.2),))


@pytest.mark.parametrize(
    ("method", "kind", "version_delta"),
    [("frozen", "NONE", 0), ("passive", "ALARM_INFLATION", 1), ("full", "ALARM_INFLATION", 1)],
)
def test_first_alarm_path_is_stage_blind_and_method_exact(method, kind, version_delta) -> None:
    model = blind_model()
    observation = policy_observation(model, residual=(2.0, 2.0, 2.0))
    evidence = build_residual_evidence(model, observation, scheduled_monitor_index=1)
    policy = ShiftPolicy(
        method,
        DomainShiftConfig(
            alarm_threshold=0.1,
            minimum_positive_evidence=1,
            evidence_window_trials=1,
            minimum_dwell_trials=1,
        ),
    )
    before = model.posterior_version

    candidate = policy.monitor(
        policy.fresh_state(), model, evidence, scheduled_monitor_index=1
    )

    assert candidate.detection is not None and candidate.detection.alarm
    assert candidate.policy_state.alarm_handled
    assert candidate.posterior_transition_kind == kind
    assert candidate.model.posterior_version == before + version_delta
    assert model.posterior_version == before


def test_monitor_gap_advances_only_scheduled_index_and_cannot_alarm() -> None:
    policy = ShiftPolicy("full", DomainShiftConfig())
    prior = policy.fresh_state()

    candidate = policy.monitor(prior, blind_model(), None, scheduled_monitor_index=1)

    assert candidate.detection is None
    assert candidate.policy_state.detector_state.last_scheduled_index == 1
    assert candidate.policy_state.detector_state.statistic == 0.0
    assert not candidate.policy_state.alarm_handled


def test_policy_and_evidence_structural_guards_fail_closed() -> None:
    model = blind_model()
    view = policy_observation(model)
    with pytest.raises(ValueError, match="duration"):
        replace(view, command_duration_s=0.0)
    with pytest.raises(ValueError, match="valid flag"):
        replace(view, quality={"valid": False})
    with pytest.raises(ValueError, match="reason codes"):
        replace(view, invalid_reason_codes=("IMPOSSIBLE",))
    with pytest.raises(ValueError, match="symmetric"):
        replace(
            view,
            observation_covariance=(1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
        )
    evidence = build_residual_evidence(model, view, scheduled_monitor_index=1)
    with pytest.raises(ValueError, match="prediction plus observation"):
        replace(evidence, innovation_covariance=(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0))
    with pytest.raises(ValueError, match="scheduled monitor"):
        replace(evidence, scheduled_monitor_index=0)
    with pytest.raises(ValueError, match="scheduled gap"):
        build_residual_evidence(model, replace(view, valid=False, quality={"valid": False}, invalid_reason_codes=("BAD",)), scheduled_monitor_index=1)
    with pytest.raises(ValueError, match="differs"):
        ShiftPolicy("full", DomainShiftConfig()).monitor(
            ShiftPolicy("full", DomainShiftConfig()).fresh_state(),
            model,
            evidence,
            scheduled_monitor_index=2,
        )


def test_policy_state_slot_and_configuration_guards() -> None:
    detector = DomainShiftState(0.0, (), False, 0)
    invalid_slot = ValidationSlot(1, None, False, None, 0.25**2, "MISSING")
    with pytest.raises(ValueError, match="recovered_at"):
        ShiftPolicyState(detector, False, 3, ())
    with pytest.raises(ValueError, match="more than four"):
        ShiftPolicyState(detector, False, None, (invalid_slot,) * 5)
    with pytest.raises(ValueError, match="available validation"):
        replace(invalid_slot, observation_available=True)
    with pytest.raises(ValueError, match="cannot claim"):
        replace(invalid_slot, observation_sha256="a" * 64)
    with pytest.raises(ValueError, match="cannot have"):
        ValidationSlot(1, "a" * 64, True, True, 0.0, "BAD")
    with pytest.raises(ValueError, match="unknown SHIFT"):
        ShiftPolicy("bad", DomainShiftConfig())  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="greater than one"):
        ShiftPolicy("full", DomainShiftConfig(), inflation_factor=1.0)
    with pytest.raises(ValueError, match="positive"):
        ShiftPolicy("full", DomainShiftConfig(), invalid_penalty=0.0)


@pytest.mark.parametrize(
    ("method", "source", "updated"),
    [("frozen", "fixed", False), ("passive", "fixed", True), ("full", "active", True)],
)
def test_recovery_three_methods_obey_latch_and_update_rules(method, source, updated) -> None:
    model = blind_model()
    policy = ShiftPolicy(method, DomainShiftConfig())
    prior = replace(
        policy.fresh_state(),
        detector_state=DomainShiftState(2.0, (True,), True, 5),
    )
    passive = [(0.05, 0.0, 0.0)] * 12
    active_calls = []
    decision = policy.recovery_decision(
        prior,
        recovery_index=1,
        passive_commands=passive,
        active_selector=lambda: active_calls.append(True) or (0.1, 0.0, 0.0),
    )
    before = model.posterior_version
    candidate = policy.update_recovery(
        model,
        policy_observation(model),
        decision,
        detector_latched=True,
    )

    assert decision.source == source
    assert candidate.posterior_version == before + int(updated)
    assert bool(active_calls) is (method == "full")
    assert model.posterior_version == before


def test_recovered_sequence_uses_fixed_monitor_commands_and_stops_updates() -> None:
    policy = ShiftPolicy("full", DomainShiftConfig())
    prior = replace(
        policy.fresh_state(),
        detector_state=DomainShiftState(1.0, (True,), True, 5),
        recovered_at=4,
    )
    decision = policy.recovery_decision(
        prior,
        recovery_index=5,
        passive_commands=[(0.01 * index, 0.0, 0.0) for index in range(1, 13)],
        active_selector=lambda: pytest.fail("active selector called after recovery"),
    )

    assert decision.source == "post_recovery_monitor"
    assert decision.command == (0.05, 0.0, 0.0)
    assert not decision.update_enabled


def test_rolling_validation_uses_four_scheduled_slots_and_invalid_penalty() -> None:
    policy = ShiftPolicy("full", DomainShiftConfig())
    state = policy.fresh_state()
    for index in range(1, 5):
        result = policy.append_validation(
            state,
            scheduled_index=index,
            observation_sha256=f"{index:064x}",
            observation_available=True,
            observation_valid=True,
            residual=(0.03, 0.0, 0.0),
            invalid_reason=None,
            target_rmse=0.075,
        )
        state = replace(
            state,
            rolling_validation_slots=result.slots,
            recovered_at=result.recovered_at,
        )
    assert result.recovery_qualified
    assert result.recovered_at == 4

    invalid = policy.append_validation(
        replace(state, recovered_at=None),
        scheduled_index=5,
        observation_sha256=None,
        observation_available=False,
        observation_valid=None,
        residual=None,
        invalid_reason=None,
        target_rmse=0.14,
    )
    assert invalid.slots[-1].q_mps_equivalent_squared == pytest.approx(0.25**2)
    assert not invalid.recovery_qualified

    with pytest.raises(ValueError, match="consecutive"):
        policy.append_validation(
            state,
            scheduled_index=6,
            observation_sha256="a" * 64,
            observation_available=True,
            observation_valid=True,
            residual=(0.0, 0.0, 0.0),
            invalid_reason=None,
            target_rmse=0.1,
        )
    with pytest.raises(ValueError, match="require a residual"):
        policy.append_validation(
            policy.fresh_state(),
            scheduled_index=1,
            observation_sha256="a" * 64,
            observation_available=True,
            observation_valid=True,
            residual=None,
            invalid_reason=None,
            target_rmse=0.1,
        )


def test_pre_monitor_target_clips_and_invalid_slot_makes_sequence_ineligible() -> None:
    slots = tuple(
        ValidationSlot(index, f"{index:064x}", True, True, 0.01**2, None)
        for index in range(1, 5)
    )
    low = pre_monitor_target(slots)
    assert low.target_rmse_mps_equivalent == 0.075
    assert low.recovery_eligible
    invalid = replace(
        slots[-1],
        observation_sha256=None,
        observation_available=False,
        observation_valid=None,
        q_mps_equivalent_squared=0.25**2,
        invalid_reason="MISSING",
    )
    assert not pre_monitor_target((*slots[:3], invalid)).recovery_eligible


@pytest.mark.parametrize(
    ("role", "sequences", "primary", "sentinel", "planned"),
    [("DEV", 60, 2700, 120, 2820), ("CONFIRM", 240, 10800, 480, 11280)],
)
def test_shift_plan_and_each_sequence_have_exact_interleaved_cardinality(
    role, sequences, primary, sentinel, planned
) -> None:
    rows = generate_shift_schedule(
        dataset_role=role,
        run_id=f"SHIFT-{role}",
        robot_id="go2-fixture",
        schedule_seed=1701,
        maximum_verification_sets=3,
        maximum_context_returns=2,
        maximum_changeover_attempts=4,
    )

    plan = build_shift_plan(rows)
    first = materialize_shift_sequence(rows[0])

    assert (plan.sequences, plan.primary_motion_trials) == (sequences, primary)
    assert (plan.initial_planned_restore_sentinel_units, plan.planned_motion_units) == (
        sentinel,
        planned,
    )
    assert len(first) == 47
    assert [unit.stage for unit in first[21:27]] == [
        "RECOVERY",
        "VALID",
        "RECOVERY",
        "VALID",
        "RECOVERY",
        "VALID",
    ]


def restore_thresholds() -> NominalRestoreThresholds:
    return NominalRestoreThresholds(
        maximum_joint_rmse_mps_equivalent=0.05,
        maximum_abs_axis_residual_vx_vy_wz=(0.08, 0.08, 0.10),
        maximum_start_position_error_m=0.05,
        maximum_start_yaw_error_rad=0.10,
        maximum_stationary_speed_mps=0.02,
        maximum_reference_gap_s=0.05,
        required_control_mode="sport",
        required_gait_id="trot",
    )


def endpoint(*, residual=(0.01, 0.01, 0.02), valid=True) -> SentinelEndpointEvidence:
    return SentinelEndpointEvidence(
        valid,
        residual,
        0.01,
        0.01,
        0.01,
        0.01,
        "sport",
        "trot",
        False,
    )


def test_sentinel_formula_and_conditional_set_counting_are_separate_from_attempts() -> None:
    rows = generate_shift_schedule(
        dataset_role="DEV",
        run_id="SHIFT-DEV",
        robot_id="go2-fixture",
        schedule_seed=1,
        maximum_verification_sets=3,
        maximum_context_returns=1,
        maximum_changeover_attempts=2,
    )
    passed = evaluate_nominal_restore_set(1, (endpoint(), endpoint()), restore_thresholds())
    assert passed.set_passed
    assert not next_sentinel_verification_set(
        rows[0], passed, maximum_verification_sets=3
    ).activated_conditional_units

    failed = evaluate_nominal_restore_set(
        1, (endpoint(valid=False), endpoint(residual=(0.2, 0.0, 0.0))), restore_thresholds()
    )
    activation = next_sentinel_verification_set(
        rows[0], failed, maximum_verification_sets=3
    )
    assert not failed.set_passed
    assert activation.next_verification_set_id == 2
    assert len(activation.activated_conditional_units) == 2
    exhausted = next_sentinel_verification_set(
        rows[0], replace(failed, verification_set_id=3), maximum_verification_sets=3
    )
    assert exhausted.exhausted and not exhausted.activated_conditional_units

    endpoint_failed = replace(endpoint(), control_mode="wrong", safety_event=True)
    gate_failed = evaluate_nominal_restore_set(
        1, (endpoint_failed, endpoint()), restore_thresholds()
    )
    assert "SENTINEL_ENDPOINT_GATE_FAILED" in gate_failed.reason_codes
    with pytest.raises(ValueError, match="two sentinels"):
        evaluate_nominal_restore_set(1, (endpoint(),), restore_thresholds())
    with pytest.raises(ValueError, match="finite and positive"):
        replace(restore_thresholds(), maximum_reference_gap_s=0.0)
