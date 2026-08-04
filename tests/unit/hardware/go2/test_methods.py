from __future__ import annotations

import numpy as np
import pytest

from calibagent.core.planning.ivr import PlannerDiagnostics
from calibagent.hardware.go2.config import (
    load_command_table,
    load_task_table,
    raw_file_sha256,
)
from calibagent.hardware.go2.contracts import LogicalSafetyDecision
from calibagent.hardware.go2.methods import (
    NAV_METHOD_IDS,
    MethodFactoryConfig,
    P8MethodFactory,
    rank_and_select_first_safe,
)
from calibagent.hardware.go2.model_factory import P8ModelFactory

from .test_model_factory import COMMANDS, model_config


def method_factory() -> P8MethodFactory:
    root = COMMANDS / "nav"
    tables = {}
    for name in (
        "candidate_pool",
        "dense_design",
        "lhs_design",
        "sobol_design",
        "random_design",
        "active_seed",
        "validation_commands",
    ):
        path = root / f"{name}.csv"
        tables[name] = load_command_table(
            path,
            raw_file_sha256(path),
            lower_vx_vy_wz=(-0.3, -0.15, -0.3),
            upper_vx_vy_wz=(0.3, 0.15, 0.3),
            maximum_linear_norm=0.5,
        )
    task_path = root / "task_distribution.csv"
    tasks = load_task_table(task_path, raw_file_sha256(task_path))
    return P8MethodFactory(
        P8ModelFactory(model_config()),
        MethodFactoryConfig((-0.3, -0.15, -0.3), (0.3, 0.15, 0.3), 0.5),
        tables,
        tasks,
    )


def test_all_eight_nav_methods_have_exact_budget_and_online_semantics() -> None:
    factory = method_factory()
    methods = {method_id: factory.fresh_nav(method_id) for method_id in NAV_METHOD_IDS}

    assert [methods[name].calibration_budget for name in NAV_METHOD_IDS] == [0, 30, 12, 12, 12, 12, 12, 12]
    assert not methods["B0_raw"].update_enabled
    assert not methods["B0_raw"].inverse_feedback_enabled
    assert methods["B0_raw"].model_bundle.model.posterior_version == 0
    assert len(methods["B1_dense"].fixed_commands) == 30
    assert len(methods["B2_lhs"].fixed_commands) == 12
    assert len(methods["B3_sobol"].fixed_commands) == 12
    assert len(methods["B6_random"].fixed_commands) == 12
    assert len(methods["B5_active_no_task"].active_seed_commands) == 6
    assert len(methods["B8_full"].active_seed_commands) == 6
    assert methods["B4_d_opt"].planner_kind == "D_OPT"
    assert methods["B5_active_no_task"].planner_kind == "IVR_UNIFORM"
    assert methods["B8_full"].planner_kind == "IVR_TASK"
    assert all(methods[left].history is not methods[right].history for left in NAV_METHOD_IDS for right in NAV_METHOD_IDS if left != right)


def test_b6_runtime_uses_only_frozen_csv_and_never_calls_rng(monkeypatch) -> None:
    factory = method_factory()
    monkeypatch.setattr(np.random, "default_rng", lambda *args, **kwargs: pytest.fail("runtime RNG"))

    method = factory.fresh_nav("B6_random")

    assert len(method.fixed_commands) == method.calibration_budget == 12


def test_shift_models_are_fresh_for_every_sequence() -> None:
    factory = method_factory()
    first = factory.fresh_shift_model("R1", "BLOCK_01", "full")
    second = factory.fresh_shift_model("R1", "BLOCK_01", "full")

    assert first.model is not second.model
    first.model.update_batch(np.asarray([[0.1, 0.0, 0.0]]), np.asarray([[0.08, 0.0, 0.0]]))
    assert first.model.posterior_version == 1
    assert second.model.posterior_version == 0


def test_rank_adapter_evaluates_full_pool_and_selects_first_safe_stably() -> None:
    diagnostics = PlannerDiagnostics(
        commands=np.asarray([[0.1, 0.0, 0.0], [0.0, 0.1, 0.0], [-0.1, 0.0, 0.0]]),
        information_gain=np.asarray([3.0, 2.0, 1.0]),
        cost=np.zeros(3),
        score=np.asarray([3.0, 2.0, 2.0]),
    )
    calls = []

    def safety(command):
        calls.append(command)
        accepted = command.vx <= 0.0
        return LogicalSafetyDecision(accepted, command if accepted else None, () if accepted else ("REJECT",))

    decision = rank_and_select_first_safe(diagnostics, safety, duration_s=2.0)

    assert len(calls) == 3
    assert decision.outcome == "SAFE_SELECTION"
    assert decision.selected_command is not None
    assert decision.selected_command.as_array() == pytest.approx((0.0, 0.1, 0.0))
    assert [row.rank for row in decision.diagnostics] == [1, 2, 3]
    assert sum(row.selected for row in decision.diagnostics) == 1


def test_rank_adapter_returns_typed_all_rejected_without_mutation() -> None:
    commands = np.asarray([[0.1, 0.0, 0.0], [0.0, 0.1, 0.0]])
    diagnostics = PlannerDiagnostics(commands, np.ones(2), np.zeros(2), np.asarray([1.0, -np.inf]))
    before = commands.copy()

    decision = rank_and_select_first_safe(
        diagnostics,
        lambda command: LogicalSafetyDecision(False, None, ("WORKSPACE_LIMIT",)),
        duration_s=2.0,
    )

    assert decision.outcome == "ALL_CANDIDATES_REJECTED"
    assert decision.selected_command is None
    assert len(decision.diagnostics) == 2
    assert decision.diagnostics[1].history_disallowed
    np.testing.assert_array_equal(commands, before)


def test_rank_adapter_rejects_malformed_diagnostics_and_duration() -> None:
    malformed = PlannerDiagnostics(
        np.zeros((2, 2)), np.ones(2), np.zeros(2), np.ones(2)
    )
    with pytest.raises(ValueError, match="inconsistent"):
        rank_and_select_first_safe(
            malformed,
            lambda command: LogicalSafetyDecision(True, command, ()),
            duration_s=2.0,
        )
    valid = PlannerDiagnostics(np.zeros((1, 3)), np.ones(1), np.zeros(1), np.ones(1))
    with pytest.raises(ValueError, match="duration"):
        rank_and_select_first_safe(
            valid,
            lambda command: LogicalSafetyDecision(True, command, ()),
            duration_s=0.0,
        )


def test_method_factory_rejects_unknown_method_identities() -> None:
    factory = method_factory()
    with pytest.raises(ValueError, match="unknown NAV"):
        factory.fresh_nav("B7_unknown")
    with pytest.raises(ValueError, match="SHIFT model identity"):
        factory.fresh_shift_model("", "BLOCK", "full")
