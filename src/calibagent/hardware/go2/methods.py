"""Fresh P8 method construction and safety-aware adaptive ranking."""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Literal

import numpy as np

from calibagent.core.planning.candidates import CandidatePool, CommandSpace
from calibagent.core.planning.d_optimal import DOptimalPlanner
from calibagent.core.planning.ivr import IntegratedVariancePlanner, PlannerDiagnostics
from calibagent.core.planning.task import TaskDistribution
from calibagent.hardware.go2.config import CommandRow, TaskRow
from calibagent.hardware.go2.contracts import LogicalSafetyDecision
from calibagent.hardware.go2.model_factory import P8ModelBundle, P8ModelFactory
from calibagent.interfaces.types import VelocityCommand

NAV_METHOD_IDS = (
    "B0_raw",
    "B1_dense",
    "B2_lhs",
    "B3_sobol",
    "B4_d_opt",
    "B5_active_no_task",
    "B6_random",
    "B8_full",
)
SHIFT_METHOD_IDS = ("frozen", "passive", "full")


@dataclass(frozen=True)
class PlanningDiagnostic:
    pool_index: int
    rank: int
    score: float
    information_gain: float
    cost: float
    history_disallowed: bool
    safety_accepted: bool
    safety_reason_codes: tuple[str, ...]
    selected: bool


@dataclass(frozen=True)
class PlanningDecision:
    outcome: Literal["SAFE_SELECTION", "ALL_CANDIDATES_REJECTED"]
    diagnostics: tuple[PlanningDiagnostic, ...]
    selected_command: VelocityCommand | None


def rank_and_select_first_safe(
    diagnostics: PlannerDiagnostics,
    safety_evaluator: Callable[[VelocityCommand], LogicalSafetyDecision],
    *,
    duration_s: float,
) -> PlanningDecision:
    commands = np.asarray(diagnostics.commands, dtype=np.float64)
    arrays = (
        np.asarray(diagnostics.score, dtype=np.float64),
        np.asarray(diagnostics.information_gain, dtype=np.float64),
        np.asarray(diagnostics.cost, dtype=np.float64),
    )
    if commands.ndim != 2 or commands.shape[1] != 3 or any(
        values.shape != (len(commands),) for values in arrays
    ):
        raise ValueError("planner diagnostics have inconsistent shapes")
    if not math.isfinite(duration_s) or duration_s <= 0.0:
        raise ValueError("planner command duration must be finite and positive")
    score, information, cost = arrays
    order = sorted(range(len(commands)), key=lambda index: (-score[index], index))
    selected_index: int | None = None
    decisions: dict[int, LogicalSafetyDecision] = {}
    for index in order:
        command = VelocityCommand.from_array(commands[index], duration_s=duration_s)
        decision = safety_evaluator(command)
        decisions[index] = decision
        if selected_index is None and math.isfinite(float(score[index])) and decision.accepted:
            selected_index = index
    ranks = {pool_index: rank for rank, pool_index in enumerate(order, start=1)}
    rows = tuple(
        PlanningDiagnostic(
            pool_index=index,
            rank=ranks[index],
            score=float(score[index]),
            information_gain=float(information[index]),
            cost=float(cost[index]),
            history_disallowed=not math.isfinite(float(score[index])),
            safety_accepted=decisions[index].accepted,
            safety_reason_codes=decisions[index].reason_codes,
            selected=index == selected_index,
        )
        for index in range(len(commands))
    )
    return PlanningDecision(
        outcome="SAFE_SELECTION" if selected_index is not None else "ALL_CANDIDATES_REJECTED",
        diagnostics=rows,
        selected_command=(
            None
            if selected_index is None
            else VelocityCommand.from_array(commands[selected_index], duration_s=duration_s)
        ),
    )


PlannerKind = Literal["NONE", "D_OPT", "IVR_UNIFORM", "IVR_TASK"]


@dataclass
class NavMethod:
    method_id: str
    model_bundle: P8ModelBundle
    calibration_budget: int
    update_enabled: bool
    inverse_feedback_enabled: bool
    fixed_commands: tuple[VelocityCommand, ...]
    active_seed_commands: tuple[VelocityCommand, ...]
    planner_kind: PlannerKind
    planner: DOptimalPlanner | IntegratedVariancePlanner | None
    task_distribution: TaskDistribution | None
    history: list[VelocityCommand]


@dataclass(frozen=True)
class MethodFactoryConfig:
    command_lower: tuple[float, float, float]
    command_upper: tuple[float, float, float]
    maximum_linear_norm: float
    duration_s: float = 2.0
    duplicate_distance: float = 0.03


class P8MethodFactory:
    def __init__(
        self,
        model_factory: P8ModelFactory,
        config: MethodFactoryConfig,
        command_tables: Mapping[str, tuple[CommandRow, ...]],
        deployment_task_rows: tuple[TaskRow, ...],
    ) -> None:
        self.model_factory = model_factory
        self.config = config
        self.command_tables = command_tables
        required = {
            "candidate_pool",
            "dense_design",
            "lhs_design",
            "sobol_design",
            "random_design",
            "active_seed",
            "validation_commands",
        }
        if not required.issubset(command_tables):
            raise ValueError("method factory is missing a frozen NAV command table")
        if len(command_tables["dense_design"]) != 30:
            raise ValueError("B1 dense design must contain exactly 30 commands")
        if any(len(command_tables[name]) != 12 for name in ("lhs_design", "sobol_design", "random_design")):
            raise ValueError("B2/B3/B6 designs must contain exactly 12 commands")
        if len(command_tables["active_seed"]) != 6 or len(command_tables["validation_commands"]) != 8:
            raise ValueError("active seed and validation tables must contain 6 and 8 commands")
        space = CommandSpace(
            np.asarray(
                [
                    [config.command_lower[index], config.command_upper[index]]
                    for index in range(3)
                ],
                dtype=np.float64,
            ),
            config.maximum_linear_norm,
        )
        candidate_commands = np.asarray(
            [row.command for row in command_tables["candidate_pool"]], dtype=np.float64
        )
        self.candidate_pool = CandidatePool(candidate_commands, space)
        task_commands = np.asarray([row.command for row in deployment_task_rows], dtype=np.float64)
        task_weights = np.asarray([row.weight for row in deployment_task_rows], dtype=np.float64)
        self.deployment_task = TaskDistribution(task_commands, task_weights)
        self.uniform_task = TaskDistribution.uniform(candidate_commands)

    def _commands(self, name: str) -> tuple[VelocityCommand, ...]:
        return tuple(
            VelocityCommand(*row.command, self.config.duration_s)
            for row in self.command_tables[name]
        )

    def fresh_nav(self, method_id: str) -> NavMethod:
        if method_id not in NAV_METHOD_IDS:
            raise ValueError(f"unknown NAV method: {method_id}")
        model_bundle = self.model_factory.create()
        budgets = {"B0_raw": 0, "B1_dense": 30}
        budget = budgets.get(method_id, 12)
        fixed_name = {
            "B1_dense": "dense_design",
            "B2_lhs": "lhs_design",
            "B3_sobol": "sobol_design",
            "B6_random": "random_design",
        }.get(method_id)
        planner_kind: PlannerKind = "NONE"
        planner: DOptimalPlanner | IntegratedVariancePlanner | None = None
        task: TaskDistribution | None = None
        if method_id == "B4_d_opt":
            planner_kind = "D_OPT"
            planner = DOptimalPlanner(
                self.candidate_pool,
                duplicate_distance=self.config.duplicate_distance,
                duration_s=self.config.duration_s,
            )
        elif method_id in {"B5_active_no_task", "B8_full"}:
            planner_kind = "IVR_UNIFORM" if method_id == "B5_active_no_task" else "IVR_TASK"
            task = self.uniform_task if method_id == "B5_active_no_task" else self.deployment_task
            planner = IntegratedVariancePlanner(
                self.candidate_pool,
                duplicate_distance=self.config.duplicate_distance,
                duration_s=self.config.duration_s,
            )
        return NavMethod(
            method_id=method_id,
            model_bundle=model_bundle,
            calibration_budget=budget,
            update_enabled=method_id != "B0_raw",
            inverse_feedback_enabled=method_id != "B0_raw",
            fixed_commands=() if fixed_name is None else self._commands(fixed_name),
            active_seed_commands=(
                self._commands("active_seed")
                if method_id in {"B5_active_no_task", "B8_full"}
                else ()
            ),
            planner_kind=planner_kind,
            planner=planner,
            task_distribution=task,
            history=[],
        )

    def fresh_shift_model(self, shift_id: str, block_id: str, method_id: str) -> P8ModelBundle:
        if not shift_id or not block_id or method_id not in SHIFT_METHOD_IDS:
            raise ValueError("SHIFT model identity is incomplete or has an unknown method")
        return self.model_factory.create()
