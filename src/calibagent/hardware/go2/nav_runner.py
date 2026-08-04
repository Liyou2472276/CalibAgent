"""P8-NAV planning assertions and continuous command-session runner."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Literal

import numpy as np
from numpy.typing import NDArray

from calibagent.core.navigation.controller_state import (
    InverseSolver,
    NavigationControllerConfig,
    NavigationControllerInput,
    NavigationControllerOutput,
    NavigationControllerState,
    advance_navigation_controller_state,
    initial_navigation_controller_state,
)
from calibagent.core.navigation.waypoint import near_obstacle
from calibagent.hardware.go2.contracts import (
    CommandProposal,
    CommandSession,
    PhysicalAttemptCommit,
    RichRobotState,
)
from calibagent.hardware.go2.methods import NAV_METHOD_IDS
from calibagent.hardware.go2.schedule import MAPS, ScheduleRow
from calibagent.interfaces.types import VelocityCommand

NavigationTerminal = Literal["SAFETY_ABORT", "COLLISION", "TECH_ABORT", "SUCCESS", "TIMEOUT"]


@dataclass(frozen=True)
class NavPlanSummary:
    dataset_role: Literal["DEV", "CONFIRM"]
    blocks: int
    methods: int
    maps: int
    calibration_trials: int
    validation_trials: int
    navigation_episodes: int

    def require_frozen_cardinality(self) -> None:
        expected = (
            (5, 510, 320, 80)
            if self.dataset_role == "DEV"
            else (30, 3060, 1920, 480)
        )
        actual = (
            self.blocks,
            self.calibration_trials,
            self.validation_trials,
            self.navigation_episodes,
        )
        if actual != expected or self.methods != 8 or self.maps != 2:
            raise ValueError(
                "NAV plan cardinality differs from the frozen role design: "
                f"actual={actual}, expected={expected}, methods={self.methods}, maps={self.maps}"
            )


def build_nav_plan(rows: Sequence[ScheduleRow]) -> NavPlanSummary:
    if not rows:
        raise ValueError("NAV plan requires schedule rows")
    roles = {row.dataset_role for row in rows}
    if len(roles) != 1 or roles.pop() not in {"DEV", "CONFIRM"}:
        raise ValueError("NAV schedule rows must have one supported dataset role")
    role = rows[0].dataset_role
    if any(
        row.shift_id != "NOT_APPLICABLE"
        or row.method_id not in NAV_METHOD_IDS
        or tuple(sorted(row.map_order)) != tuple(sorted(MAPS))
        for row in rows
    ):
        raise ValueError("NAV schedule row identity or map pairing is invalid")
    expected_rows = len({row.block_id for row in rows}) * len(NAV_METHOD_IDS)
    if len(rows) != expected_rows or len({(row.block_id, row.method_id) for row in rows}) != len(
        rows
    ):
        raise ValueError("NAV schedule does not contain one row per block and method")
    unit_ids = [unit_id for row in rows for unit_id in row.planned_unit_ids]
    if len(unit_ids) != len(set(unit_ids)):
        raise ValueError("NAV schedule contains duplicate scientific unit IDs")
    summary = NavPlanSummary(
        dataset_role=role,
        blocks=len({row.block_id for row in rows}),
        methods=len({row.method_id for row in rows}),
        maps=len({map_id for row in rows for map_id in row.map_order}),
        calibration_trials=sum("/CAL/" in unit_id for unit_id in unit_ids),
        validation_trials=sum("/VALID/" in unit_id for unit_id in unit_ids),
        navigation_episodes=sum("/MAP/" in unit_id for unit_id in unit_ids),
    )
    if sum(
        marker in unit_id for unit_id in unit_ids for marker in ("/CAL/", "/VALID/", "/MAP/")
    ) != len(unit_ids):
        raise ValueError("NAV schedule contains an unknown planned unit kind")
    summary.require_frozen_cardinality()
    return summary


@dataclass(frozen=True)
class NavigationTerminalFlags:
    safety_abort: bool = False
    collision: bool = False
    tech_abort: bool = False
    success: bool = False
    timeout: bool = False


def resolve_navigation_terminal(flags: NavigationTerminalFlags) -> NavigationTerminal | None:
    for enabled, reason in (
        (flags.safety_abort, "SAFETY_ABORT"),
        (flags.collision, "COLLISION"),
        (flags.tech_abort, "TECH_ABORT"),
        (flags.success, "SUCCESS"),
        (flags.timeout, "TIMEOUT"),
    ):
        if enabled:
            return reason  # type: ignore[return-value]
    return None


@dataclass(frozen=True)
class NavigationEpisodeConfig:
    controller: NavigationControllerConfig
    timeout_s: float
    collision_footprint_radius_m: float
    obstacles: tuple[dict[str, object], ...]
    posterior_version: int

    def __post_init__(self) -> None:
        if (
            not math.isfinite(self.timeout_s)
            or self.timeout_s <= 0.0
            or not math.isfinite(self.collision_footprint_radius_m)
            or self.collision_footprint_radius_m <= 0.0
            or isinstance(self.posterior_version, bool)
            or self.posterior_version < 0
        ):
            raise ValueError("navigation episode configuration is invalid")
        samples = self.timeout_s * self.controller.control_rate_hz
        if not math.isclose(samples, round(samples), rel_tol=0.0, abs_tol=1e-12):
            raise ValueError("navigation timeout must contain an integer number of control samples")


@dataclass(frozen=True)
class NavigationEpisodeMetrics:
    terminal_reason: NavigationTerminal
    success: bool
    collision: bool
    completion_time_s: float
    path_length_m: float
    final_xy: tuple[float, float]
    goal_distance_m: float
    active_samples: int
    stall_recovery_attempts: int
    regular_recovery_attempts: int
    emergency_recovery_attempts: int
    velocity_feedback_updates: int
    height_rate_guard_updates: int
    high_rate_height_interlock_updates: int


@dataclass(frozen=True)
class NavigationEpisodeExecution:
    physical: PhysicalAttemptCommit
    metrics: NavigationEpisodeMetrics
    final_controller_state: NavigationControllerState


def _controller_input(state: RichRobotState, *, finished: bool = False) -> NavigationControllerInput:
    return NavigationControllerInput(
        np.asarray(state.reference.pose_se2[:2], dtype=np.float64),
        state.reference.pose_se2[2],
        np.asarray(state.causal_reference_body_twist, dtype=np.float64),
        state.onboard.base_height_m,
        finished,
    )


def _command(vector: NDArray[np.float64], duration_s: float) -> VelocityCommand:
    return VelocityCommand(
        vx=float(vector[0]),
        vy=float(vector[1]),
        wz=float(vector[2]),
        duration_s=duration_s,
    )


def navigation_proposal(
    output: NavigationControllerOutput,
    *,
    controller_cut_monotonic_ns: int,
    posterior_version: int,
    remaining_motion_s: float,
    duration_s: float,
) -> CommandProposal:
    state = output.state
    index = state.active_sample_index - 1
    metadata = {
        "waypoint_index": state.waypoint_index,
        "target_x": output.target_xy[0],
        "target_y": output.target_xy[1],
        "active_sample_index": index,
        "planner_tick": output.planner_tick,
        "desired_vx": float(state.desired[0]),
        "desired_vy": float(state.desired[1]),
        "desired_wz": float(state.desired[2]),
        "inverse_target_vx": float(state.inverse_target[0]),
        "inverse_target_vy": float(state.inverse_target[1]),
        "inverse_target_wz": float(state.inverse_target[2]),
        "filtered_velocity_vx": float(state.filtered_velocity[0]),
        "filtered_velocity_vy": float(state.filtered_velocity[1]),
        "filtered_velocity_wz": float(state.filtered_velocity[2]),
        "compensated_vx": float(output.candidate[0]),
        "compensated_vy": float(output.candidate[1]),
        "compensated_wz": float(output.candidate[2]),
        "posterior_version": posterior_version,
        "velocity_feedback_active": state.feedback_active,
        "velocity_feedback_updates": state.feedback_updates,
        "feedback_resume_after_s": state.feedback_resume_after_s,
        "height_guard_active": state.height_guard_active,
        "height_guard_ticks": state.height_guard_ticks,
        "height_guard_updates": state.height_guard_updates,
        "high_rate_interlock_active": state.high_rate_interlock_active,
        "high_rate_interlock_updates": state.high_rate_interlock_updates,
        "stall_ticks": state.stall_ticks,
        "recovery_ticks": state.recovery_ticks,
        "stall_recovery_active": state.recovery_active,
        "stall_recovery_attempts": state.recovery_attempts,
        "regular_recovery_attempts": state.regular_recovery_attempts,
        "emergency_recovery_active": state.emergency_recovery_active,
        "emergency_recovery_attempts": state.emergency_recovery_attempts,
        "controller_cut_monotonic_ns": controller_cut_monotonic_ns,
    }
    return CommandProposal(
        planned=_command(state.desired, duration_s),
        candidate=_command(output.candidate, duration_s),
        phase="NAVIGATE",
        motion_horizon_s=max(remaining_motion_s, 0.0),
        metadata=metadata,
    )


def execute_navigation_command_session(
    session: CommandSession,
    *,
    method_id: str,
    config: NavigationEpisodeConfig,
    reset_state: RichRobotState,
    first_warmup_deadline_ns: int,
    first_active_deadline_ns: int,
    inverse_solver: InverseSolver | None,
    posterior_sha256: Callable[[], str],
) -> NavigationEpisodeExecution:
    """Execute one already-authorized continuous NAV physical attempt.

    Scientific commit/checkpoint installation remains the orchestration
    layer's responsibility; this function owns the command session exactly
    once and returns its unique physical commit.
    """

    if method_id not in NAV_METHOD_IDS:
        raise ValueError(f"unknown NAV method: {method_id}")
    posterior_before = posterior_sha256()
    controller = initial_navigation_controller_state(
        config.controller, reset_base_height_m=reset_state.onboard.base_height_m
    )
    session.stabilize_zero(
        duration_s=config.controller.initial_stabilization_s,
        first_deadline_ns=first_warmup_deadline_ns,
    )
    warmup_input = _controller_input(reset_state)
    for _ in range(config.controller.warmup_steps):
        controller = advance_navigation_controller_state(
            controller,
            warmup_input,
            config.controller,
            method_id=method_id,
            inverse_solver=inverse_solver,
        ).state
    if controller.phase != "ACTIVE" or controller.active_sample_index != 0:
        raise RuntimeError("navigation controller did not enter ACTIVE at sample zero")

    period_ns_float = 1_000_000_000 / config.controller.control_rate_hz
    period_ns = round(period_ns_float)
    if not math.isclose(period_ns_float, period_ns, rel_tol=0.0, abs_tol=1e-9):
        raise ValueError("navigation control rate must map to integer nanosecond deadlines")
    maximum_samples = round(config.timeout_s * config.controller.control_rate_hz)
    previous_xy = np.asarray(reset_state.reference.pose_se2[:2], dtype=np.float64)
    path_length_m = 0.0
    terminal: NavigationTerminal | None = None
    final_xy = previous_xy.copy()

    for sample_index in range(maximum_samples):
        rich_state = session.snapshot()
        current_xy = np.asarray(rich_state.reference.pose_se2[:2], dtype=np.float64)
        path_length_m += float(np.linalg.norm(current_xy - previous_xy))
        previous_xy = current_xy
        final_xy = current_xy
        collision = bool(
            rich_state.health.collision_detected
            or near_obstacle(
                current_xy,
                list(config.obstacles),
                config.collision_footprint_radius_m,
            )
        )
        safety_abort = bool(rich_state.reason_codes)
        output = advance_navigation_controller_state(
            controller,
            _controller_input(rich_state, finished=collision or safety_abort),
            config.controller,
            method_id=method_id,
            inverse_solver=inverse_solver,
        )
        controller = output.state
        terminal = resolve_navigation_terminal(
            NavigationTerminalFlags(
                safety_abort=safety_abort,
                collision=collision,
                success=output.goal_reached,
            )
        )
        if terminal is not None:
            break
        elapsed_after_sample_s = (sample_index + 1) * config.controller.dt_s
        proposal = navigation_proposal(
            output,
            controller_cut_monotonic_ns=rich_state.cut_monotonic_ns,
            posterior_version=config.posterior_version,
            remaining_motion_s=config.timeout_s - elapsed_after_sample_s,
            duration_s=config.controller.dt_s,
        )
        session.publish_tick(
            proposal,
            controller_cut_monotonic_ns=rich_state.cut_monotonic_ns,
            scheduler_deadline_ns=first_active_deadline_ns + sample_index * period_ns,
        )
    if terminal is None:
        terminal = "TIMEOUT"
    if posterior_sha256() != posterior_before:
        physical = session.abort(
            "NAV_POSTERIOR_CHANGED", kind="internal_fault", serious=False
        )
        raise RuntimeError(
            "NAV episode changed its frozen posterior after physical commit "
            f"{physical.commit.event_sha256}"
        )
    if terminal in {"SAFETY_ABORT", "COLLISION"}:
        physical = session.abort(
            terminal,
            kind="safety",
            serious=session.assess_online_serious_event(terminal),
        )
    elif terminal == "TECH_ABORT":
        physical = session.abort(terminal, kind="technical", serious=False)
    else:
        physical = session.close(terminal)
    completion_time_s = (
        (controller.active_sample_index - 1) * config.controller.dt_s
        if terminal == "SUCCESS"
        else config.timeout_s
    )
    goal = np.asarray(config.controller.waypoints[-1], dtype=np.float64)
    metrics = NavigationEpisodeMetrics(
        terminal_reason=terminal,
        success=terminal == "SUCCESS",
        collision=terminal == "COLLISION",
        completion_time_s=completion_time_s,
        path_length_m=path_length_m,
        final_xy=(float(final_xy[0]), float(final_xy[1])),
        goal_distance_m=float(np.linalg.norm(goal - final_xy)),
        active_samples=controller.active_sample_index,
        stall_recovery_attempts=controller.recovery_attempts,
        regular_recovery_attempts=controller.regular_recovery_attempts,
        emergency_recovery_attempts=controller.emergency_recovery_attempts,
        velocity_feedback_updates=controller.feedback_updates,
        height_rate_guard_updates=controller.height_guard_updates,
        high_rate_height_interlock_updates=controller.high_rate_interlock_updates,
    )
    return NavigationEpisodeExecution(physical, metrics, controller)
