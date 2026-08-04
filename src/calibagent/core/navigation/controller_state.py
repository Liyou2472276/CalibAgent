"""Pure P7/P8 navigation controller lifecycle.

The state transition in this module owns every persistent controller value.
It deliberately has no clock, ROS, filesystem, recorder, or model dependency;
an inverse solver is supplied as a deterministic callback.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from typing import Any, Literal, TypeAlias

import numpy as np
from numpy.typing import NDArray

from calibagent.core.compensation.inverse import bounded_velocity_feedback_target
from calibagent.core.navigation.waypoint import planner_command, slew_limit
from calibagent.core.safety.filter import (
    height_rate_guarded_command,
    predictive_height_interlock,
)

Vec2: TypeAlias = NDArray[np.float64]
Vec3: TypeAlias = NDArray[np.float64]
ControllerPhase: TypeAlias = Literal["WARMUP", "ACTIVE", "TERMINAL"]


def _immutable_vector(value: Any, size: int, name: str) -> NDArray[np.float64]:
    vector = np.asarray(value, dtype=np.float64)
    if vector.shape != (size,) or not np.all(np.isfinite(vector)):
        raise ValueError(f"{name} must be a finite float64 vector of length {size}")
    result = vector.copy()
    result.flags.writeable = False
    return result


@dataclass(frozen=True)
class NavigationControllerConfig:
    control_rate_hz: int
    planner_rate_hz: int
    initial_stabilization_s: float
    waypoints: tuple[tuple[float, float], ...]
    waypoint_radius_m: float
    goal_radius_m: float
    cruise_speed_mps: float
    position_gain: float
    maximum_lateral_speed_mps: float
    heading_gain: float
    maximum_yaw_rate_rps: float
    maximum_linear_accel_mps2: float
    maximum_angular_accel_rps2: float
    feedback_ema_alpha: float
    feedback_startup_delay_s: float
    feedback_recovery_reengagement_delay_s: float
    feedback_gain: float
    feedback_maximum_correction: tuple[float, float, float]
    feedback_activation_threshold: float
    stall_minimum_desired_speed_mps: float
    stall_maximum_actual_speed_mps: float
    stall_maximum_base_height_m: float
    stall_emergency_base_height_m: float
    stall_detection_s: float
    stall_zero_command_s: float
    stall_emergency_zero_command_s: float
    stall_maximum_attempts: int
    stall_maximum_emergency_attempts: int
    height_guard_hold_s: float
    height_guard_activation_height_m: float
    height_guard_minimum_drop_m: float
    height_guard_maximum_linear_norm: float
    high_rate_interlock_enabled: bool
    high_rate_activation_height_m: float
    high_rate_release_height_m: float
    high_rate_minimum_clearance_m: float
    high_rate_prediction_steps: int
    safety_minimum_base_height_m: float

    def __post_init__(self) -> None:
        if (
            isinstance(self.control_rate_hz, bool)
            or isinstance(self.planner_rate_hz, bool)
            or self.control_rate_hz <= 0
            or self.planner_rate_hz <= 0
            or self.control_rate_hz % self.planner_rate_hz
        ):
            raise ValueError("control rate must be a positive integer multiple of planner rate")
        if len(self.waypoints) < 1 or any(
            len(point) != 2 or not all(math.isfinite(value) for value in point)
            for point in self.waypoints
        ):
            raise ValueError("navigation waypoints must be finite 2D points")
        positive = (
            self.initial_stabilization_s,
            self.waypoint_radius_m,
            self.goal_radius_m,
            self.cruise_speed_mps,
            self.position_gain,
            self.maximum_lateral_speed_mps,
            self.heading_gain,
            self.maximum_yaw_rate_rps,
            self.maximum_linear_accel_mps2,
            self.maximum_angular_accel_rps2,
            self.stall_minimum_desired_speed_mps,
            self.stall_maximum_actual_speed_mps,
            self.stall_maximum_base_height_m,
            self.stall_emergency_base_height_m,
            self.stall_detection_s,
            self.stall_zero_command_s,
            self.stall_emergency_zero_command_s,
            self.height_guard_hold_s,
            self.height_guard_activation_height_m,
            self.height_guard_minimum_drop_m,
            self.height_guard_maximum_linear_norm,
            self.safety_minimum_base_height_m,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in positive):
            raise ValueError("navigation controller positive parameters are invalid")
        if not 0.0 <= self.feedback_ema_alpha <= 1.0:
            raise ValueError("velocity feedback EMA alpha must be within [0, 1]")
        nonnegative = (
            self.feedback_startup_delay_s,
            self.feedback_recovery_reengagement_delay_s,
            self.feedback_gain,
            self.feedback_activation_threshold,
            *self.feedback_maximum_correction,
            self.high_rate_minimum_clearance_m,
        )
        if not all(math.isfinite(value) and value >= 0.0 for value in nonnegative):
            raise ValueError("navigation controller nonnegative parameters are invalid")
        if (
            isinstance(self.stall_maximum_attempts, bool)
            or isinstance(self.stall_maximum_emergency_attempts, bool)
            or self.stall_maximum_attempts < 0
            or self.stall_maximum_emergency_attempts < 0
            or isinstance(self.high_rate_prediction_steps, bool)
            or self.high_rate_prediction_steps < 1
        ):
            raise ValueError("navigation controller counters are invalid")
        if self.high_rate_interlock_enabled and not (
            self.high_rate_release_height_m > self.high_rate_activation_height_m
            > self.safety_minimum_base_height_m + self.high_rate_minimum_clearance_m
        ):
            raise ValueError("high-rate height thresholds are not strictly nested")

    @classmethod
    def from_mapping(
        cls,
        navigation: Mapping[str, Any],
        *,
        waypoints: tuple[tuple[float, float], ...],
        safety_minimum_base_height_m: float,
    ) -> NavigationControllerConfig:
        feedback = navigation["velocity_feedback"]
        recovery = navigation["stall_recovery"]
        height_guard = navigation["height_rate_guard"]
        high_rate = height_guard["high_rate_interlock"]
        maximum_correction = tuple(float(value) for value in feedback["maximum_correction"])
        if len(maximum_correction) != 3:
            raise ValueError("velocity feedback maximum correction must contain three values")
        return cls(
            control_rate_hz=int(navigation["control_rate_hz"]),
            planner_rate_hz=int(navigation["planner_rate_hz"]),
            initial_stabilization_s=float(navigation["initial_stabilization_s"]),
            waypoints=waypoints,
            waypoint_radius_m=float(navigation["waypoint_radius_m"]),
            goal_radius_m=float(navigation["goal_radius_m"]),
            cruise_speed_mps=float(navigation["cruise_speed_mps"]),
            position_gain=float(navigation["position_gain"]),
            maximum_lateral_speed_mps=float(navigation["maximum_lateral_speed_mps"]),
            heading_gain=float(navigation["heading_gain"]),
            maximum_yaw_rate_rps=float(navigation["maximum_yaw_rate_rps"]),
            maximum_linear_accel_mps2=float(navigation["maximum_linear_accel_mps2"]),
            maximum_angular_accel_rps2=float(navigation["maximum_angular_accel_rps2"]),
            feedback_ema_alpha=float(feedback["ema_alpha"]),
            feedback_startup_delay_s=float(feedback["startup_delay_s"]),
            feedback_recovery_reengagement_delay_s=float(
                feedback["recovery_reengagement_delay_s"]
            ),
            feedback_gain=float(feedback["gain"]),
            feedback_maximum_correction=(
                maximum_correction[0], maximum_correction[1], maximum_correction[2]
            ),
            feedback_activation_threshold=float(feedback["activation_threshold"]),
            stall_minimum_desired_speed_mps=float(recovery["minimum_desired_speed_mps"]),
            stall_maximum_actual_speed_mps=float(recovery["maximum_actual_speed_mps"]),
            stall_maximum_base_height_m=float(recovery["maximum_base_height_m"]),
            stall_emergency_base_height_m=float(recovery["emergency_base_height_m"]),
            stall_detection_s=float(recovery["detection_s"]),
            stall_zero_command_s=float(recovery["zero_command_s"]),
            stall_emergency_zero_command_s=float(recovery["emergency_zero_command_s"]),
            stall_maximum_attempts=int(recovery["maximum_attempts"]),
            stall_maximum_emergency_attempts=int(recovery["maximum_emergency_attempts"]),
            height_guard_hold_s=float(height_guard["hold_s"]),
            height_guard_activation_height_m=float(height_guard["activation_height_m"]),
            height_guard_minimum_drop_m=float(
                height_guard["minimum_drop_per_planner_tick_m"]
            ),
            height_guard_maximum_linear_norm=float(
                height_guard["maximum_linear_command_norm"]
            ),
            high_rate_interlock_enabled=bool(high_rate["enabled"]),
            high_rate_activation_height_m=float(high_rate["activation_height_m"]),
            high_rate_release_height_m=float(high_rate["release_height_m"]),
            high_rate_minimum_clearance_m=float(high_rate["minimum_clearance_m"]),
            high_rate_prediction_steps=int(high_rate["prediction_steps"]),
            safety_minimum_base_height_m=float(safety_minimum_base_height_m),
        )

    @property
    def dt_s(self) -> float:
        return 1.0 / self.control_rate_hz

    @property
    def control_dt_s(self) -> float:
        return 1.0 / self.planner_rate_hz

    @property
    def decimation(self) -> int:
        return self.control_rate_hz // self.planner_rate_hz

    @property
    def warmup_steps(self) -> int:
        return round(self.initial_stabilization_s * self.control_rate_hz)

    @property
    def height_guard_hold_ticks(self) -> int:
        return max(1, round(self.height_guard_hold_s * self.planner_rate_hz))

    @property
    def recovery_detection_ticks(self) -> int:
        return max(1, round(self.stall_detection_s * self.planner_rate_hz))

    @property
    def recovery_zero_ticks(self) -> int:
        return max(1, round(self.stall_zero_command_s * self.planner_rate_hz))

    @property
    def emergency_zero_ticks(self) -> int:
        return max(1, round(self.stall_emergency_zero_command_s * self.planner_rate_hz))

    def waypoint_navigation(self) -> dict[str, float]:
        return {
            "cruise_speed_mps": self.cruise_speed_mps,
            "position_gain": self.position_gain,
            "maximum_lateral_speed_mps": self.maximum_lateral_speed_mps,
            "heading_gain": self.heading_gain,
            "maximum_yaw_rate_rps": self.maximum_yaw_rate_rps,
            "maximum_linear_accel_mps2": self.maximum_linear_accel_mps2,
            "maximum_angular_accel_rps2": self.maximum_angular_accel_rps2,
        }


@dataclass(frozen=True)
class NavigationControllerInput:
    pose_xy: Vec2
    yaw_rad: float
    raw_causal_control_velocity: Vec3
    base_height_m: float
    finished: bool = False

    def __post_init__(self) -> None:
        object.__setattr__(self, "pose_xy", _immutable_vector(self.pose_xy, 2, "pose_xy"))
        object.__setattr__(
            self,
            "raw_causal_control_velocity",
            _immutable_vector(
                self.raw_causal_control_velocity, 3, "raw_causal_control_velocity"
            ),
        )
        if not math.isfinite(self.yaw_rad) or not math.isfinite(self.base_height_m):
            raise ValueError("controller pose yaw and base height must be finite")


@dataclass(frozen=True)
class InverseSolveRequest:
    inverse_target: Vec3
    previous_compensated: Vec3
    controller_input: NavigationControllerInput
    active_sample_index: int
    elapsed_s: float

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "inverse_target", _immutable_vector(self.inverse_target, 3, "inverse_target")
        )
        object.__setattr__(
            self,
            "previous_compensated",
            _immutable_vector(self.previous_compensated, 3, "previous_compensated"),
        )


@dataclass(frozen=True)
class InverseSolveResult:
    command: Vec3
    objective: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "command", _immutable_vector(self.command, 3, "command"))
        if not math.isfinite(self.objective):
            raise ValueError("inverse objective must be finite")


InverseSolver: TypeAlias = Callable[[InverseSolveRequest], InverseSolveResult]


@dataclass(frozen=True)
class NavigationControllerState:
    phase: ControllerPhase
    warmup_sample_index: int
    active_sample_index: int
    waypoint_index: int
    desired: Vec3
    inverse_target: Vec3
    filtered_velocity: Vec3
    compensated: Vec3
    inverse_objective: float
    stall_ticks: int
    recovery_ticks: int
    recovery_attempts: int
    regular_recovery_attempts: int
    emergency_recovery_attempts: int
    recovery_active: bool
    emergency_recovery_active: bool
    feedback_active: bool
    feedback_updates: int
    feedback_resume_after_s: float
    height_guard_ticks: int
    height_guard_active: bool
    height_guard_updates: int
    high_rate_interlock_active: bool
    high_rate_interlock_updates: int
    previous_planner_height_m: float
    previous_sample_height_m: float
    finished: bool

    def __post_init__(self) -> None:
        for name in ("desired", "inverse_target", "filtered_velocity", "compensated"):
            object.__setattr__(self, name, _immutable_vector(getattr(self, name), 3, name))
        counters = (
            self.warmup_sample_index,
            self.active_sample_index,
            self.waypoint_index,
            self.stall_ticks,
            self.recovery_ticks,
            self.recovery_attempts,
            self.regular_recovery_attempts,
            self.emergency_recovery_attempts,
            self.feedback_updates,
            self.height_guard_ticks,
            self.height_guard_updates,
            self.high_rate_interlock_updates,
        )
        if any(isinstance(value, bool) or value < 0 for value in counters):
            raise ValueError("navigation controller counters must be nonnegative integers")
        finite = (
            self.feedback_resume_after_s,
            self.previous_planner_height_m,
            self.previous_sample_height_m,
        )
        if not all(math.isfinite(value) for value in finite):
            raise ValueError("navigation controller scalar state is invalid")
        if not (math.isfinite(self.inverse_objective) or math.isnan(self.inverse_objective)):
            raise ValueError("inverse objective must be finite or NaN")


@dataclass(frozen=True)
class NavigationControllerOutput:
    state: NavigationControllerState
    candidate: Vec3
    planner_tick: bool
    target_xy: tuple[float, float]
    goal_reached: bool
    inverse_request: InverseSolveRequest | None

    def __post_init__(self) -> None:
        object.__setattr__(self, "candidate", _immutable_vector(self.candidate, 3, "candidate"))


def initial_navigation_controller_state(
    config: NavigationControllerConfig, *, reset_base_height_m: float
) -> NavigationControllerState:
    if not math.isfinite(reset_base_height_m):
        raise ValueError("reset base height must be finite")
    zero = np.zeros(3, dtype=np.float64)
    return NavigationControllerState(
        phase="WARMUP" if config.warmup_steps else "ACTIVE",
        warmup_sample_index=0,
        active_sample_index=0,
        waypoint_index=0,
        desired=zero,
        inverse_target=zero,
        filtered_velocity=zero,
        compensated=zero,
        inverse_objective=float("nan"),
        stall_ticks=0,
        recovery_ticks=0,
        recovery_attempts=0,
        regular_recovery_attempts=0,
        emergency_recovery_attempts=0,
        recovery_active=False,
        emergency_recovery_active=False,
        feedback_active=False,
        feedback_updates=0,
        feedback_resume_after_s=config.feedback_startup_delay_s,
        height_guard_ticks=0,
        height_guard_active=False,
        height_guard_updates=0,
        high_rate_interlock_active=False,
        high_rate_interlock_updates=0,
        previous_planner_height_m=reset_base_height_m,
        previous_sample_height_m=reset_base_height_m,
        finished=False,
    )


def advance_navigation_controller_state(
    state: NavigationControllerState,
    controller_input: NavigationControllerInput,
    config: NavigationControllerConfig,
    *,
    method_id: str,
    inverse_solver: InverseSolver | None,
) -> NavigationControllerOutput:
    """Advance exactly one warmup or active control sample."""

    if state.phase == "TERMINAL":
        raise RuntimeError("terminal navigation controller state cannot advance")
    target_xy = config.waypoints[min(state.waypoint_index, len(config.waypoints) - 1)]
    if state.phase == "WARMUP":
        next_warmup = state.warmup_sample_index + 1
        if next_warmup > config.warmup_steps:
            raise RuntimeError("navigation warmup exceeded its frozen sample count")
        new_state = replace(
            state,
            phase="ACTIVE" if next_warmup == config.warmup_steps else "WARMUP",
            warmup_sample_index=next_warmup,
        )
        return NavigationControllerOutput(
            new_state, np.zeros(3, dtype=np.float64), False, target_xy, False, None
        )

    sample_index = state.active_sample_index
    elapsed_s = sample_index * config.dt_s
    planner_tick = sample_index % config.decimation == 0
    desired = state.desired.copy()
    inverse_target = state.inverse_target.copy()
    filtered_velocity = state.filtered_velocity.copy()
    compensated = state.compensated.copy()
    inverse_objective = state.inverse_objective
    waypoint_index = state.waypoint_index
    stall_ticks = state.stall_ticks
    recovery_ticks = state.recovery_ticks
    recovery_attempts = state.recovery_attempts
    regular_attempts = state.regular_recovery_attempts
    emergency_attempts = state.emergency_recovery_attempts
    recovery_active = state.recovery_active
    emergency_active = state.emergency_recovery_active
    feedback_active = state.feedback_active
    feedback_updates = state.feedback_updates
    feedback_resume_after_s = state.feedback_resume_after_s
    height_guard_ticks = state.height_guard_ticks
    height_guard_active = state.height_guard_active
    height_guard_updates = state.height_guard_updates
    high_rate_active = state.high_rate_interlock_active
    high_rate_updates = state.high_rate_interlock_updates
    previous_planner_height = state.previous_planner_height_m
    previous_sample_height = state.previous_sample_height_m
    finished = state.finished or controller_input.finished
    goal_reached = False
    inverse_request: InverseSolveRequest | None = None

    if planner_tick:
        filtered_velocity = (
            config.feedback_ema_alpha * controller_input.raw_causal_control_velocity
            + (1.0 - config.feedback_ema_alpha) * filtered_velocity
        )
        if finished:
            desired = np.zeros(3, dtype=np.float64)
            inverse_target = np.zeros(3, dtype=np.float64)
            compensated = np.zeros(3, dtype=np.float64)
            feedback_active = False
            height_guard_active = False
            height_guard_ticks = 0
        else:
            waypoints = np.asarray(config.waypoints, dtype=np.float64)
            while waypoint_index < len(waypoints) - 1:
                distance = np.linalg.norm(waypoints[waypoint_index] - controller_input.pose_xy)
                if distance > config.waypoint_radius_m:
                    break
                waypoint_index += 1
            goal_distance = np.linalg.norm(waypoints[-1] - controller_input.pose_xy)
            if waypoint_index == len(waypoints) - 1 and goal_distance <= config.goal_radius_m:
                goal_reached = True
                finished = True
                desired = np.zeros(3, dtype=np.float64)
                inverse_target = np.zeros(3, dtype=np.float64)
                compensated = np.zeros(3, dtype=np.float64)
                feedback_active = False
                height_guard_active = False
                height_guard_ticks = 0
            else:
                target = waypoints[waypoint_index]
                desired = planner_command(
                    controller_input.pose_xy,
                    controller_input.yaw_rad,
                    target,
                    config.waypoint_navigation(),
                )
                actual_speed = float(
                    np.linalg.norm(controller_input.raw_causal_control_velocity[:2])
                )
                stalled = bool(
                    np.linalg.norm(desired[:2]) >= config.stall_minimum_desired_speed_mps
                    and actual_speed <= config.stall_maximum_actual_speed_mps
                    and controller_input.base_height_m <= config.stall_maximum_base_height_m
                )
                stall_ticks = stall_ticks + 1 if stalled else 0
                emergency_trigger = bool(
                    controller_input.base_height_m <= config.stall_emergency_base_height_m
                )
                regular_trigger = stall_ticks >= config.recovery_detection_ticks
                use_emergency = bool(
                    emergency_trigger
                    and emergency_attempts < config.stall_maximum_emergency_attempts
                )
                use_regular = bool(
                    not use_emergency
                    and regular_trigger
                    and regular_attempts < config.stall_maximum_attempts
                )
                if recovery_ticks == 0 and (use_emergency or use_regular):
                    recovery_ticks = (
                        config.emergency_zero_ticks
                        if use_emergency
                        else config.recovery_zero_ticks
                    )
                    recovery_attempts += 1
                    regular_attempts += int(use_regular)
                    emergency_attempts += int(use_emergency)
                    emergency_active = use_emergency
                    stall_ticks = 0
                recovery_active = recovery_ticks > 0
                if recovery_active:
                    proposed = np.zeros(3, dtype=np.float64)
                    inverse_target = desired.copy()
                    feedback_active = False
                    inverse_objective = float("nan")
                    recovery_ticks -= 1
                    if recovery_ticks == 0:
                        emergency_active = False
                        feedback_resume_after_s = max(
                            feedback_resume_after_s,
                            elapsed_s + config.feedback_recovery_reengagement_delay_s,
                        )
                    compensated = np.zeros(3, dtype=np.float64)
                    height_guard_active = False
                    height_guard_ticks = 0
                else:
                    if method_id == "B0_raw":
                        proposed = desired.copy()
                        inverse_target = desired.copy()
                        feedback_active = False
                        inverse_objective = float("nan")
                    else:
                        if inverse_solver is None:
                            raise ValueError("non-B0 navigation requires an inverse solver")
                        if elapsed_s < feedback_resume_after_s:
                            inverse_target = desired.copy()
                            feedback_active = False
                        else:
                            inverse_target = bounded_velocity_feedback_target(
                                desired,
                                filtered_velocity,
                                gain=config.feedback_gain,
                                maximum_correction=config.feedback_maximum_correction,
                                activation_threshold=config.feedback_activation_threshold,
                            )
                            feedback_active = bool(
                                np.linalg.norm(inverse_target - desired) > 1e-9
                            )
                            feedback_updates += int(feedback_active)
                        inverse_request = InverseSolveRequest(
                            inverse_target,
                            state.compensated,
                            controller_input,
                            sample_index,
                            elapsed_s,
                        )
                        solution = inverse_solver(inverse_request)
                        proposed = solution.command.copy()
                        inverse_objective = solution.objective
                    _, guard_now = height_rate_guarded_command(
                        proposed,
                        base_height_m=controller_input.base_height_m,
                        previous_base_height_m=previous_planner_height,
                        activation_height_m=config.height_guard_activation_height_m,
                        minimum_drop_m=config.height_guard_minimum_drop_m,
                        maximum_linear_norm=config.height_guard_maximum_linear_norm,
                        force_active=height_guard_ticks > 0,
                    )
                    slewed = slew_limit(
                        proposed,
                        state.compensated,
                        config.waypoint_navigation(),
                        config.control_dt_s,
                    )
                    compensated, _ = height_rate_guarded_command(
                        slewed,
                        base_height_m=controller_input.base_height_m,
                        previous_base_height_m=previous_planner_height,
                        activation_height_m=config.height_guard_activation_height_m,
                        minimum_drop_m=config.height_guard_minimum_drop_m,
                        maximum_linear_norm=config.height_guard_maximum_linear_norm,
                        force_active=guard_now,
                    )
                    if guard_now:
                        if height_guard_ticks == 0:
                            height_guard_ticks = config.height_guard_hold_ticks
                        height_guard_active = True
                        height_guard_updates += 1
                        height_guard_ticks -= 1
                    else:
                        height_guard_active = False
        previous_planner_height = controller_input.base_height_m

    if config.high_rate_interlock_enabled:
        if finished:
            high_rate_active = False
        else:
            high_rate_active, _ = predictive_height_interlock(
                base_height_m=controller_input.base_height_m,
                previous_base_height_m=previous_sample_height,
                activation_height_m=config.high_rate_activation_height_m,
                release_height_m=config.high_rate_release_height_m,
                minimum_projected_height_m=(
                    config.safety_minimum_base_height_m
                    + config.high_rate_minimum_clearance_m
                ),
                prediction_steps=config.high_rate_prediction_steps,
                previously_active=high_rate_active,
            )
            if high_rate_active:
                compensated = np.zeros(3, dtype=np.float64)
                feedback_active = False
                high_rate_updates += 1
        previous_sample_height = controller_input.base_height_m

    target_xy = config.waypoints[min(waypoint_index, len(config.waypoints) - 1)]
    new_state = NavigationControllerState(
        phase="TERMINAL" if finished else "ACTIVE",
        warmup_sample_index=state.warmup_sample_index,
        active_sample_index=sample_index + 1,
        waypoint_index=waypoint_index,
        desired=desired,
        inverse_target=inverse_target,
        filtered_velocity=filtered_velocity,
        compensated=compensated,
        inverse_objective=inverse_objective,
        stall_ticks=stall_ticks,
        recovery_ticks=recovery_ticks,
        recovery_attempts=recovery_attempts,
        regular_recovery_attempts=regular_attempts,
        emergency_recovery_attempts=emergency_attempts,
        recovery_active=recovery_active,
        emergency_recovery_active=emergency_active,
        feedback_active=feedback_active,
        feedback_updates=feedback_updates,
        feedback_resume_after_s=feedback_resume_after_s,
        height_guard_ticks=height_guard_ticks,
        height_guard_active=height_guard_active,
        height_guard_updates=height_guard_updates,
        high_rate_interlock_active=high_rate_active,
        high_rate_interlock_updates=high_rate_updates,
        previous_planner_height_m=previous_planner_height,
        previous_sample_height_m=previous_sample_height,
        finished=finished,
    )
    candidate = np.zeros(3, dtype=np.float64) if finished else compensated
    return NavigationControllerOutput(
        new_state,
        candidate,
        planner_tick,
        target_xy,
        goal_reached,
        inverse_request,
    )
