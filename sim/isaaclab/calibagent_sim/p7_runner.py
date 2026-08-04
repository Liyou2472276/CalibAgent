"""Vectorized P7 fixed-planner navigation benchmark executed in Isaac Lab."""

from __future__ import annotations

import csv
import gzip
import json
from pathlib import Path
from typing import Any

import gymnasium as gym
import isaaclab.sim as sim_utils
import numpy as np
import torch
from isaaclab.assets import AssetBaseCfg

from calibagent.core.compensation import (
    ConstrainedInverseCompensator,
    bounded_velocity_feedback_target,
)
from calibagent.core.models.bayesian import BayesianBasisModel
from calibagent.core.models.features import BasisTransformer
from calibagent.core.navigation import near_obstacle, planner_command, planner_hash, slew_limit
from calibagent.core.planning.candidates import CandidatePool, CommandSpace
from calibagent.core.planning.d_optimal import DOptimalPlanner
from calibagent.core.planning.ivr import IntegratedVariancePlanner
from calibagent.core.planning.samplers import latin_hypercube, sobol
from calibagent.core.planning.task import TaskDistribution
from calibagent.core.safety import (
    HardSafetyFilter,
    SafetyEnvelope,
    height_rate_guarded_command,
    predictive_height_interlock,
)
from calibagent.interfaces.types import PriorState, RobotState, VelocityCommand
from calibagent.sim import CommandDistortion, make_distortion_parameters
from calibagent_sim.policy import load_actor
from calibagent_sim.runner import (
    ScenarioConfig,
    _configure_environment,
    _execute_batch_trial,
    _robot_state,
    _state_arrays,
    _write_csv,
)

_METHODS = {
    "B0_raw",
    "B1_dense",
    "B2_lhs",
    "B3_sobol",
    "B4_d_opt",
    "B5_active_no_task",
    "B8_full",
}


def _write_csv_gzip(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"refusing to write empty P7 trace: {path}")
    with gzip.open(path, "wt", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _physical_config(payload: dict[str, Any]) -> ScenarioConfig:
    calibration = dict(payload["calibration"])
    safety = dict(payload["safety"])
    physics = dict(payload["physics"])
    return ScenarioConfig(
        scenario_id=str(payload["id"]),
        tier="P7",
        task=str(payload["task"]),
        distortion=str(payload["distortion"]),
        terrain="navigation_map",
        static_friction=float(physics["static_friction"]),
        dynamic_friction=float(physics["dynamic_friction"]),
        payload_add_kg=float(physics["payload_add_kg"]),
        com_offset_x_m=float(physics["com_offset_x_m"]),
        seeds=tuple(int(item) for item in payload["seeds"]),
        calibration_trials=(
            int(calibration["dense_trials"])
            if payload["method"] == "B1_dense"
            else 0
            if payload["method"] == "B0_raw"
            else int(calibration["active_trials"])
        ),
        warmup_s=float(calibration["warmup_s"]),
        ramp_in_s=float(calibration["ramp_in_s"]),
        settle_s=float(calibration["settle_s"]),
        measure_s=float(calibration["measure_s"]),
        ramp_out_s=float(calibration["ramp_out_s"]),
        sample_rate_hz=float(payload["navigation"]["sample_rate_hz"]),
        simulator_seed=int(payload["simulator_seed"]),
        safety_min_base_height_m=float(safety["min_base_height_m"]),
        safety_max_base_height_m=float(safety["max_base_height_m"]),
        safety_max_coupled_load=float(safety["max_coupled_load"]),
        model_prior_scale=float(calibration["model_prior_scale"]),
    )


def _map_environment(payload: dict[str, Any], device: str) -> tuple[Any, ScenarioConfig]:
    config = _physical_config(payload)
    env_cfg = _configure_environment(config, device)
    env_cfg.sim.physx.enable_enhanced_determinism = bool(payload["enhanced_determinism"])
    env_cfg.scene.env_spacing = float(payload["navigation"]["environment_spacing_m"])
    for index, obstacle in enumerate(payload["obstacles"]):
        size = tuple(float(item) for item in obstacle["size"])
        center = tuple(float(item) for item in obstacle["center"])
        asset = AssetBaseCfg(
            prim_path=f"{{ENV_REGEX_NS}}/P7Obstacle{index}",
            spawn=sim_utils.CuboidCfg(
                size=size,
                collision_props=sim_utils.CollisionPropertiesCfg(),
                rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
                physics_material=sim_utils.RigidBodyMaterialCfg(
                    static_friction=0.9,
                    dynamic_friction=0.8,
                ),
                visual_material=sim_utils.PreviewSurfaceCfg(
                    diffuse_color=(0.75, 0.18, 0.12),
                ),
                activate_contact_sensors=True,
            ),
            init_state=AssetBaseCfg.InitialStateCfg(
                pos=(center[0], center[1], size[2] / 2.0),
            ),
        )
        setattr(env_cfg.scene, f"p7_obstacle_{index}", asset)
    return env_cfg, config


def _model_components(
    config: ScenarioConfig,
    payload: dict[str, Any],
) -> tuple[
    list[BayesianBasisModel],
    list[IntegratedVariancePlanner],
    CandidatePool,
    HardSafetyFilter,
    TaskDistribution,
]:
    calibration = dict(payload["calibration"])
    command_space = CommandSpace(
        np.asarray(calibration["command_bounds"], dtype=np.float64),
        max_linear_norm=float(calibration["maximum_linear_norm"]),
    )
    reference = CandidatePool.generate(command_space, count=512, seed=77131)
    transformer = BasisTransformer(str(payload["calibration"]["feature_set"])).fit(
        reference.commands
    )
    basis = transformer.transform(reference.commands)
    prior_targets = float(calibration["model_prior_gain"]) * reference.commands
    command_prior = np.linalg.lstsq(basis, prior_targets, rcond=None)[0].T
    models = [
        BayesianBasisModel(
            transformer,
            prior_scale=config.model_prior_scale,
            noise_variance=[0.0025, 0.0025, 0.0050],
        )
        for _ in config.seeds
    ]
    for model in models:
        model.initialize(PriorState(mean=command_prior))
    envelope = SafetyEnvelope(
        min_base_height=config.safety_min_base_height_m,
        max_base_height=config.safety_max_base_height_m,
        max_coupled_load=config.safety_max_coupled_load,
    )
    linear_load = np.linalg.norm(reference.commands[:, :2], axis=1) / envelope.max_linear_norm
    angular_scale = max(abs(bound) for bound in envelope.command_bounds[2])
    coupled = linear_load + np.abs(reference.commands[:, 2]) / angular_scale
    safe_pool = CandidatePool(
        reference.commands[coupled <= envelope.max_coupled_load],
        command_space,
    )
    task_commands = np.asarray(payload["navigation"]["task_commands"], dtype=np.float64)
    planners = [IntegratedVariancePlanner(safe_pool, duplicate_distance=0.02) for _ in config.seeds]
    return (
        models,
        planners,
        safe_pool,
        HardSafetyFilter(envelope),
        TaskDistribution.uniform(task_commands),
    )


def _run_calibration(
    env: Any,
    actor: torch.nn.Module,
    payload: dict[str, Any],
    config: ScenarioConfig,
    models: list[BayesianBasisModel],
    planners: list[IntegratedVariancePlanner],
    pool: CandidatePool,
    safety_filter: HardSafetyFilter,
    task: TaskDistribution,
) -> tuple[list[dict[str, Any]], int, int, list[bool]]:
    method = str(payload["method"])
    if method == "B0_raw":
        return (
            [
                {
                    "map": payload["id"],
                    "seed": seed,
                    "method": method,
                    "trial": 0,
                    "source": "skipped_raw_control",
                    "cmd_vx": 0.0,
                    "cmd_vy": 0.0,
                    "cmd_wz": 0.0,
                    "measured_vx": 0.0,
                    "measured_vy": 0.0,
                    "measured_wz": 0.0,
                    "valid": True,
                    "safety_events": "",
                }
                for seed in config.seeds
            ],
            0,
            0,
            [],
        )
    calibration = dict(payload["calibration"])
    dense_pool = CandidatePool.generate(
        pool.command_space,
        count=int(calibration["dense_trials"]),
        seed=int(calibration["dense_design_seed"]),
    )
    distortion = CommandDistortion(
        make_distortion_parameters(str(payload["distortion"]), config.seeds),
        seed=config.simulator_seed + 91,
    )
    histories: list[list[np.ndarray]] = [[] for _ in config.seeds]
    rows: list[dict[str, Any]] = []
    safety_events = 0
    serious_events = 0
    valid_flags: list[bool] = []
    neutral = RobotState(
        0.0,
        (0.0, 0.0),
        0.0,
        0.0,
        0.0,
        0.40,
        (0.0, 0.0, 0.0),
    )
    zero_history = [VelocityCommand(0.0, 0.0, 0.0, 0.1)]
    bounds = pool.command_space.bounds
    calibration_seed = np.asarray(
        [
            [bounds[0, 0], 0.0, 0.0],
            [bounds[0, 1], 0.0, 0.0],
            [0.0, bounds[1, 0], 0.0],
            [0.0, bounds[1, 1], 0.0],
            [0.0, 0.0, bounds[2, 0]],
            [0.0, 0.0, bounds[2, 1]],
        ],
        dtype=np.float64,
    )
    no_task = TaskDistribution.uniform(pool.commands)
    d_optimal = [
        DOptimalPlanner(pool, duplicate_distance=0.02)
        for _ in config.seeds
    ]

    def snapped_design(kind: str, seed: int) -> np.ndarray:
        generator = latin_hypercube if kind == "lhs" else sobol
        proposal = generator(
            max(8 * config.calibration_trials, 128),
            pool.command_space.bounds,
            seed,
        )
        normalized_proposal = pool.command_space.normalized(proposal)
        normalized_pool = pool.command_space.normalized(pool.commands)
        selected: list[int] = []
        for target in normalized_proposal:
            distance = np.linalg.norm(normalized_pool - target, axis=1)
            if selected:
                distance[np.asarray(selected, dtype=np.int64)] = np.inf
            index = int(np.argmin(distance))
            if np.isfinite(distance[index]):
                selected.append(index)
            if len(selected) == config.calibration_trials:
                break
        if len(selected) != config.calibration_trials:
            raise RuntimeError(f"insufficient safe {kind} P7 design points")
        return pool.commands[np.asarray(selected, dtype=np.int64)]

    lhs_design = snapped_design("lhs", int(calibration.get("lhs_design_seed", 77151)))
    sobol_design = snapped_design("sobol", int(calibration.get("sobol_design_seed", 77159)))
    for trial in range(config.calibration_trials):
        desired = np.zeros((len(config.seeds), 3), dtype=np.float64)
        sources: list[str] = []
        for env_index in range(len(config.seeds)):
            if method == "B1_dense":
                desired[env_index] = dense_pool.commands[trial]
                sources.append("dense_grid")
            elif method == "B2_lhs":
                desired[env_index] = lhs_design[trial]
                sources.append("lhs_safe_snap")
            elif method == "B3_sobol":
                desired[env_index] = sobol_design[trial]
                sources.append("sobol_safe_snap")
            elif method == "B4_d_opt":
                candidates = d_optimal[env_index].propose(
                    models[env_index],
                    histories[env_index],
                    k=1,
                )
                decision = safety_filter.select_first_safe(
                    candidates,
                    neutral,
                    zero_history,
                )
                if not decision.accepted or decision.command is None:
                    raise RuntimeError(
                        f"no safe P7 D-opt candidate for seed {config.seeds[env_index]}"
                    )
                desired[env_index] = decision.command.as_array()
                sources.append("d_optimal")
            elif trial < len(calibration_seed):
                desired[env_index] = calibration_seed[trial]
                sources.append("seed_design")
            else:
                active_task = no_task if method == "B5_active_no_task" else task
                candidates = planners[env_index].propose(
                    models[env_index],
                    active_task,
                    histories[env_index],
                    k=1,
                )
                decision = safety_filter.select_first_safe(
                    candidates,
                    neutral,
                    zero_history,
                )
                if not decision.accepted or decision.command is None:
                    raise RuntimeError(
                        f"no safe P7 calibration candidate for seed {config.seeds[env_index]}"
                    )
                desired[env_index] = decision.command.as_array()
                sources.append(
                    "active_ivr_no_task"
                    if method == "B5_active_no_task"
                    else "active_ivr_task"
                )
        observations, _ = _execute_batch_trial(
            env,
            actor,
            desired,
            distortion,
            config,
            trial + 1,
            "p7_calibration",
            [],
        )
        for env_index, observation in enumerate(observations):
            valid_flags.append(observation.valid)
            if observation.valid:
                models[env_index].update(observation)
            histories[env_index].append(desired[env_index].copy())
            safety_events += int(bool(observation.safety_events))
            serious_events += int("SIM_TERMINATION" in "|".join(observation.safety_events))
            rows.append(
                {
                    "map": payload["id"],
                    "seed": config.seeds[env_index],
                    "method": method,
                    "trial": trial + 1,
                    "source": sources[env_index],
                    "cmd_vx": desired[env_index, 0],
                    "cmd_vy": desired[env_index, 1],
                    "cmd_wz": desired[env_index, 2],
                    "measured_vx": observation.mean_velocity[0],
                    "measured_vy": observation.mean_velocity[1],
                    "measured_wz": observation.mean_velocity[2],
                    "valid": observation.valid,
                    "safety_events": "|".join(observation.safety_events),
                }
            )
    return rows, safety_events, serious_events, valid_flags


def _run_calibration_validation(
    env: Any,
    actor: torch.nn.Module,
    payload: dict[str, Any],
    config: ScenarioConfig,
    models: list[BayesianBasisModel],
) -> tuple[list[dict[str, Any]], int, int, list[bool]]:
    commands = np.asarray(
        payload["calibration"].get("validation_commands", []),
        dtype=np.float64,
    )
    if not len(commands):
        return [], 0, 0, []
    method = str(payload["method"])
    distortion = CommandDistortion(
        make_distortion_parameters(str(payload["distortion"]), config.seeds),
        seed=config.simulator_seed + 141,
    )
    rows: list[dict[str, Any]] = []
    safety_events = 0
    serious_events = 0
    valid_flags: list[bool] = []
    for trial, command in enumerate(commands, start=1):
        desired = np.tile(command, (len(config.seeds), 1))
        predictions = [model.predict(command).mean for model in models]
        observations, _ = _execute_batch_trial(
            env,
            actor,
            desired,
            distortion,
            config,
            trial,
            "p7_calibration_validation",
            [],
        )
        for env_index, observation in enumerate(observations):
            prediction = predictions[env_index]
            residual = prediction - observation.mean_velocity
            valid_flags.append(observation.valid)
            safety_events += int(bool(observation.safety_events))
            serious_events += int(
                "SIM_TERMINATION" in "|".join(observation.safety_events)
            )
            rows.append(
                {
                    "map": payload["id"],
                    "seed": config.seeds[env_index],
                    "method": method,
                    "validation_trial": trial,
                    "cmd_vx": command[0],
                    "cmd_vy": command[1],
                    "cmd_wz": command[2],
                    "measured_vx": observation.mean_velocity[0],
                    "measured_vy": observation.mean_velocity[1],
                    "measured_wz": observation.mean_velocity[2],
                    "predicted_vx": prediction[0],
                    "predicted_vy": prediction[1],
                    "predicted_wz": prediction[2],
                    "residual_vx": residual[0],
                    "residual_vy": residual[1],
                    "residual_wz": residual[2],
                    "valid": observation.valid,
                    "safety_events": "|".join(observation.safety_events),
                }
            )
    return rows, safety_events, serious_events, valid_flags


def _run_navigation(
    env: Any,
    actor: torch.nn.Module,
    payload: dict[str, Any],
    config: ScenarioConfig,
    models: list[BayesianBasisModel],
    pool: CandidatePool,
    safety_filter: HardSafetyFilter,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], int, list[bool]]:
    method = str(payload["method"])
    navigation = dict(payload["navigation"])
    waypoints = np.asarray(payload["waypoints"], dtype=np.float64)
    obstacles = list(payload["obstacles"])
    sample_rate = int(navigation["sample_rate_hz"])
    planner_rate = int(navigation["planner_rate_hz"])
    decimation = sample_rate // planner_rate
    timeout = float(navigation["timeout_s"])
    max_steps = round(timeout * sample_rate)
    warmup_steps = round(float(navigation["initial_stabilization_s"]) * sample_rate)
    dt = 1.0 / sample_rate
    control_dt = 1.0 / planner_rate
    footprint = float(navigation["collision_footprint_radius_m"])
    waypoint_radius = float(navigation["waypoint_radius_m"])
    goal_radius = float(navigation["goal_radius_m"])
    recovery = dict(navigation["stall_recovery"])
    velocity_feedback = dict(navigation["velocity_feedback"])
    height_rate_guard = dict(navigation["height_rate_guard"])
    high_rate_interlock = dict(height_rate_guard.get("high_rate_interlock", {}))
    high_rate_interlock_enabled = bool(high_rate_interlock.get("enabled", False))
    feedback_alpha = float(velocity_feedback["ema_alpha"])
    feedback_startup_delay_s = float(velocity_feedback["startup_delay_s"])
    feedback_recovery_reengagement_delay_s = float(
        velocity_feedback["recovery_reengagement_delay_s"]
    )
    height_guard_hold_ticks = max(
        1,
        round(float(height_rate_guard["hold_s"]) * planner_rate),
    )
    recovery_detection_ticks = max(1, round(float(recovery["detection_s"]) * planner_rate))
    recovery_zero_ticks = max(1, round(float(recovery["zero_command_s"]) * planner_rate))
    emergency_recovery_zero_ticks = max(
        1, round(float(recovery["emergency_zero_command_s"]) * planner_rate)
    )
    maximum_recovery_attempts = int(recovery["maximum_attempts"])
    maximum_emergency_recovery_attempts = int(recovery["maximum_emergency_attempts"])
    unwrapped = env.unwrapped
    env.reset()
    command_term = unwrapped.command_manager.get_term("base_velocity")
    robot = unwrapped.scene["robot"]
    origins = unwrapped.scene.env_origins
    device = str(unwrapped.device)
    distortion = CommandDistortion(
        make_distortion_parameters(str(payload["distortion"]), config.seeds),
        seed=config.simulator_seed + 191,
    )
    distortion.reset()
    compensators = [
        ConstrainedInverseCompensator(
            pool,
            safety_filter,
            regularization=float(navigation["inverse_regularization"]),
            risk_weight=float(navigation["inverse_risk_weight"]),
            undertracking_confidence_weights=np.asarray(
                navigation["inverse_undertracking_confidence_weights"],
                dtype=np.float64,
            ),
            inactive_axis_command_limits=np.asarray(
                navigation["inactive_axis_command_limits"],
                dtype=np.float64,
            ),
            duration_s=control_dt,
            enforce_axis_signs=True,
        )
        for _ in config.seeds
    ]
    count = len(config.seeds)
    waypoint_index = np.zeros(count, dtype=np.int64)
    success = np.zeros(count, dtype=bool)
    collision = np.zeros(count, dtype=bool)
    finished = np.zeros(count, dtype=bool)
    serious = np.zeros(count, dtype=bool)
    arrival_time = np.full(count, timeout, dtype=np.float64)
    arrival_position = np.full((count, 2), np.nan, dtype=np.float64)
    path_length = np.zeros(count, dtype=np.float64)
    desired = np.zeros((count, 3), dtype=np.float64)
    inverse_target = np.zeros((count, 3), dtype=np.float64)
    filtered_velocity = np.zeros((count, 3), dtype=np.float64)
    compensated = np.zeros((count, 3), dtype=np.float64)
    effective = np.zeros((count, 3), dtype=np.float64)
    inverse_objective = np.full(count, np.nan, dtype=np.float64)
    stall_ticks = np.zeros(count, dtype=np.int64)
    recovery_ticks = np.zeros(count, dtype=np.int64)
    recovery_attempts = np.zeros(count, dtype=np.int64)
    regular_recovery_attempts = np.zeros(count, dtype=np.int64)
    emergency_recovery_attempts = np.zeros(count, dtype=np.int64)
    recovery_active = np.zeros(count, dtype=bool)
    emergency_recovery_active = np.zeros(count, dtype=bool)
    feedback_active = np.zeros(count, dtype=bool)
    feedback_updates = np.zeros(count, dtype=np.int64)
    height_guard_ticks = np.zeros(count, dtype=np.int64)
    height_guard_active = np.zeros(count, dtype=bool)
    height_guard_updates = np.zeros(count, dtype=np.int64)
    high_rate_interlock_active = np.zeros(count, dtype=bool)
    high_rate_interlock_updates = np.zeros(count, dtype=np.int64)
    feedback_resume_after_s = np.full(
        count,
        feedback_startup_delay_s,
        dtype=np.float64,
    )
    trace_rows: list[dict[str, Any]] = []
    valid_flags: list[bool] = []
    arrays = _state_arrays(robot, origins)
    previous_position = arrays[0][:, :2].copy()
    previous_planner_height = arrays[0][:, 2].copy()
    previous_sample_height = arrays[0][:, 2].copy()
    safety_event_count = 0

    with torch.no_grad():
        for _warmup in range(warmup_steps):
            command_term.vel_command_b[:] = 0.0
            observation = unwrapped.observation_manager.compute()["policy"]
            actions = actor(torch.clamp(observation, -100.0, 100.0))
            env.step(torch.clamp(actions, -100.0, 100.0))
        arrays = _state_arrays(robot, origins)
        previous_position = arrays[0][:, :2].copy()
        for step in range(max_steps):
            if step % decimation == 0:
                position, control_velocity, _, _, _, yaw = arrays
                filtered_velocity = (
                    feedback_alpha * control_velocity + (1.0 - feedback_alpha) * filtered_velocity
                )
                for env_index in range(count):
                    if finished[env_index]:
                        desired[env_index] = 0.0
                        inverse_target[env_index] = 0.0
                        compensated[env_index] = 0.0
                        feedback_active[env_index] = False
                        height_guard_active[env_index] = False
                        height_guard_ticks[env_index] = 0
                        continue
                    while waypoint_index[env_index] < len(waypoints) - 1:
                        distance = np.linalg.norm(
                            waypoints[waypoint_index[env_index]] - position[env_index, :2]
                        )
                        if distance > waypoint_radius:
                            break
                        waypoint_index[env_index] += 1
                    goal_distance = np.linalg.norm(waypoints[-1] - position[env_index, :2])
                    if (
                        waypoint_index[env_index] == len(waypoints) - 1
                        and goal_distance <= goal_radius
                    ):
                        success[env_index] = True
                        finished[env_index] = True
                        arrival_time[env_index] = step * dt
                        arrival_position[env_index] = position[env_index, :2]
                        desired[env_index] = 0.0
                        inverse_target[env_index] = 0.0
                        compensated[env_index] = 0.0
                        feedback_active[env_index] = False
                        height_guard_active[env_index] = False
                        height_guard_ticks[env_index] = 0
                        continue
                    target = waypoints[waypoint_index[env_index]]
                    desired[env_index] = planner_command(
                        position[env_index, :2],
                        float(yaw[env_index]),
                        target,
                        navigation,
                    )
                    actual_speed = float(np.linalg.norm(control_velocity[env_index, :2]))
                    stalled = bool(
                        np.linalg.norm(desired[env_index, :2])
                        >= float(recovery["minimum_desired_speed_mps"])
                        and actual_speed <= float(recovery["maximum_actual_speed_mps"])
                        and position[env_index, 2] <= float(recovery["maximum_base_height_m"])
                    )
                    stall_ticks[env_index] = stall_ticks[env_index] + 1 if stalled else 0
                    emergency_trigger = bool(
                        position[env_index, 2] <= float(recovery["emergency_base_height_m"])
                    )
                    regular_trigger = stall_ticks[env_index] >= recovery_detection_ticks
                    use_emergency_recovery = bool(
                        emergency_trigger
                        and emergency_recovery_attempts[env_index]
                        < maximum_emergency_recovery_attempts
                    )
                    use_regular_recovery = bool(
                        not use_emergency_recovery
                        and regular_trigger
                        and regular_recovery_attempts[env_index] < maximum_recovery_attempts
                    )
                    if recovery_ticks[env_index] == 0 and (
                        use_emergency_recovery or use_regular_recovery
                    ):
                        recovery_ticks[env_index] = (
                            emergency_recovery_zero_ticks
                            if use_emergency_recovery
                            else recovery_zero_ticks
                        )
                        recovery_attempts[env_index] += 1
                        regular_recovery_attempts[env_index] += int(use_regular_recovery)
                        emergency_recovery_active[env_index] = use_emergency_recovery
                        emergency_recovery_attempts[env_index] += int(use_emergency_recovery)
                        stall_ticks[env_index] = 0
                    recovery_active[env_index] = recovery_ticks[env_index] > 0
                    if recovery_active[env_index]:
                        proposed = np.zeros(3, dtype=np.float64)
                        inverse_target[env_index] = desired[env_index]
                        feedback_active[env_index] = False
                        inverse_objective[env_index] = np.nan
                        recovery_ticks[env_index] -= 1
                        if recovery_ticks[env_index] == 0:
                            emergency_recovery_active[env_index] = False
                            feedback_resume_after_s[env_index] = max(
                                feedback_resume_after_s[env_index],
                                step * dt + feedback_recovery_reengagement_delay_s,
                            )
                    elif method == "B0_raw":
                        proposed = desired[env_index]
                        inverse_target[env_index] = desired[env_index]
                        feedback_active[env_index] = False
                        inverse_objective[env_index] = np.nan
                    elif step * dt < feedback_resume_after_s[env_index]:
                        # Let the locomotion policy establish its gait before
                        # closing the outer velocity loop at startup or after
                        # a zero-command recovery.  The filtered velocity is
                        # near zero in both cases, so immediate feedback would
                        # otherwise request the maximum correction during the
                        # least stable transient.
                        inverse_target[env_index] = desired[env_index]
                        feedback_active[env_index] = False
                        solution = compensators[env_index].solve(
                            inverse_target[env_index],
                            models[env_index],
                            _robot_state(env_index, step * dt, arrays),
                            compensated[env_index],
                        )
                        proposed = solution.command
                        inverse_objective[env_index] = solution.objective
                    else:
                        inverse_target[env_index] = bounded_velocity_feedback_target(
                            desired[env_index],
                            filtered_velocity[env_index],
                            gain=float(velocity_feedback["gain"]),
                            maximum_correction=np.asarray(
                                velocity_feedback["maximum_correction"],
                                dtype=np.float64,
                            ),
                            activation_threshold=float(velocity_feedback["activation_threshold"]),
                        )
                        feedback_active[env_index] = bool(
                            np.linalg.norm(inverse_target[env_index] - desired[env_index]) > 1e-9
                        )
                        feedback_updates[env_index] += int(feedback_active[env_index])
                        solution = compensators[env_index].solve(
                            inverse_target[env_index],
                            models[env_index],
                            _robot_state(env_index, step * dt, arrays),
                            compensated[env_index],
                        )
                        proposed = solution.command
                        inverse_objective[env_index] = solution.objective
                    if recovery_active[env_index]:
                        compensated[env_index] = np.zeros(3, dtype=np.float64)
                        height_guard_active[env_index] = False
                        height_guard_ticks[env_index] = 0
                    else:
                        _, guard_now = height_rate_guarded_command(
                            proposed,
                            base_height_m=float(position[env_index, 2]),
                            previous_base_height_m=float(previous_planner_height[env_index]),
                            activation_height_m=float(height_rate_guard["activation_height_m"]),
                            minimum_drop_m=float(
                                height_rate_guard["minimum_drop_per_planner_tick_m"]
                            ),
                            maximum_linear_norm=float(
                                height_rate_guard["maximum_linear_command_norm"]
                            ),
                            force_active=bool(height_guard_ticks[env_index] > 0),
                        )
                        slewed_proposed = slew_limit(
                            proposed,
                            compensated[env_index],
                            navigation,
                            control_dt,
                        )
                        compensated[env_index], _ = height_rate_guarded_command(
                            slewed_proposed,
                            base_height_m=float(position[env_index, 2]),
                            previous_base_height_m=float(previous_planner_height[env_index]),
                            activation_height_m=float(height_rate_guard["activation_height_m"]),
                            minimum_drop_m=float(
                                height_rate_guard["minimum_drop_per_planner_tick_m"]
                            ),
                            maximum_linear_norm=float(
                                height_rate_guard["maximum_linear_command_norm"]
                            ),
                            force_active=guard_now,
                        )
                        if guard_now:
                            if height_guard_ticks[env_index] == 0:
                                height_guard_ticks[env_index] = height_guard_hold_ticks
                            height_guard_active[env_index] = True
                            height_guard_updates[env_index] += 1
                            height_guard_ticks[env_index] -= 1
                        else:
                            height_guard_active[env_index] = False
                previous_planner_height = position[:, 2].copy()
            if high_rate_interlock_enabled:
                current_height = arrays[0][:, 2]
                for env_index in range(count):
                    if finished[env_index]:
                        high_rate_interlock_active[env_index] = False
                        continue
                    active, _ = predictive_height_interlock(
                        base_height_m=float(current_height[env_index]),
                        previous_base_height_m=float(previous_sample_height[env_index]),
                        activation_height_m=float(
                            high_rate_interlock["activation_height_m"]
                        ),
                        release_height_m=float(high_rate_interlock["release_height_m"]),
                        minimum_projected_height_m=(
                            float(config.safety_min_base_height_m)
                            + float(high_rate_interlock["minimum_clearance_m"])
                        ),
                        prediction_steps=int(high_rate_interlock["prediction_steps"]),
                        previously_active=bool(high_rate_interlock_active[env_index]),
                    )
                    high_rate_interlock_active[env_index] = active
                    if active:
                        compensated[env_index] = 0.0
                        feedback_active[env_index] = False
                        high_rate_interlock_updates[env_index] += 1
                previous_sample_height = current_height.copy()
            effective = distortion.step(compensated, dt)
            effective[finished] = 0.0
            command_term.vel_command_b[:] = torch.as_tensor(
                effective,
                dtype=torch.float32,
                device=device,
            )
            observation = unwrapped.observation_manager.compute()["policy"]
            actions = actor(torch.clamp(observation, -100.0, 100.0))
            _, _, terminated, truncated, _ = env.step(torch.clamp(actions, -100.0, 100.0))
            arrays = _state_arrays(robot, origins)
            position, velocity, angular, roll, pitch, yaw = arrays
            done = (terminated | truncated).detach().cpu().numpy()
            path_length += np.linalg.norm(position[:, :2] - previous_position, axis=1) * (~finished)
            previous_position = position[:, :2].copy()
            for env_index in range(count):
                was_active = not finished[env_index]
                if was_active:
                    state = _robot_state(env_index, step * dt, arrays)
                    safety_decision = safety_filter.monitor(state)
                    valid_flags.append(safety_decision.accepted)
                    hit = near_obstacle(
                        position[env_index, :2],
                        obstacles,
                        footprint,
                    )
                    if hit:
                        collision[env_index] = True
                        finished[env_index] = True
                    elif bool(done[env_index]):
                        serious[env_index] = True
                        finished[env_index] = True
                        safety_event_count += 1
                    elif not safety_decision.accepted:
                        # Match the P4/P6 severity contract: a hard-envelope
                        # trigger that zeros the next command is a timely abort,
                        # while simulator termination/fall is a serious event.
                        finished[env_index] = True
                        safety_event_count += 1
                trace_rows.append(
                    {
                        "map": payload["id"],
                        "seed": config.seeds[env_index],
                        "method": method,
                        "sample": step,
                        "timestamp_s": step * dt,
                        "waypoint_index": int(waypoint_index[env_index]),
                        "target_x": waypoints[waypoint_index[env_index], 0],
                        "target_y": waypoints[waypoint_index[env_index], 1],
                        "desired_vx": desired[env_index, 0],
                        "desired_vy": desired[env_index, 1],
                        "desired_wz": desired[env_index, 2],
                        "inverse_target_vx": inverse_target[env_index, 0],
                        "inverse_target_vy": inverse_target[env_index, 1],
                        "inverse_target_wz": inverse_target[env_index, 2],
                        "velocity_feedback_active": bool(feedback_active[env_index]),
                        "height_rate_guard_active": bool(height_guard_active[env_index]),
                        "high_rate_height_interlock_active": bool(
                            high_rate_interlock_active[env_index]
                        ),
                        "compensated_vx": compensated[env_index, 0],
                        "compensated_vy": compensated[env_index, 1],
                        "compensated_wz": compensated[env_index, 2],
                        "effective_vx": effective[env_index, 0],
                        "effective_vy": effective[env_index, 1],
                        "effective_wz": effective[env_index, 2],
                        "inverse_objective": inverse_objective[env_index],
                        "stall_recovery_active": bool(recovery_active[env_index]),
                        "stall_recovery_attempts": int(recovery_attempts[env_index]),
                        "regular_recovery_attempts": int(regular_recovery_attempts[env_index]),
                        "emergency_recovery_active": bool(emergency_recovery_active[env_index]),
                        "emergency_recovery_attempts": int(emergency_recovery_attempts[env_index]),
                        "pose_x": position[env_index, 0],
                        "pose_y": position[env_index, 1],
                        "pose_yaw": yaw[env_index],
                        "base_height": position[env_index, 2],
                        "roll": roll[env_index],
                        "pitch": pitch[env_index],
                        "velocity_vx": velocity[env_index, 0],
                        "velocity_vy": velocity[env_index, 1],
                        "velocity_wz": angular[env_index, 2],
                        "success": bool(success[env_index]),
                        "collision": bool(collision[env_index]),
                        "serious_safety_event": bool(serious[env_index]),
                        "finished": bool(finished[env_index]),
                    }
                )
            if bool(np.all(finished)):
                break
    episode_rows = [
        {
            "map": payload["id"],
            "seed": seed,
            "method": method,
            "success": bool(success[index]),
            "collision": bool(collision[index]),
            "arrival_time_s": (float(arrival_time[index]) if success[index] else float("nan")),
            "completion_time_s": float(arrival_time[index]),
            "path_length_m": float(path_length[index]),
            "arrival_x": float(arrival_position[index, 0]),
            "arrival_y": float(arrival_position[index, 1]),
            "goal_distance_at_arrival_m": float(
                np.linalg.norm(waypoints[-1] - arrival_position[index])
            ),
            "final_x": float(arrays[0][index, 0]),
            "final_y": float(arrays[0][index, 1]),
            "goal_distance_m": float(np.linalg.norm(waypoints[-1] - arrays[0][index, :2])),
            "stall_recovery_attempts": int(recovery_attempts[index]),
            "regular_recovery_attempts": int(regular_recovery_attempts[index]),
            "emergency_recovery_attempts": int(emergency_recovery_attempts[index]),
            "velocity_feedback_updates": int(feedback_updates[index]),
            "height_rate_guard_updates": int(height_guard_updates[index]),
            "high_rate_height_interlock_updates": int(
                high_rate_interlock_updates[index]
            ),
            "serious_safety_event": bool(serious[index]),
        }
        for index, seed in enumerate(config.seeds)
    ]
    return episode_rows, trace_rows, safety_event_count, valid_flags


def run_p7_navigation(
    payload: dict[str, Any],
    checkpoint: Path,
    output: Path,
    device: str,
) -> dict[str, Any]:
    output.mkdir(parents=True, exist_ok=True)
    method = str(payload["method"])
    if method not in _METHODS:
        raise ValueError(f"unsupported P7 method: {method}")
    env_cfg, config = _map_environment(payload, device)
    env = gym.make(config.task, cfg=env_cfg)
    actor = load_actor(checkpoint, str(env.unwrapped.device))
    models, planners, pool, safety_filter, task = _model_components(config, payload)
    try:
        (
            calibration_rows,
            calibration_safety_events,
            calibration_serious_events,
            calibration_valid,
        ) = _run_calibration(
            env,
            actor,
            payload,
            config,
            models,
            planners,
            pool,
            safety_filter,
            task,
        )
        (
            calibration_validation_rows,
            validation_safety_events,
            validation_serious_events,
            validation_valid,
        ) = _run_calibration_validation(
            env,
            actor,
            payload,
            config,
            models,
        )
        episode_rows, trace_rows, nav_safety_events, nav_valid = _run_navigation(
            env,
            actor,
            payload,
            config,
            models,
            pool,
            safety_filter,
        )
    finally:
        env.close()
    serious_events = calibration_serious_events + validation_serious_events + sum(
        int(row["serious_safety_event"]) for row in episode_rows
    )
    safety_events = (
        calibration_safety_events
        + validation_safety_events
        + nav_safety_events
    )
    valid = calibration_valid + validation_valid + nav_valid
    success = np.asarray([bool(row["success"]) for row in episode_rows])
    collision = np.asarray([bool(row["collision"]) for row in episode_rows])
    completion = np.asarray(
        [float(row["completion_time_s"]) for row in episode_rows],
        dtype=np.float64,
    )
    validation_residuals = np.asarray(
        [
            [
                float(row["residual_vx"]),
                float(row["residual_vy"]),
                float(row["residual_wz"]),
            ]
            for row in calibration_validation_rows
            if bool(row["valid"])
        ],
        dtype=np.float64,
    )
    planner_config_hash = planner_hash(payload)
    summary = {
        "schema_version": "1.0",
        "map": payload["id"],
        "method": method,
        "num_seeds": len(config.seeds),
        "calibration_trials": config.calibration_trials,
        "planner_config_sha256": planner_config_hash,
        "success_rate": float(np.mean(success)),
        "collision_rate": float(np.mean(collision)),
        "mean_completion_time_s": float(np.mean(completion)),
        "median_completion_time_s": float(np.median(completion)),
        "calibration_validation_rmse": (
            float(np.sqrt(np.mean(validation_residuals**2)))
            if len(validation_residuals)
            else None
        ),
        "calibration_validation_observations": len(validation_residuals),
        "stall_recovery_attempts": int(
            sum(int(row["stall_recovery_attempts"]) for row in episode_rows)
        ),
        "regular_recovery_attempts": int(
            sum(int(row["regular_recovery_attempts"]) for row in episode_rows)
        ),
        "emergency_recovery_attempts": int(
            sum(int(row["emergency_recovery_attempts"]) for row in episode_rows)
        ),
        "velocity_feedback_updates": int(
            sum(int(row["velocity_feedback_updates"]) for row in episode_rows)
        ),
        "height_rate_guard_updates": int(
            sum(int(row["height_rate_guard_updates"]) for row in episode_rows)
        ),
        "high_rate_height_interlock_updates": int(
            sum(
                int(row["high_rate_height_interlock_updates"])
                for row in episode_rows
            )
        ),
        "valid_observation_ratio": float(np.mean(valid)) if valid else 1.0,
        "safety_events": int(safety_events),
        "maximum_abort_latency_s": (
            1.0 / float(payload["navigation"]["sample_rate_hz"]) if safety_events else 0.0
        ),
        "serious_safety_events": int(serious_events),
        "finite": bool(np.all(np.isfinite(completion))),
    }
    _write_csv(output / "calibration_metrics.csv", calibration_rows)
    if calibration_validation_rows:
        _write_csv(
            output / "calibration_validation.csv",
            calibration_validation_rows,
        )
    _write_csv(output / "episode_metrics.csv", episode_rows)
    _write_csv_gzip(output / "nav_trace.csv.gz", trace_rows)
    np.savez_compressed(
        output / "posterior_state.npz",
        seeds=np.asarray(config.seeds, dtype=np.int64),
        means=np.stack([model.posterior_means for model in models]),
        covariances=np.stack([model.posterior_covariances for model in models]),
        posterior_versions=np.asarray(
            [model.posterior_version for model in models],
            dtype=np.int64,
        ),
        noise_variances=np.stack([model.noise_variance for model in models]),
        feature_names=np.asarray(models[0].transformer.feature_names),
    )
    (output / "distortion_parameters.json").write_text(
        json.dumps(
            make_distortion_parameters(
                str(payload["distortion"]),
                config.seeds,
            ).to_dict(),
            indent=2,
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    (output / "map_geometry.json").write_text(
        json.dumps(
            {
                "map": payload["id"],
                "waypoints": payload["waypoints"],
                "obstacles": payload["obstacles"],
                "collision_footprint_radius_m": payload["navigation"][
                    "collision_footprint_radius_m"
                ],
                "planner_config_sha256": planner_hash,
            },
            indent=2,
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    (output / "scenario_config.json").write_text(
        json.dumps(payload, indent=2, sort_keys=True),
        encoding="utf-8",
    )
    (output / "summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True),
        encoding="utf-8",
    )
    return summary
