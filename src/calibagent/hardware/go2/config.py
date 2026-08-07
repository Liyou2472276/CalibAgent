"""Strict, hash-bound P8 configuration and frozen-input loaders."""

from __future__ import annotations

import base64
import csv
import hashlib
import math
import os
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath
from typing import Any, ClassVar, Literal, TypeAlias, cast

import yaml

from calibagent.hardware.go2.canonical import canonical_json
from calibagent.hardware.go2.frames import ReferenceExtrinsic
from calibagent.hardware.go2.robot_dependencies import validate_robot_dependencies

SHA256_PATTERN = re.compile(r"^[0-9a-f]{64}$")
SOURCE_COMMIT_PATTERN = re.compile(r"^[0-9a-f]{40}$")
CONTAINER_DIGEST_PATTERN = re.compile(r"^sha256:[0-9a-f]{64}$")
PLACEHOLDERS = frozenset({"UNSET", "PENDING", "REQUIRED_BEFORE_ARM"})

NAV_METHODS = (
    "B0_raw",
    "B1_dense",
    "B2_lhs",
    "B3_sobol",
    "B4_d_opt",
    "B5_active_no_task",
    "B6_random",
    "B8_full",
)
SHIFT_METHODS = ("frozen", "passive", "full")
SHIFT_IDS = (
    "R1_command_gain_coupling",
    "R2_payload_com",
    "R3_surface_friction",
    "R4_mixed_context",
)
MAP_IDS = ("real_offset_slalom", "real_weighted_arc")

NAV_COMMAND_FILES = (
    "candidate_pool.csv",
    "feature_reference_pool.csv",
    "dense_design.csv",
    "lhs_design.csv",
    "sobol_design.csv",
    "random_design.csv",
    "active_seed.csv",
    "validation_commands.csv",
    "task_distribution.csv",
)
SHIFT_COMMAND_FILES = (
    "candidate_pool.csv",
    "feature_reference_pool.csv",
    "pre_calibration_seed.csv",
    "pre_monitor.csv",
    "post_monitor.csv",
    "validation_commands.csv",
    "passive_recovery.csv",
    "task_nominal.csv",
    "r4_task_pre.csv",
    "r4_task_post.csv",
    "restore_sentinel.csv",
    "nominal_restore_thresholds.yaml",
)

TOPIC_LOGICAL_NAMES = (
    "planner_desired_command",
    "planner_candidates",
    "safety_decision",
    "inverse_compensated_command",
    "model_input_command",
    "post_transform_command",
    "transmitted_command",
    "command_ack",
    "independent_reference_pose",
    "onboard_odometry_state",
    "imu_attitude_yaw_rate",
    "base_height",
    "joint_motor_state",
    "foot_contact",
    "battery_bms",
    "localization_health",
    "model_prediction",
    "posterior_snapshot",
    "shift_detector",
    "experiment_marker",
    "navigation_marker",
    "changeover_marker",
    "collision_safety_event",
    "state_machine_transition",
    "network_clock_diagnostics",
    "reference_state",
    "robot_health",
    "recorder_status",
    "runner_heartbeat",
    "command_packet",
    "command_telemetry",
    "vendor_motion_command",
)

NAV_TOP_LEVEL_KEYS = frozenset(
    {
        "schema_version",
        "dataset_role",
        "run_id",
        "protocol_version",
        "release_root",
        "source_commit",
        "container_digest",
        "topic_map",
        "safety_config",
        "reference_extrinsic",
        "human_trust_registry",
        "safety_review_criteria",
        "schedule",
        "maps",
        "methods",
        "blocks",
        "trial_profile",
        "calibration_start_gate",
        "command_space",
        "command_tables",
        "model",
        "method_design",
        "planner",
        "inverse_compensator",
        "velocity_feedback",
        "navigation",
        "quality",
        "recording",
        "resume",
        "analysis_plan_template",
    }
)
SHIFT_TOP_LEVEL_KEYS = frozenset(
    {
        "schema_version",
        "dataset_role",
        "run_id",
        "protocol_version",
        "release_root",
        "source_commit",
        "container_digest",
        "topic_map",
        "safety_config",
        "reference_extrinsic",
        "human_trust_registry",
        "safety_review_criteria",
        "schedule",
        "methods",
        "shifts",
        "blocks_per_shift",
        "trial_profile",
        "calibration_start_gate",
        "command_space",
        "command_tables",
        "model",
        "planner",
        "detector",
        "adaptation",
        "shift_actuators",
        "nominal_restore",
        "quality",
        "recording",
        "resume",
        "analysis_plan_template",
    }
)

JSONData: TypeAlias = dict[str, Any]


class ConfigError(ValueError):
    """A strict configuration, path, schema, or hash contract failed."""

    def __init__(self, location: str, message: str) -> None:
        self.location = location
        super().__init__(f"{location}: {message}")


class _UniqueKeySafeLoader(yaml.SafeLoader):
    """Safe YAML loader that rejects duplicate mapping keys."""


def _construct_unique_mapping(
    loader: _UniqueKeySafeLoader, node: yaml.MappingNode, deep: bool = False
) -> dict[Any, Any]:
    result: dict[Any, Any] = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        try:
            duplicate = key in result
        except TypeError as error:
            raise yaml.constructor.ConstructorError(
                "while constructing a mapping",
                node.start_mark,
                "mapping keys must be hashable scalars",
                key_node.start_mark,
            ) from error
        if duplicate:
            raise yaml.constructor.ConstructorError(
                "while constructing a mapping",
                node.start_mark,
                f"duplicate key {key!r}",
                key_node.start_mark,
            )
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


_UniqueKeySafeLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_unique_mapping
)


@dataclass(frozen=True)
class FrozenRef:
    path: str
    file_sha256: str


@dataclass(frozen=True)
class CommandRow:
    command_id: str
    command: tuple[float, float, float]


@dataclass(frozen=True)
class TaskRow:
    task_id: str
    command: tuple[float, float, float]
    weight: float


@dataclass(frozen=True)
class P8ExperimentConfig:
    protocol: Literal["NAV", "SHIFT"]
    template: bool
    dataset_role: Literal["DEV", "CONFIRM"]
    run_id: str
    protocol_version: str
    source_path: Path
    raw_sha256: str
    refs: Mapping[str, FrozenRef]
    data: Mapping[str, Any]


@dataclass(frozen=True)
class TopicChannel:
    logical_name: str
    topic: str | None
    message_type: str | None
    field_map: Mapping[str, str] | None
    units: Mapping[str, str] | None
    frame: str | None
    minimum_rate_hz: float
    maximum_age_ms: float
    required: bool
    expected_publisher_count: int
    ack_semantics: str
    availability: str
    unavailable_reason: str | None

    @property
    def ack_available(self) -> bool:
        return self.ack_semantics in {"controller_applied", "bridge_accepted"}


@dataclass(frozen=True)
class TopicMap:
    robot_id: str
    ros_domain_id: int
    namespace: str
    channels: Mapping[str, TopicChannel]


@dataclass(frozen=True)
class MapGeometry:
    map_id: str
    world_frame: str
    start_pose: tuple[float, float, float]
    intermediate_waypoints: tuple[tuple[float, float], ...]
    goal: tuple[float, float]
    waypoint_radius_m: float
    goal_radius_m: float
    timeout_s: float
    raw_sha256: str

    @property
    def route_targets(self) -> tuple[tuple[float, float], ...]:
        return (*self.intermediate_waypoints, self.goal)


@dataclass(frozen=True)
class SafetyConfig:
    robot_id: str
    control_mode: str
    gait_id: str
    command_lower: tuple[float, float, float]
    command_upper: tuple[float, float, float]
    maximum_linear_norm: float
    maximum_coupled_load: float
    trial_equivalent_motion_s: float
    nav_predictive_horizon_s: float
    world_frame: str
    footprint_radius_m: float
    online_margin_m: float
    contact_required: bool
    contact_force_threshold_n: float
    terminal_priority: tuple[str, ...]
    minimum_free_bytes: int
    data: Mapping[str, Any]


@dataclass(frozen=True)
class TrustPerson:
    person_id: str
    key_id: str
    public_key: bytes
    roles: tuple[str, ...]
    valid_from_utc: datetime
    valid_until_utc: datetime
    revoked: bool


@dataclass(frozen=True)
class HumanTrustRegistry:
    registry_id: str
    robot_id: str
    valid_from_utc: datetime
    valid_until_utc: datetime
    people: tuple[TrustPerson, ...]


def raw_file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _utc(value: Any, location: str) -> datetime:
    text = _string(value, location)
    if not re.fullmatch(r"\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}Z", text):
        raise ConfigError(location, "must use canonical second-resolution UTC")
    try:
        return datetime.strptime(text, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=timezone.utc)
    except ValueError as error:
        raise ConfigError(location, "is not a valid UTC timestamp") from error


def _mapping(value: Any, location: str) -> JSONData:
    if not isinstance(value, dict) or not all(isinstance(key, str) for key in value):
        raise ConfigError(location, "must be a string-keyed mapping")
    return cast(JSONData, value)


def _sequence(value: Any, location: str) -> list[Any]:
    if not isinstance(value, list):
        raise ConfigError(location, "must be an array")
    return value


def _exact_keys(
    value: Mapping[str, Any], expected: set[str] | frozenset[str], location: str
) -> None:
    actual = set(value)
    missing = sorted(expected - actual)
    unknown = sorted(actual - expected)
    if missing or unknown:
        raise ConfigError(location, f"missing keys={missing}; unknown keys={unknown}")


def _string(value: Any, location: str, *, allow_empty: bool = False) -> str:
    if not isinstance(value, str) or (not allow_empty and not value):
        raise ConfigError(location, "must be a non-empty string")
    return value


def _finite(
    value: Any, location: str, *, positive: bool = False, nonnegative: bool = False
) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(location, "must be a finite number")
    result = float(value)
    if not math.isfinite(result) or (result == 0.0 and math.copysign(1.0, result) < 0.0):
        raise ConfigError(location, "must be finite and not negative zero")
    if positive and result <= 0.0:
        raise ConfigError(location, "must be positive")
    if nonnegative and result < 0.0:
        raise ConfigError(location, "must be nonnegative")
    return result


def _csv_finite(
    value: str, location: str, *, positive: bool = False, nonnegative: bool = False
) -> float:
    try:
        parsed = float(value)
    except ValueError as error:
        raise ConfigError(location, "must be a decimal finite number") from error
    return _finite(parsed, location, positive=positive, nonnegative=nonnegative)


def _positive_integer(value: Any, location: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ConfigError(location, "must be a positive integer")
    return int(value)


def _fixed_vector(
    value: Any, length: int, location: str, *, positive: bool = False
) -> tuple[float, ...]:
    items = _sequence(value, location)
    if len(items) != length:
        raise ConfigError(location, f"must contain exactly {length} values")
    return tuple(
        _finite(item, f"{location}[{index}]", positive=positive) for index, item in enumerate(items)
    )


def _validate_finite_tree(value: Any, location: str = "$") -> None:
    if isinstance(value, Mapping):
        for key, item in value.items():
            _validate_finite_tree(item, f"{location}.{key}")
    elif isinstance(value, list):
        for index, item in enumerate(value):
            _validate_finite_tree(item, f"{location}[{index}]")
    elif isinstance(value, float):
        _finite(value, location)


def _find_placeholder(value: Any, location: str = "$") -> str | None:
    if isinstance(value, str) and value in PLACEHOLDERS:
        return location
    if isinstance(value, Mapping):
        for key, item in value.items():
            result = _find_placeholder(item, f"{location}.{key}")
            if result:
                return result
    if isinstance(value, list):
        for index, item in enumerate(value):
            result = _find_placeholder(item, f"{location}[{index}]")
            if result:
                return result
    return None


def _validate_hash_fields(value: Any, location: str = "$") -> None:
    if isinstance(value, Mapping):
        for key, item in value.items():
            child = f"{location}.{key}"
            if key.endswith("sha256") and (
                not isinstance(item, str) or not SHA256_PATTERN.fullmatch(item)
            ):
                raise ConfigError(child, "must be a full lower-case SHA-256")
            _validate_hash_fields(item, child)
    elif isinstance(value, list):
        for index, item in enumerate(value):
            _validate_hash_fields(item, f"{location}[{index}]")


def load_yaml_mapping(path: Path) -> JSONData:
    if not path.is_file() or path.is_symlink():
        raise ConfigError(str(path), "must be a regular non-symlink file")
    try:
        text = path.read_text(encoding="utf-8")
        if any(
            isinstance(token, (yaml.tokens.AnchorToken, yaml.tokens.AliasToken))
            for token in yaml.scan(text)
        ):
            raise ConfigError(str(path), "YAML anchors and aliases are forbidden")
        value = yaml.load(text, Loader=_UniqueKeySafeLoader)
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise ConfigError(str(path), f"cannot read safe YAML: {error}") from error
    result = _mapping(value, str(path))
    _validate_finite_tree(result)
    return result


def validated_relative_path(value: str, location: str = "path") -> PurePosixPath:
    if not value or value.startswith("/") or "\\" in value or "\x00" in value:
        raise ConfigError(location, "must be a non-empty release-relative POSIX path")
    path = PurePosixPath(value)
    if any(part in {"", ".", ".."} for part in path.parts) or str(path) != value:
        raise ConfigError(location, "contains a forbidden or non-canonical path component")
    return path


class ValidatedReleaseRoot:
    """Allowlisted root that never resolves config-relative paths or symlinks."""

    def __init__(self, root: Path, allowed_hashes: Mapping[str, str]) -> None:
        resolved = root.resolve(strict=True)
        if not resolved.is_dir() or root.is_symlink():
            raise ConfigError(str(root), "release root must be a real directory")
        self.root = resolved
        self._allowed_hashes = dict(allowed_hashes)
        for path, digest in self._allowed_hashes.items():
            validated_relative_path(path, f"allowlist[{path!r}]")
            if not SHA256_PATTERN.fullmatch(digest):
                raise ConfigError(f"allowlist[{path!r}]", "invalid SHA-256")

    def resolve(self, reference: FrozenRef) -> Path:
        relative = validated_relative_path(reference.path)
        expected = self._allowed_hashes.get(reference.path)
        if expected is None or expected != reference.file_sha256:
            raise ConfigError(reference.path, "reference is absent from or differs from allowlist")
        candidate = self.root.joinpath(*relative.parts)
        current = self.root
        for part in relative.parts:
            current = current / part
            if current.is_symlink():
                raise ConfigError(reference.path, "symlinks are forbidden")
        if not candidate.is_file():
            raise ConfigError(reference.path, "referenced regular file does not exist")
        if raw_file_sha256(candidate) != expected:
            raise ConfigError(reference.path, "raw file SHA-256 mismatch")
        return candidate


class RepositorySourceMap:
    """Exact source-only mapping for tracked template validation."""

    EXACT: ClassVar[Mapping[str, str]] = {
        "protocol/p8_go2_real_deployment_data_handoff_zh.md": "docs/p8_go2_real_deployment_data_handoff_zh.md",
        "protocol/p8_go2_implementation_guide_zh.md": "docs/p8_go2_implementation_guide_zh.md",
        "protocol/p8_safety_review_criteria.yaml": "configs/experiments/p8_safety_review_criteria.yaml",
        "protocol/analysis_plan_template.yaml": "configs/experiments/p8_analysis_plan_template.yaml",
        "configs/p8_real_safety.yaml": "configs/hardware/go2/p8_real_safety.yaml",
        "configs/topic_map.yaml": "configs/hardware/go2/topic_map.yaml",
        "configs/reference_to_base_extrinsic.yaml": "configs/hardware/go2/reference_to_base_extrinsic.yaml",
        "configs/human_trust_registry.yaml": "configs/hardware/go2/human_trust_registry.yaml",
    }

    def __init__(self, repository_root: Path) -> None:
        self.root = repository_root.resolve(strict=True)

    def resolve(self, reference: FrozenRef) -> Path:
        relative = validated_relative_path(reference.path)
        mapped = self.EXACT.get(reference.path)
        if mapped is None:
            if relative.parts[:1] == ("maps",):
                mapped = str(PurePosixPath("configs") / relative)
            elif len(relative.parts) == 3 and relative.parts[:2] in {
                ("commands", "nav"),
                ("commands", "shift"),
            }:
                allowed = NAV_COMMAND_FILES if relative.parts[1] == "nav" else SHIFT_COMMAND_FILES
                if relative.name not in allowed:
                    raise ConfigError(reference.path, "command basename is not allowlisted")
                mapped = str(PurePosixPath("configs") / relative)
            elif relative.parts[:1] == ("schemas",):
                mapped = str(PurePosixPath("schemas/p8") / PurePosixPath(*relative.parts[1:]))
            else:
                raise ConfigError(reference.path, "no exact repository source mapping")
        source_relative = validated_relative_path(mapped, f"source-map[{reference.path!r}]")
        candidate = self.root.joinpath(*source_relative.parts)
        current = self.root
        for part in source_relative.parts:
            current = current / part
            if current.is_symlink():
                raise ConfigError(reference.path, "source mapping traverses a symlink")
        if not candidate.is_file():
            raise ConfigError(reference.path, f"tracked source is missing: {source_relative}")
        if raw_file_sha256(candidate) != reference.file_sha256:
            raise ConfigError(reference.path, "tracked source SHA-256 mismatch")
        return candidate


def _frozen_ref(value: Any, location: str, *, expected_path: str | None = None) -> FrozenRef:
    item = _mapping(value, location)
    _exact_keys(item, {"path", "file_sha256"}, location)
    path = _string(item["path"], f"{location}.path")
    validated_relative_path(path, f"{location}.path")
    if expected_path is not None and path != expected_path:
        raise ConfigError(f"{location}.path", f"must equal {expected_path!r}")
    digest = _string(item["file_sha256"], f"{location}.file_sha256")
    if not SHA256_PATTERN.fullmatch(digest):
        raise ConfigError(f"{location}.file_sha256", "must be a full lower-case SHA-256")
    return FrozenRef(path, digest)


def _validate_common_nested(data: JSONData) -> None:
    exact_nested = {
        "trial_profile": {
            "precheck_min_s",
            "ramp_in_s",
            "settle_s",
            "measure_s",
            "ramp_out_s",
            "sample_rate_hz",
            "equivalent_motion_s",
        },
        "calibration_start_gate": {
            "pose_xy_yaw",
            "position_tolerance_m",
            "yaw_tolerance_rad",
            "stationary_window_s",
            "maximum_speed_mps",
            "maximum_start_pose_gate_age_ms",
            "return_mode",
            "maximum_context_returns",
        },
        "command_space": {
            "lower_vx_vy_wz",
            "upper_vx_vy_wz",
            "maximum_linear_norm",
            "maximum_coupled_load",
        },
        "model": {
            "feature_set",
            "prior_gain",
            "prior_scale",
            "noise_variance_vx_vy_wz",
            "hinge_thresholds_vx_vy_wz",
            "maximum_feature_condition_number",
        },
        "planner": {
            "risk_weight",
            "distance_weight",
            "duplicate_distance",
            "candidate_duration_s",
            "candidate_pool_sha256",
            "feature_reference_pool_sha256",
            "task_distribution_sha256",
        },
        "quality": {
            "reference_max_age_ms",
            "onboard_max_age_ms",
            "imu_max_age_ms",
            "bms_max_age_ms",
            "command_echo_max_age_ms",
            "maximum_clock_offset_ms",
            "maximum_cross_stream_skew_ms",
            "minimum_measure_samples",
            "minimum_reference_rate_hz",
            "maximum_reference_gap_s",
            "minimum_steady_ratio",
            "maximum_command_deviation",
        },
        "recording": {
            "output_root",
            "rosbag_storage_id",
            "bag_split_size_bytes",
            "bag_split_duration_s",
            "video_required",
            "minimum_free_bytes",
        },
        "resume": {
            "allow_explicit_resume",
            "checkpoint_every_unit",
            "new_bag_segment_on_resume",
            "maximum_rerun_tech_attempts_per_unit",
        },
    }
    for key, expected in exact_nested.items():
        _exact_keys(_mapping(data[key], key), expected, key)
    _fixed_vector(
        data["calibration_start_gate"]["pose_xy_yaw"], 3, "calibration_start_gate.pose_xy_yaw"
    )
    lower = _fixed_vector(
        data["command_space"]["lower_vx_vy_wz"], 3, "command_space.lower_vx_vy_wz"
    )
    upper = _fixed_vector(
        data["command_space"]["upper_vx_vy_wz"], 3, "command_space.upper_vx_vy_wz"
    )
    if any(low >= high for low, high in zip(lower, upper, strict=True)):
        raise ConfigError("command_space", "every lower bound must be below its upper bound")
    _finite(
        data["command_space"]["maximum_linear_norm"],
        "command_space.maximum_linear_norm",
        positive=True,
    )
    _finite(
        data["command_space"]["maximum_coupled_load"],
        "command_space.maximum_coupled_load",
        positive=True,
    )
    _fixed_vector(data["model"]["prior_gain"], 3, "model.prior_gain", positive=True)
    _finite(data["model"]["prior_scale"], "model.prior_scale", positive=True)
    _fixed_vector(
        data["model"]["noise_variance_vx_vy_wz"],
        3,
        "model.noise_variance_vx_vy_wz",
        positive=True,
    )
    _fixed_vector(data["model"]["hinge_thresholds_vx_vy_wz"], 3, "model.hinge_thresholds_vx_vy_wz")
    _positive_integer(
        data["resume"]["maximum_rerun_tech_attempts_per_unit"],
        "resume.maximum_rerun_tech_attempts_per_unit",
    )


def _validate_nav(data: JSONData, role: str) -> None:
    if tuple(_sequence(data["methods"], "methods")) != NAV_METHODS:
        raise ConfigError("methods", "must equal the frozen eight-method NAV order")
    expected_blocks = 5 if role == "DEV" else 30
    if data["blocks"] != expected_blocks:
        raise ConfigError("blocks", f"must equal {expected_blocks} for {role}")
    maps = _sequence(data["maps"], "maps")
    if len(maps) != 2:
        raise ConfigError("maps", "must contain exactly two map references")
    for index, (item, map_id) in enumerate(zip(maps, MAP_IDS, strict=True)):
        mapping = _mapping(item, f"maps[{index}]")
        _exact_keys(mapping, {"map_id", "path", "file_sha256"}, f"maps[{index}]")
        if mapping["map_id"] != map_id:
            raise ConfigError(f"maps[{index}].map_id", f"must equal {map_id!r}")
        _frozen_ref(
            {"path": mapping["path"], "file_sha256": mapping["file_sha256"]},
            f"maps[{index}]",
            expected_path=f"maps/{map_id}.yaml",
        )
    exact = {
        "method_design": {
            "dense_trials",
            "matched_trials",
            "active_seed_trials",
            "active_online_trials",
            "validation_trials",
            "design_semantics",
        },
        "inverse_compensator": {
            "regularization",
            "risk_weight",
            "undertracking_confidence_weights",
            "inactive_axis_command_limits",
            "enforce_axis_signs",
            "sign_threshold",
            "duration_s",
        },
        "velocity_feedback": {
            "gain",
            "ema_alpha",
            "maximum_correction",
            "activation_threshold",
            "startup_delay_s",
            "recovery_reengagement_delay_s",
        },
        "navigation": {
            "planner_rate_hz",
            "control_rate_hz",
            "reference_min_rate_hz",
            "timeout_s",
            "initial_stabilization_s",
            "cruise_speed_mps",
            "maximum_lateral_speed_mps",
            "maximum_yaw_rate_rps",
            "position_gain",
            "heading_gain",
            "waypoint_radius_m",
            "goal_radius_m",
            "maximum_linear_accel_mps2",
            "maximum_angular_accel_rps2",
            "predictive_wire_horizon_s",
            "height_rate_guard",
            "stall_recovery",
            "terminal_priority",
        },
    }
    for key, expected in exact.items():
        _exact_keys(_mapping(data[key], key), expected, key)
    _exact_keys(
        _mapping(data["navigation"]["height_rate_guard"], "navigation.height_rate_guard"),
        {
            "activation_height_m",
            "minimum_drop_per_planner_tick_m",
            "hold_s",
            "maximum_linear_command_norm",
            "high_rate_interlock",
        },
        "navigation.height_rate_guard",
    )
    _exact_keys(
        _mapping(
            data["navigation"]["height_rate_guard"]["high_rate_interlock"],
            "navigation.height_rate_guard.high_rate_interlock",
        ),
        {
            "enabled",
            "activation_height_m",
            "release_height_m",
            "minimum_clearance_m",
            "prediction_steps",
        },
        "navigation.height_rate_guard.high_rate_interlock",
    )
    _exact_keys(
        _mapping(data["navigation"]["stall_recovery"], "navigation.stall_recovery"),
        {
            "minimum_desired_speed_mps",
            "maximum_actual_speed_mps",
            "maximum_base_height_m",
            "detection_s",
            "emergency_base_height_m",
            "zero_command_s",
            "emergency_zero_command_s",
            "maximum_attempts",
            "maximum_emergency_attempts",
        },
        "navigation.stall_recovery",
    )
    design = data["method_design"]
    constants = {
        "dense_trials": 30,
        "matched_trials": 12,
        "active_seed_trials": 6,
        "active_online_trials": 6,
        "validation_trials": 8,
    }
    for key, constant_expected in constants.items():
        if design[key] != constant_expected:
            raise ConfigError(f"method_design.{key}", f"must equal {constant_expected}")
    navigation = data["navigation"]
    if navigation["planner_rate_hz"] != 10:
        raise ConfigError("navigation.planner_rate_hz", "must equal 10")
    if _finite(navigation["control_rate_hz"], "navigation.control_rate_hz") < 50:
        raise ConfigError("navigation.control_rate_hz", "must be at least 50")
    if navigation["reference_min_rate_hz"] != 18 or navigation["timeout_s"] != 60:
        raise ConfigError("navigation", "reference floor must be 18 Hz and timeout must be 60 s")
    if data["model"]["feature_set"] != "m1_affine":
        raise ConfigError("model.feature_set", "must equal m1_affine")


def _validate_shift(data: JSONData, role: str) -> None:
    if tuple(_sequence(data["methods"], "methods")) != SHIFT_METHODS:
        raise ConfigError("methods", "must equal the frozen SHIFT method order")
    if tuple(_sequence(data["shifts"], "shifts")) != SHIFT_IDS:
        raise ConfigError("shifts", "must equal the frozen R1-R4 order")
    expected_blocks = 5 if role == "DEV" else 20
    if data["blocks_per_shift"] != expected_blocks:
        raise ConfigError("blocks_per_shift", f"must equal {expected_blocks} for {role}")
    exact = {
        "detector": {
            "reference_nis",
            "allowance",
            "alarm_threshold",
            "minimum_positive_evidence",
            "evidence_window_trials",
            "minimum_dwell_trials",
            "covariance_jitter",
        },
        "adaptation": {
            "pre_calibration_trials",
            "pre_calibration_seed_trials",
            "pre_calibration_active_trials",
            "pre_monitor_trials",
            "post_monitor_trials",
            "recovery_trials",
            "validation_trials",
            "validation_window",
            "posterior_inflation_factor",
            "target_rmse_multiplier",
            "target_rmse_floor",
            "target_rmse_ceiling",
            "invalid_window_rmse_penalty",
            "stop_updates_after_recovery",
        },
        "shift_actuators": set(SHIFT_IDS),
        "nominal_restore": {
            "commands_path",
            "commands_sha256",
            "thresholds_path",
            "thresholds_sha256",
            "reference_snapshot",
            "maximum_verification_sets",
            "maximum_changeover_attempts",
        },
    }
    for key, expected in exact.items():
        _exact_keys(_mapping(data[key], key), expected, key)
    actuator_keys = {
        "R1_command_gain_coupling": {
            "transform_id",
            "matrix_row_major",
            "matrix_sha256",
            "nominal_transform_id",
            "nominal_matrix_sha256",
            "require_identity_before_apply",
            "expected_identity_readback_sha256",
            "required_evidence_types",
        },
        "R2_payload_com": {
            "payload_id",
            "target_added_mass_kg",
            "added_mass_tolerance_kg",
            "maximum_total_payload_kg",
            "bracket_frame",
            "approved_installation_coordinates_xyz_m",
            "maximum_abs_com_offset_xyz_m",
            "required_evidence_types",
        },
        "R3_surface_friction": {
            "surface_id",
            "material",
            "batch_id",
            "required_surface_state",
            "friction_proxy_method",
            "friction_proxy_unit",
            "minimum_friction_proxy",
            "maximum_friction_proxy",
            "required_evidence_types",
        },
        "R4_mixed_context": {
            "payload_profile_ref",
            "surface_profile_ref",
            "pre_task_path",
            "pre_task_sha256",
            "post_task_path",
            "post_task_sha256",
            "changeover_mode",
            "required_evidence_types",
        },
    }
    for key, expected in actuator_keys.items():
        _exact_keys(
            _mapping(data["shift_actuators"][key], f"shift_actuators.{key}"),
            expected,
            f"shift_actuators.{key}",
        )
    _fixed_vector(
        data["shift_actuators"]["R1_command_gain_coupling"]["matrix_row_major"],
        9,
        "shift_actuators.R1_command_gain_coupling.matrix_row_major",
    )
    _fixed_vector(
        data["shift_actuators"]["R2_payload_com"]["approved_installation_coordinates_xyz_m"],
        3,
        "shift_actuators.R2_payload_com.approved_installation_coordinates_xyz_m",
    )
    adaptation = data["adaptation"]
    constants: dict[str, int | float] = {
        "pre_calibration_trials": 12,
        "pre_calibration_seed_trials": 6,
        "pre_calibration_active_trials": 6,
        "pre_monitor_trials": 4,
        "post_monitor_trials": 5,
        "recovery_trials": 12,
        "validation_trials": 12,
        "validation_window": 4,
        "posterior_inflation_factor": 8.0,
        "target_rmse_multiplier": 1.30,
        "target_rmse_floor": 0.075,
        "target_rmse_ceiling": 0.140,
        "invalid_window_rmse_penalty": 0.25,
    }
    for key, constant_expected in constants.items():
        if adaptation[key] != constant_expected:
            raise ConfigError(f"adaptation.{key}", f"must equal {constant_expected}")
    if data["model"]["feature_set"] != "m2_affine_cross_hinge":
        raise ConfigError("model.feature_set", "must equal m2_affine_cross_hinge")
    if _finite(data["detector"]["covariance_jitter"], "detector.covariance_jitter") <= 0.0:
        raise ConfigError("detector.covariance_jitter", "must be positive")


def load_experiment_config(
    path: Path, *, verify_tracked_refs_from: Path | None = None
) -> P8ExperimentConfig:
    data = load_yaml_mapping(path)
    schema_version = _string(data.get("schema_version"), "schema_version")
    if schema_version in {"p8.nav-template.v1", "p8.nav.v1"}:
        protocol: Literal["NAV", "SHIFT"] = "NAV"
        template = schema_version.endswith("-template.v1")
        _exact_keys(data, NAV_TOP_LEVEL_KEYS, "$")
    elif schema_version in {"p8.shift-template.v1", "p8.shift.v1"}:
        protocol = "SHIFT"
        template = schema_version.endswith("-template.v1")
        _exact_keys(data, SHIFT_TOP_LEVEL_KEYS, "$")
    else:
        raise ConfigError("schema_version", "unsupported NAV/SHIFT config version")
    role = _string(data["dataset_role"], "dataset_role")
    if role not in {"DEV", "CONFIRM"}:
        raise ConfigError("dataset_role", "must be DEV or CONFIRM")
    typed_role = cast(Literal["DEV", "CONFIRM"], role)
    run_id = _string(data["run_id"], "run_id")
    protocol_version = _string(data["protocol_version"], "protocol_version")
    if template:
        for key in ("release_root", "source_commit", "container_digest", "schedule"):
            if data[key] is not None:
                raise ConfigError(key, "is a derived template slot and must be null")
    else:
        if data["release_root"] != ".":
            raise ConfigError(
                "release_root", "materialized config must use the '.' namespace marker"
            )
        if not isinstance(data["source_commit"], str) or not SOURCE_COMMIT_PATTERN.fullmatch(
            data["source_commit"]
        ):
            raise ConfigError("source_commit", "must be a full 40-character commit")
        if not isinstance(data["container_digest"], str) or not CONTAINER_DIGEST_PATTERN.fullmatch(
            data["container_digest"]
        ):
            raise ConfigError("container_digest", "must be a full OCI digest")
    placeholder = _find_placeholder(data)
    if placeholder is not None:
        raise ConfigError(placeholder, "placeholder is forbidden in tracked P8 templates/configs")
    if (
        role == "CONFIRM"
        and data["calibration_start_gate"]["return_mode"] != "manual_reposition_disarmed"
    ):
        raise ConfigError(
            "calibration_start_gate.return_mode",
            "CONFIRM requires manual_reposition_disarmed",
        )
    _validate_hash_fields(data)
    _validate_common_nested(data)
    refs: dict[str, FrozenRef] = {}
    expected_common_refs = {
        "topic_map": "configs/topic_map.yaml",
        "safety_config": "configs/p8_real_safety.yaml",
        "reference_extrinsic": "configs/reference_to_base_extrinsic.yaml",
        "human_trust_registry": "configs/human_trust_registry.yaml",
        "safety_review_criteria": "protocol/p8_safety_review_criteria.yaml",
        "analysis_plan_template": "protocol/analysis_plan_template.yaml",
    }
    for key, expected_path in expected_common_refs.items():
        refs[key] = _frozen_ref(data[key], key, expected_path=expected_path)
    if not template:
        refs["schedule"] = _frozen_ref(
            data["schedule"], "schedule", expected_path="schedules/schedule_manifest.json"
        )
    command_files = NAV_COMMAND_FILES if protocol == "NAV" else SHIFT_COMMAND_FILES
    command_tables = _mapping(data["command_tables"], "command_tables")
    _exact_keys(command_tables, set(command_files), "command_tables")
    for basename in command_files:
        refs[f"command_tables.{basename}"] = _frozen_ref(
            command_tables[basename],
            f"command_tables.{basename}",
            expected_path=f"commands/{protocol.lower()}/{basename}",
        )
    if protocol == "NAV":
        _validate_nav(data, role)
        for item in data["maps"]:
            map_id = cast(str, item["map_id"])
            refs[f"maps.{map_id}"] = FrozenRef(
                cast(str, item["path"]), cast(str, item["file_sha256"])
            )
    else:
        _validate_shift(data, role)
    if verify_tracked_refs_from is not None:
        resolver = RepositorySourceMap(verify_tracked_refs_from)
        for reference in refs.values():
            resolver.resolve(reference)
    return P8ExperimentConfig(
        protocol=protocol,
        template=template,
        dataset_role=typed_role,
        run_id=run_id,
        protocol_version=protocol_version,
        source_path=path.resolve(),
        raw_sha256=raw_file_sha256(path),
        refs=refs,
        data=data,
    )


def validate_tracked_config_set(repository_root: Path) -> tuple[P8ExperimentConfig, ...]:
    root = repository_root.resolve(strict=True)
    paths = (
        root / "configs/experiments/p8_real_nav_dev_template.yaml",
        root / "configs/experiments/p8_real_nav_confirmatory_template.yaml",
        root / "configs/experiments/p8_real_shift_dev_template.yaml",
        root / "configs/experiments/p8_real_shift_confirmatory_template.yaml",
    )
    configs = tuple(load_experiment_config(path, verify_tracked_refs_from=root) for path in paths)
    nav_dev, nav_confirm, shift_dev, shift_confirm = configs
    if (nav_dev.protocol, nav_confirm.protocol, shift_dev.protocol, shift_confirm.protocol) != (
        "NAV",
        "NAV",
        "SHIFT",
        "SHIFT",
    ):
        raise ConfigError("configs/experiments", "template protocols do not match their basenames")
    if (
        nav_dev.dataset_role,
        nav_confirm.dataset_role,
        shift_dev.dataset_role,
        shift_confirm.dataset_role,
    ) != (
        "DEV",
        "CONFIRM",
        "DEV",
        "CONFIRM",
    ):
        raise ConfigError("configs/experiments", "template roles do not match their basenames")
    if nav_dev.run_id != shift_dev.run_id or nav_confirm.run_id != shift_confirm.run_id:
        raise ConfigError("configs/experiments", "NAV/SHIFT pair run IDs must match by role")
    if nav_dev.run_id == nav_confirm.run_id:
        raise ConfigError("configs/experiments", "DEV and CONFIRM run IDs must differ")
    return configs


def _csv_rows(
    path: Path, expected_hash: str, expected_header: tuple[str, ...]
) -> list[dict[str, str]]:
    if raw_file_sha256(path) != expected_hash:
        raise ConfigError(str(path), "raw CSV SHA-256 mismatch")
    raw = path.read_bytes()
    if b"\r" in raw or not raw.endswith(b"\n") or b"\n\n" in raw:
        raise ConfigError(str(path), "CSV must use UTF-8 LF with no blank lines")
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as error:
        raise ConfigError(str(path), "CSV is not UTF-8") from error
    reader = csv.DictReader(text.splitlines())
    if tuple(reader.fieldnames or ()) != expected_header:
        raise ConfigError(str(path), f"CSV header must equal {expected_header}")
    rows = list(reader)
    if not rows:
        raise ConfigError(str(path), "CSV cannot be empty")
    return rows


def load_command_table(
    path: Path,
    expected_hash: str,
    *,
    lower_vx_vy_wz: Sequence[float],
    upper_vx_vy_wz: Sequence[float],
    maximum_linear_norm: float,
    expected_rows: int | None = None,
) -> tuple[CommandRow, ...]:
    rows = _csv_rows(path, expected_hash, ("command_id", "cmd_vx", "cmd_vy", "cmd_wz"))
    if expected_rows is not None and len(rows) != expected_rows:
        raise ConfigError(str(path), f"must contain exactly {expected_rows} rows")
    lower = _fixed_vector(list(lower_vx_vy_wz), 3, "lower_vx_vy_wz")
    upper = _fixed_vector(list(upper_vx_vy_wz), 3, "upper_vx_vy_wz")
    maximum_norm = _finite(maximum_linear_norm, "maximum_linear_norm", positive=True)
    parsed: list[CommandRow] = []
    ids: set[str] = set()
    commands: set[tuple[float, float, float]] = set()
    for index, row in enumerate(rows, start=2):
        command_id = _string(row["command_id"], f"{path}:{index}.command_id")
        if not command_id.isascii():
            raise ConfigError(f"{path}:{index}.command_id", "must be ASCII")
        command = tuple(
            _csv_finite(row[key], f"{path}:{index}.{key}") for key in ("cmd_vx", "cmd_vy", "cmd_wz")
        )
        typed_command = cast(tuple[float, float, float], command)
        if command_id in ids or typed_command in commands:
            raise ConfigError(f"{path}:{index}", "command IDs and velocity rows must be unique")
        if any(
            value < low or value > high
            for value, low, high in zip(typed_command, lower, upper, strict=True)
        ):
            raise ConfigError(f"{path}:{index}", "command is outside frozen axis bounds")
        if math.hypot(typed_command[0], typed_command[1]) > maximum_norm + 1e-12:
            raise ConfigError(f"{path}:{index}", "command exceeds frozen linear norm")
        ids.add(command_id)
        commands.add(typed_command)
        parsed.append(CommandRow(command_id, typed_command))
    return tuple(parsed)


def load_task_table(path: Path, expected_hash: str) -> tuple[TaskRow, ...]:
    rows = _csv_rows(
        path,
        expected_hash,
        ("task_id", "cmd_vx", "cmd_vy", "cmd_wz", "weight"),
    )
    parsed: list[tuple[str, tuple[float, float, float], float]] = []
    ids: set[str] = set()
    for index, row in enumerate(rows, start=2):
        task_id = _string(row["task_id"], f"{path}:{index}.task_id")
        command = cast(
            tuple[float, float, float],
            tuple(
                _csv_finite(row[key], f"{path}:{index}.{key}")
                for key in ("cmd_vx", "cmd_vy", "cmd_wz")
            ),
        )
        weight = _csv_finite(row["weight"], f"{path}:{index}.weight", nonnegative=True)
        if task_id in ids:
            raise ConfigError(f"{path}:{index}.task_id", "must be unique")
        ids.add(task_id)
        parsed.append((task_id, command, weight))
    total = math.fsum(item[2] for item in parsed)
    if total <= 0.0:
        raise ConfigError(str(path), "at least one task weight must be positive")
    return tuple(TaskRow(task_id, command, weight / total) for task_id, command, weight in parsed)


def load_reference_extrinsic(path: Path, expected_hash: str) -> ReferenceExtrinsic:
    if raw_file_sha256(path) != expected_hash:
        raise ConfigError(str(path), "raw extrinsic SHA-256 mismatch")
    data = load_yaml_mapping(path)
    expected = {
        "schema_version",
        "parent_frame",
        "child_frame",
        "translation_xyz_m",
        "rotation_xyzw",
        "calibration_method",
        "calibration_id",
        "calibrated_utc",
        "source_measurement_sha256",
        "approved_by",
    }
    _exact_keys(data, expected, str(path))
    if data["schema_version"] != "p8.reference-extrinsic.v1":
        raise ConfigError("schema_version", "must equal p8.reference-extrinsic.v1")
    _validate_hash_fields(data)
    return ReferenceExtrinsic(
        _string(data["parent_frame"], "parent_frame"),
        _string(data["child_frame"], "child_frame"),
        cast(
            tuple[float, float, float],
            _fixed_vector(data["translation_xyz_m"], 3, "translation_xyz_m"),
        ),
        cast(
            tuple[float, float, float, float],
            _fixed_vector(data["rotation_xyzw"], 4, "rotation_xyzw"),
        ),
    )


def load_human_trust_registry(path: Path, expected_hash: str) -> HumanTrustRegistry:
    if raw_file_sha256(path) != expected_hash:
        raise ConfigError(str(path), "raw trust-registry SHA-256 mismatch")
    data = load_yaml_mapping(path)
    _exact_keys(
        data,
        {
            "schema_version",
            "registry_id",
            "robot_id",
            "valid_from_utc",
            "valid_until_utc",
            "people",
        },
        str(path),
    )
    if data["schema_version"] != "p8.human-trust-registry.v1":
        raise ConfigError("schema_version", "must equal p8.human-trust-registry.v1")
    valid_from = _utc(data["valid_from_utc"], "valid_from_utc")
    valid_until = _utc(data["valid_until_utc"], "valid_until_utc")
    if valid_until <= valid_from:
        raise ConfigError("valid_until_utc", "must follow valid_from_utc")
    allowed_roles = {
        "operator",
        "safety_operator",
        "safety_reviewer",
        "pi",
        "data_custodian",
        "software_lead",
        "deployment_lead",
        "hardware_lead",
        "safety_lead",
        "data_lead",
    }
    people: list[TrustPerson] = []
    person_ids: set[str] = set()
    key_ids: set[str] = set()
    for index, raw_person in enumerate(_sequence(data["people"], "people")):
        location = f"people[{index}]"
        person = _mapping(raw_person, location)
        _exact_keys(
            person,
            {
                "person_id",
                "key_id",
                "ed25519_public_key_base64",
                "roles",
                "valid_from_utc",
                "valid_until_utc",
                "revoked",
            },
            location,
        )
        person_id = _string(person["person_id"], f"{location}.person_id")
        key_id = _string(person["key_id"], f"{location}.key_id")
        if person_id in person_ids or key_id in key_ids:
            raise ConfigError(location, "person_id and key_id must be globally unique")
        try:
            public_key = base64.b64decode(
                _string(
                    person["ed25519_public_key_base64"], f"{location}.ed25519_public_key_base64"
                ),
                validate=True,
            )
        except ValueError as error:
            raise ConfigError(
                f"{location}.ed25519_public_key_base64", "must be strict base64"
            ) from error
        if len(public_key) != 32:
            raise ConfigError(f"{location}.ed25519_public_key_base64", "must encode 32 bytes")
        roles = tuple(
            _string(role, f"{location}.roles[{role_index}]")
            for role_index, role in enumerate(_sequence(person["roles"], f"{location}.roles"))
        )
        if not roles or len(set(roles)) != len(roles) or not set(roles) <= allowed_roles:
            raise ConfigError(f"{location}.roles", "must be a unique non-empty allowed role set")
        person_from = _utc(person["valid_from_utc"], f"{location}.valid_from_utc")
        person_until = _utc(person["valid_until_utc"], f"{location}.valid_until_utc")
        if person_from < valid_from or person_until > valid_until or person_until <= person_from:
            raise ConfigError(location, "person validity must be within registry validity")
        if not isinstance(person["revoked"], bool):
            raise ConfigError(f"{location}.revoked", "must be boolean")
        person_ids.add(person_id)
        key_ids.add(key_id)
        people.append(
            TrustPerson(
                person_id,
                key_id,
                public_key,
                roles,
                person_from,
                person_until,
                person["revoked"],
            )
        )
    if len(people) < 2:
        raise ConfigError("people", "must contain at least two distinct people")
    return HumanTrustRegistry(
        registry_id=_string(data["registry_id"], "registry_id"),
        robot_id=_string(data["robot_id"], "robot_id"),
        valid_from_utc=valid_from,
        valid_until_utc=valid_until,
        people=tuple(people),
    )


def load_safety_config(path: Path, expected_hash: str) -> SafetyConfig:
    if raw_file_sha256(path) != expected_hash:
        raise ConfigError(str(path), "raw safety-config SHA-256 mismatch")
    data = load_yaml_mapping(path)
    top_keys = {
        "schema_version",
        "robot_id",
        "firmware_version",
        "control_mode",
        "gait_id",
        "command_envelope",
        "state_limits",
        "freshness",
        "time_sync",
        "lease",
        "workspace",
        "r1_transform",
        "zero_confirmation",
        "collision",
        "storage",
        "watchdog_state_store",
        "operator_gate_store",
        "quota_store",
        "protocol_store",
        "commissioning_evidence",
    }
    _exact_keys(data, top_keys, str(path))
    if data["schema_version"] != "p8.safety.v1":
        raise ConfigError("schema_version", "must equal p8.safety.v1")
    nested = {
        "command_envelope": {
            "lower_vx_vy_wz",
            "upper_vx_vy_wz",
            "maximum_linear_norm",
            "coupled_load_weights",
            "maximum_coupled_load",
            "maximum_slew_vx_vy_wz_per_s",
            "trial_equivalent_motion_s",
            "nav_predictive_horizon_s",
        },
        "state_limits": {
            "minimum_base_height_m",
            "maximum_base_height_m",
            "maximum_abs_roll_rad",
            "maximum_abs_pitch_rad",
            "minimum_battery_ratio",
            "maximum_motor_temperature_c",
            "allowed_control_modes",
            "allowed_gait_ids",
        },
        "freshness": {
            "reference_max_age_ms",
            "state_max_age_ms",
            "imu_max_age_ms",
            "bms_max_age_ms",
            "fault_max_age_ms",
            "network_max_age_ms",
            "relay_echo_max_age_ms",
            "ack_max_age_ms",
            "runner_heartbeat_max_age_ms",
            "recorder_status_max_age_ms",
        },
        "time_sync": {
            "target_offset_ms",
            "maximum_offset_ms",
            "maximum_cross_stream_skew_ms",
            "clock_id",
            "require_same_host_watchdog",
        },
        "lease": {
            "command_lease_ms",
            "arm_lease_ms",
            "authorization_ttl_ms",
            "heartbeat_rate_hz",
            "sequence_scope",
            "start_disarmed",
            "resume_disarmed",
        },
        "workspace": {
            "world_frame",
            "allowed_polygon_xy",
            "forbidden_polygons_xy",
            "footprint_margin_m",
        },
        "r1_transform": {
            "maximum_condition_number",
            "forbid_bias",
            "forbid_clamp",
            "require_full_trajectory_offline_check",
            "require_runtime_wire_horizon_check",
        },
        "zero_confirmation": {
            "stationary_window_s",
            "maximum_linear_speed_mps",
            "maximum_yaw_rate_rps",
            "require_controller_ack_if_available",
            "require_relay_echo",
            "require_bridge_heartbeat",
        },
        "collision": {
            "footprint_radius_m",
            "online_margin_m",
            "contact_required",
            "contact_force_threshold_n",
            "terminal_priority",
        },
        "storage": {"minimum_free_bytes", "require_recorder_ready", "write_once"},
        "watchdog_state_store": {
            "root_path",
            "schema_version",
            "require_hash_chain",
            "require_file_fsync",
            "require_directory_fsync",
        },
        "operator_gate_store": {
            "root_path",
            "schema_version",
            "require_hash_chain",
            "require_file_fsync",
            "require_directory_fsync",
        },
        "quota_store": {
            "root_path",
            "schema_version",
            "require_hash_chain",
            "require_file_fsync",
            "require_directory_fsync",
        },
        "protocol_store": {
            "root_path",
            "event_journal_relative_path",
            "checkpoint_relative_path",
            "scientific_result_relative_path",
            "consistent_read_lock_relative_path",
            "require_watchdog_read_only",
            "require_no_symlinks",
        },
        "commissioning_evidence": {
            "report_path",
            "report_sha256",
            "approved_by",
            "approved_utc",
        },
    }
    for key, expected in nested.items():
        _exact_keys(_mapping(data[key], key), expected, key)
    if _find_placeholder(data):
        raise ConfigError(str(path), "safety config cannot contain placeholders")
    _validate_hash_fields(data)
    command = data["command_envelope"]
    lower = cast(
        tuple[float, float, float],
        _fixed_vector(command["lower_vx_vy_wz"], 3, "command_envelope.lower_vx_vy_wz"),
    )
    upper = cast(
        tuple[float, float, float],
        _fixed_vector(command["upper_vx_vy_wz"], 3, "command_envelope.upper_vx_vy_wz"),
    )
    if any(low >= high for low, high in zip(lower, upper, strict=True)):
        raise ConfigError("command_envelope", "lower bounds must be below upper bounds")
    _fixed_vector(
        command["maximum_slew_vx_vy_wz_per_s"],
        3,
        "command_envelope.maximum_slew_vx_vy_wz_per_s",
        positive=True,
    )
    lease = data["lease"]
    if lease["start_disarmed"] is not True or lease["resume_disarmed"] is not True:
        raise ConfigError("lease", "start_disarmed and resume_disarmed must both be true")
    stores = {
        "watchdog_state_store": "ROBOT_GLOBAL_STATE_ROOT/supervisor",
        "operator_gate_store": "ROBOT_GLOBAL_STATE_ROOT/operator_gate",
        "quota_store": "ROBOT_GLOBAL_STATE_ROOT/quota",
        "protocol_store": "RUNTIME_OUTPUT_ROOT/protocol_state",
    }
    for key, expected_root in stores.items():
        if data[key]["root_path"] != expected_root:
            raise ConfigError(f"{key}.root_path", f"must equal {expected_root!r}")
    collision = data["collision"]
    if not isinstance(collision["contact_required"], bool):
        raise ConfigError("collision.contact_required", "must be boolean")
    minimum_free = _positive_integer(
        data["storage"]["minimum_free_bytes"], "storage.minimum_free_bytes"
    )
    return SafetyConfig(
        robot_id=_string(data["robot_id"], "robot_id"),
        control_mode=_string(data["control_mode"], "control_mode"),
        gait_id=_string(data["gait_id"], "gait_id"),
        command_lower=lower,
        command_upper=upper,
        maximum_linear_norm=_finite(
            command["maximum_linear_norm"], "command_envelope.maximum_linear_norm", positive=True
        ),
        maximum_coupled_load=_finite(
            command["maximum_coupled_load"], "command_envelope.maximum_coupled_load", positive=True
        ),
        trial_equivalent_motion_s=_finite(
            command["trial_equivalent_motion_s"],
            "command_envelope.trial_equivalent_motion_s",
            positive=True,
        ),
        nav_predictive_horizon_s=_finite(
            command["nav_predictive_horizon_s"],
            "command_envelope.nav_predictive_horizon_s",
            positive=True,
        ),
        world_frame=_string(data["workspace"]["world_frame"], "workspace.world_frame"),
        footprint_radius_m=_finite(
            collision["footprint_radius_m"], "collision.footprint_radius_m", positive=True
        ),
        online_margin_m=_finite(
            collision["online_margin_m"], "collision.online_margin_m", nonnegative=True
        ),
        contact_required=collision["contact_required"],
        contact_force_threshold_n=_finite(
            collision["contact_force_threshold_n"],
            "collision.contact_force_threshold_n",
            nonnegative=True,
        ),
        terminal_priority=tuple(
            _sequence(collision["terminal_priority"], "collision.terminal_priority")
        ),
        minimum_free_bytes=minimum_free,
        data=data,
    )


def load_topic_map(path: Path, expected_hash: str) -> TopicMap:
    if raw_file_sha256(path) != expected_hash:
        raise ConfigError(str(path), "raw topic-map SHA-256 mismatch")
    data = load_yaml_mapping(path)
    _exact_keys(
        data, {"schema_version", "robot_id", "ros_domain_id", "namespace", "channels"}, str(path)
    )
    if data["schema_version"] != "p8.topic-map.v1":
        raise ConfigError("schema_version", "must equal p8.topic-map.v1")
    channel_items = _sequence(data["channels"], "channels")
    names = tuple(
        item.get("logical_name") if isinstance(item, dict) else None for item in channel_items
    )
    if names != TOPIC_LOGICAL_NAMES:
        raise ConfigError(
            "channels", "must contain every logical channel exactly once in frozen order"
        )
    channels: dict[str, TopicChannel] = {}
    channel_keys = {
        "logical_name",
        "topic",
        "message_type",
        "field_map",
        "units",
        "frame",
        "qos",
        "minimum_rate_hz",
        "maximum_age_ms",
        "required",
        "expected_publisher_count",
        "ack_semantics",
        "availability",
        "unavailable_reason",
    }
    qos_keys = {
        "reliability",
        "durability",
        "history",
        "depth",
        "deadline_ms",
        "liveliness",
        "liveliness_lease_ms",
    }
    for index, raw_channel in enumerate(channel_items):
        location = f"channels[{index}]"
        item = _mapping(raw_channel, location)
        _exact_keys(item, channel_keys, location)
        _exact_keys(_mapping(item["qos"], f"{location}.qos"), qos_keys, f"{location}.qos")
        name = cast(str, item["logical_name"])
        availability = _string(item["availability"], f"{location}.availability")
        if availability not in {"required", "available_optional", "not_available"}:
            raise ConfigError(f"{location}.availability", "invalid availability")
        if availability == "not_available":
            if name not in {"command_ack", "foot_contact"}:
                raise ConfigError(location, "only command_ack or foot_contact may be unavailable")
            if any(
                item[key] is not None
                for key in ("topic", "message_type", "field_map", "units", "frame")
            ):
                raise ConfigError(location, "unavailable channel transport fields must all be null")
            _string(item["unavailable_reason"], f"{location}.unavailable_reason")
        else:
            _string(item["topic"], f"{location}.topic")
            _string(item["message_type"], f"{location}.message_type")
            if item["unavailable_reason"] is not None:
                raise ConfigError(
                    f"{location}.unavailable_reason", "must be null for available channels"
                )
        expected_publishers = _positive_integer(
            item["expected_publisher_count"], f"{location}.expected_publisher_count"
        )
        if not isinstance(item["required"], bool):
            raise ConfigError(f"{location}.required", "must be boolean")
        ack_semantics = _string(item["ack_semantics"], f"{location}.ack_semantics")
        if ack_semantics not in {
            "controller_applied",
            "bridge_accepted",
            "relay_echo",
            "not_available",
        }:
            raise ConfigError(f"{location}.ack_semantics", "invalid ACK semantics")
        channels[name] = TopicChannel(
            logical_name=name,
            topic=cast(str | None, item["topic"]),
            message_type=cast(str | None, item["message_type"]),
            field_map=cast(Mapping[str, str] | None, item["field_map"]),
            units=cast(Mapping[str, str] | None, item["units"]),
            frame=cast(str | None, item["frame"]),
            minimum_rate_hz=_finite(
                item["minimum_rate_hz"], f"{location}.minimum_rate_hz", nonnegative=True
            ),
            maximum_age_ms=_finite(
                item["maximum_age_ms"], f"{location}.maximum_age_ms", positive=True
            ),
            required=item["required"],
            expected_publisher_count=expected_publishers,
            ack_semantics=ack_semantics,
            availability=availability,
            unavailable_reason=cast(str | None, item["unavailable_reason"]),
        )
    return TopicMap(
        robot_id=_string(data["robot_id"], "robot_id"),
        ros_domain_id=cast(int, data["ros_domain_id"]),
        namespace=_string(data["namespace"], "namespace", allow_empty=True),
        channels=channels,
    )


def load_map_geometry(path: Path, expected_hash: str) -> MapGeometry:
    if raw_file_sha256(path) != expected_hash:
        raise ConfigError(str(path), "raw map SHA-256 mismatch")
    data = load_yaml_mapping(path)
    expected = {
        "schema_version",
        "map_id",
        "world_frame",
        "start_pose",
        "start_position_tolerance_m",
        "start_yaw_tolerance_rad",
        "intermediate_waypoints",
        "waypoint_radius_m",
        "goal",
        "goal_radius_m",
        "obstacles",
        "robot_footprint",
        "collision_rule",
        "timeout_s",
        "survey_method",
        "survey_timestamp_utc",
        "survey_file",
        "survey_file_sha256",
        "survey_maximum_disagreement_m",
        "survey_maximum_disagreement_rad",
        "overview_photo",
        "overview_photo_sha256",
    }
    _exact_keys(data, expected, str(path))
    if data["schema_version"] != "p8.map-geometry.v1":
        raise ConfigError("schema_version", "must equal p8.map-geometry.v1")
    map_id = _string(data["map_id"], "map_id")
    if map_id not in MAP_IDS:
        raise ConfigError("map_id", "must be one of the two frozen real-map IDs")
    start_pose = cast(
        tuple[float, float, float], _fixed_vector(data["start_pose"], 3, "start_pose")
    )
    waypoints_raw = _sequence(data["intermediate_waypoints"], "intermediate_waypoints")
    if not waypoints_raw:
        raise ConfigError("intermediate_waypoints", "must not be empty")
    waypoints = tuple(
        cast(tuple[float, float], _fixed_vector(item, 2, f"intermediate_waypoints[{index}]"))
        for index, item in enumerate(waypoints_raw)
    )
    goal = cast(tuple[float, float], _fixed_vector(data["goal"], 2, "goal"))
    if waypoints[-1] == goal:
        raise ConfigError("intermediate_waypoints", "must not duplicate the final goal")
    _validate_hash_fields(data)
    survey_path = _string(data["survey_file"], "survey_file")
    photo_path = _string(data["overview_photo"], "overview_photo")
    if survey_path != f"maps/evidence/{map_id}/survey.csv":
        raise ConfigError("survey_file", "must use the frozen release namespace")
    if photo_path != f"maps/evidence/{map_id}/overview_photo.jpg":
        raise ConfigError("overview_photo", "must use the frozen release namespace")
    return MapGeometry(
        map_id=map_id,
        world_frame=_string(data["world_frame"], "world_frame"),
        start_pose=start_pose,
        intermediate_waypoints=waypoints,
        goal=goal,
        waypoint_radius_m=_finite(data["waypoint_radius_m"], "waypoint_radius_m", positive=True),
        goal_radius_m=_finite(data["goal_radius_m"], "goal_radius_m", positive=True),
        timeout_s=_finite(data["timeout_s"], "timeout_s", positive=True),
        raw_sha256=expected_hash,
    )


def validate_map_evidence(
    geometry_path: Path,
    geometry_hash: str,
    *,
    repository_root: Path,
) -> MapGeometry:
    """Validate survey/photo hashes and every geometry scalar needed by Gate A."""

    geometry = load_map_geometry(geometry_path, geometry_hash)
    data = load_yaml_mapping(geometry_path)
    resolver = RepositorySourceMap(repository_root)
    survey_ref = FrozenRef(cast(str, data["survey_file"]), cast(str, data["survey_file_sha256"]))
    photo_ref = FrozenRef(
        cast(str, data["overview_photo"]), cast(str, data["overview_photo_sha256"])
    )
    survey_path = resolver.resolve(survey_ref)
    photo_path = resolver.resolve(photo_ref)
    photo = photo_path.read_bytes()
    if len(photo) < 4 or not photo.startswith(b"\xff\xd8") or not photo.endswith(b"\xff\xd9"):
        raise ConfigError(str(photo_path), "overview photo is not a complete JPEG byte stream")
    header = (
        "map_id",
        "feature_kind",
        "feature_id",
        "field_name",
        "component",
        "value",
        "unit",
        "instrument_id",
        "instrument_calibration_sha256",
        "measured_utc",
        "operator_id",
    )
    rows = _csv_rows(survey_path, survey_ref.file_sha256, header)
    observed: dict[tuple[str, str, str, str, str], float] = {}
    for index, row in enumerate(rows, start=2):
        key = (
            row["map_id"],
            row["feature_kind"],
            row["feature_id"],
            row["field_name"],
            row["component"],
        )
        if key in observed:
            raise ConfigError(f"{survey_path}:{index}", "survey row key must be unique")
        if row["map_id"] != geometry.map_id:
            raise ConfigError(f"{survey_path}:{index}.map_id", "does not match geometry")
        if row["unit"] not in {"m", "rad"}:
            raise ConfigError(f"{survey_path}:{index}.unit", "must be m or rad")
        if not row["instrument_id"] or not SHA256_PATTERN.fullmatch(
            row["instrument_calibration_sha256"]
        ):
            raise ConfigError(f"{survey_path}:{index}", "instrument provenance is incomplete")
        _utc(row["measured_utc"], f"{survey_path}:{index}.measured_utc")
        _string(row["operator_id"], f"{survey_path}:{index}.operator_id")
        observed[key] = _csv_finite(row["value"], f"{survey_path}:{index}.value")

    expected: dict[tuple[str, str, str, str, str], float] = {}

    def expect(kind: str, feature_id: str, field: str, component: str, value: float) -> None:
        expected[(geometry.map_id, kind, feature_id, field, component)] = value

    expect("start", "start", "pose", "x", geometry.start_pose[0])
    expect("start", "start", "pose", "y", geometry.start_pose[1])
    expect("start", "start", "yaw", "yaw", geometry.start_pose[2])
    for index, waypoint in enumerate(geometry.intermediate_waypoints, start=1):
        expect("waypoint", f"waypoint_{index:02d}", "position", "x", waypoint[0])
        expect("waypoint", f"waypoint_{index:02d}", "position", "y", waypoint[1])
    expect("goal", "goal", "position", "x", geometry.goal[0])
    expect("goal", "goal", "position", "y", geometry.goal[1])
    raw_obstacles = _sequence(data["obstacles"], "obstacles")
    for index, raw_obstacle in enumerate(raw_obstacles):
        obstacle = _mapping(raw_obstacle, f"obstacles[{index}]")
        _exact_keys(
            obstacle,
            {"id", "center_xy", "size_xy", "height_m", "material"},
            f"obstacles[{index}]",
        )
        obstacle_id = _string(obstacle["id"], f"obstacles[{index}].id")
        center = _fixed_vector(obstacle["center_xy"], 2, f"obstacles[{index}].center_xy")
        size = _fixed_vector(obstacle["size_xy"], 2, f"obstacles[{index}].size_xy", positive=True)
        height = _finite(obstacle["height_m"], f"obstacles[{index}].height_m", positive=True)
        for component, value in zip(("x", "y"), center, strict=True):
            expect("obstacle", obstacle_id, "center", component, value)
        for component, value in zip(("x", "y"), size, strict=True):
            expect("obstacle", obstacle_id, "size", component, value)
        expect("obstacle", obstacle_id, "height", "z", height)
    footprint = _mapping(data["robot_footprint"], "robot_footprint")
    _exact_keys(footprint, {"type", "radius_m"}, "robot_footprint")
    if footprint["type"] != "circle":
        raise ConfigError("robot_footprint.type", "must equal circle")
    expect(
        "footprint",
        "robot",
        "radius",
        "radius",
        _finite(footprint["radius_m"], "robot_footprint.radius_m", positive=True),
    )
    if set(observed) != set(expected):
        missing = sorted(set(expected) - set(observed))
        extra = sorted(set(observed) - set(expected))
        raise ConfigError(
            str(survey_path), f"survey geometry keys missing={missing}; extra={extra}"
        )
    tolerance_m = _finite(
        data["survey_maximum_disagreement_m"],
        "survey_maximum_disagreement_m",
        nonnegative=True,
    )
    tolerance_rad = _finite(
        data["survey_maximum_disagreement_rad"],
        "survey_maximum_disagreement_rad",
        nonnegative=True,
    )
    for key, expected_value in expected.items():
        tolerance = tolerance_rad if key[-1] == "yaw" else tolerance_m
        if abs(observed[key] - expected_value) > tolerance:
            raise ConfigError(str(survey_path), f"survey disagreement exceeds tolerance for {key}")
    return geometry


def validate_tracked_bundle(repository_root: Path) -> tuple[P8ExperimentConfig, ...]:
    """Validate all S2 tracked sources and their frozen cross-file invariants."""

    root = repository_root.resolve(strict=True)
    validate_robot_dependencies(root, allow_unset=True)
    configs = validate_tracked_config_set(root)
    resolver = RepositorySourceMap(root)
    first = configs[0]
    safety_ref = first.refs["safety_config"]
    topic_ref = first.refs["topic_map"]
    extrinsic_ref = first.refs["reference_extrinsic"]
    trust_ref = first.refs["human_trust_registry"]
    safety = load_safety_config(resolver.resolve(safety_ref), safety_ref.file_sha256)
    topic_map = load_topic_map(resolver.resolve(topic_ref), topic_ref.file_sha256)
    extrinsic = load_reference_extrinsic(resolver.resolve(extrinsic_ref), extrinsic_ref.file_sha256)
    trust = load_human_trust_registry(resolver.resolve(trust_ref), trust_ref.file_sha256)
    if topic_map.robot_id != safety.robot_id or trust.robot_id != safety.robot_id:
        raise ConfigError("robot_id", "topic, safety, and trust-registry robot IDs must match")
    if topic_map.channels["independent_reference_pose"].frame != extrinsic.parent_frame:
        raise ConfigError("reference_extrinsic.parent_frame", "must match reference topic frame")
    for config in configs:
        command_space = config.data["command_space"]
        if tuple(command_space["lower_vx_vy_wz"]) != safety.command_lower:
            raise ConfigError("command_space.lower_vx_vy_wz", "differs from safety envelope")
        if tuple(command_space["upper_vx_vy_wz"]) != safety.command_upper:
            raise ConfigError("command_space.upper_vx_vy_wz", "differs from safety envelope")
        if command_space["maximum_linear_norm"] != safety.maximum_linear_norm:
            raise ConfigError("command_space.maximum_linear_norm", "differs from safety envelope")
        if command_space["maximum_coupled_load"] != safety.maximum_coupled_load:
            raise ConfigError("command_space.maximum_coupled_load", "differs from safety envelope")
        if config.data["trial_profile"]["equivalent_motion_s"] != safety.trial_equivalent_motion_s:
            raise ConfigError("trial_profile.equivalent_motion_s", "differs from safety envelope")
        if config.data["recording"]["minimum_free_bytes"] != safety.minimum_free_bytes:
            raise ConfigError("recording.minimum_free_bytes", "differs from safety storage")
        command_files = NAV_COMMAND_FILES if config.protocol == "NAV" else SHIFT_COMMAND_FILES
        for basename in command_files:
            if basename.endswith(".yaml") or basename == "restore_sentinel.csv":
                continue
            command_ref = config.refs[f"command_tables.{basename}"]
            source = resolver.resolve(command_ref)
            if "task" in basename:
                load_task_table(source, command_ref.file_sha256)
            else:
                expected_rows = {
                    "dense_design.csv": 30,
                    "lhs_design.csv": 12,
                    "sobol_design.csv": 12,
                    "random_design.csv": 12,
                    "active_seed.csv": 6,
                    "validation_commands.csv": 8,
                    "pre_calibration_seed.csv": 6,
                    "pre_monitor.csv": 4,
                    "post_monitor.csv": 5,
                    "passive_recovery.csv": 12,
                }.get(basename)
                load_command_table(
                    source,
                    command_ref.file_sha256,
                    lower_vx_vy_wz=safety.command_lower,
                    upper_vx_vy_wz=safety.command_upper,
                    maximum_linear_norm=safety.maximum_linear_norm,
                    expected_rows=expected_rows,
                )
        if config.protocol == "NAV":
            navigation = config.data["navigation"]
            if navigation["predictive_wire_horizon_s"] != safety.nav_predictive_horizon_s:
                raise ConfigError("navigation.predictive_wire_horizon_s", "differs from safety")
            if tuple(navigation["terminal_priority"]) != safety.terminal_priority:
                raise ConfigError("navigation.terminal_priority", "differs from safety")
            if (
                navigation["reference_min_rate_hz"]
                != topic_map.channels["independent_reference_pose"].minimum_rate_hz
            ):
                raise ConfigError("navigation.reference_min_rate_hz", "differs from topic map")
            for map_id in MAP_IDS:
                map_ref = config.refs[f"maps.{map_id}"]
                geometry = validate_map_evidence(
                    resolver.resolve(map_ref),
                    map_ref.file_sha256,
                    repository_root=root,
                )
                if geometry.world_frame != safety.world_frame:
                    raise ConfigError(f"maps.{map_id}.world_frame", "differs from safety")
                if geometry.timeout_s != navigation["timeout_s"]:
                    raise ConfigError(f"maps.{map_id}.timeout_s", "differs from NAV config")
                if geometry.waypoint_radius_m != navigation["waypoint_radius_m"]:
                    raise ConfigError(f"maps.{map_id}.waypoint_radius_m", "differs from NAV")
                if geometry.goal_radius_m != navigation["goal_radius_m"]:
                    raise ConfigError(f"maps.{map_id}.goal_radius_m", "differs from NAV")
    if safety.contact_required != (topic_map.channels["foot_contact"].availability == "required"):
        raise ConfigError(
            "foot_contact", "topic capability differs from safety contact requirement"
        )
    return configs


def canonical_config_hash(data: Mapping[str, Any]) -> str:
    """Full semantic hash for derived resolved config objects."""

    return hashlib.sha256(canonical_json(data)).hexdigest()


def assert_new_output_path(path: Path) -> None:
    """Reject existing, relative, symlinked, or release-internal output roots."""

    if not path.is_absolute():
        raise ConfigError(str(path), "output path must be absolute")
    if os.path.lexists(path):
        raise ConfigError(str(path), "output path must not already exist")
    parent = path.parent.resolve(strict=True)
    if parent.is_symlink():
        raise ConfigError(str(path), "output parent cannot be a symlink")
