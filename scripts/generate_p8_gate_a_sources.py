#!/usr/bin/env python3
"""Generate deterministic, non-deployable P8 Gate A source fixtures.

The output validates software paths and cardinalities only.  It is deliberately
identified as a Gate A fixture and is not hardware commissioning evidence.
This generator is a repository/release-build tool; robot runners never import it.
"""

from __future__ import annotations

import argparse
import base64
import copy
import csv
import hashlib
import io
import json
import math
from pathlib import Path
from typing import Any

import yaml

from calibagent.hardware.go2.canonical import canonical_json

NAV_FILES = (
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
SHIFT_FILES = (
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
NAV_METHODS = [
    "B0_raw",
    "B1_dense",
    "B2_lhs",
    "B3_sobol",
    "B4_d_opt",
    "B5_active_no_task",
    "B6_random",
    "B8_full",
]
SHIFT_IDS = [
    "R1_command_gain_coupling",
    "R2_payload_com",
    "R3_surface_friction",
    "R4_mixed_context",
]
TOPIC_NAMES = [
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
]


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def semantic_digest(value: Any) -> str:
    return hashlib.sha256(canonical_json(value)).hexdigest()


def write_new(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists() and path.read_bytes() == data:
        return
    path.write_bytes(data)


def write_yaml(path: Path, value: Any) -> None:
    text = yaml.safe_dump(
        value,
        allow_unicode=True,
        default_flow_style=False,
        sort_keys=False,
        indent=2,
        width=100,
    )
    write_new(path, text.encode("utf-8"))


def write_json(path: Path, value: Any) -> None:
    write_new(
        path,
        (json.dumps(value, ensure_ascii=False, indent=2, sort_keys=True) + "\n").encode("utf-8"),
    )


def csv_bytes(header: tuple[str, ...], rows: list[tuple[Any, ...]]) -> bytes:
    stream = io.StringIO(newline="")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(header)
    writer.writerows(rows)
    return stream.getvalue().encode("utf-8")


def command_rows(prefix: str, values: list[tuple[float, float, float]]) -> list[tuple[Any, ...]]:
    return [
        (f"{prefix}_{index:03d}", f"{vx:.6f}", f"{vy:.6f}", f"{wz:.6f}")
        for index, (vx, vy, wz) in enumerate(values, start=1)
    ]


def generate_commands(root: Path) -> None:
    nav = root / "configs/commands/nav"
    shift = root / "configs/commands/shift"
    pool = [
        (vx, vy, wz)
        for vx in (-0.30, -0.15, 0.0, 0.15, 0.30)
        for vy in (-0.15, -0.075, 0.0, 0.075, 0.15)
        for wz in (-0.30, -0.15, 0.0, 0.15, 0.30)
        if (vx, vy, wz) != (0.0, 0.0, 0.0)
    ]
    dense = [
        (vx, vy, wz)
        for vx in (-0.30, -0.15, 0.0, 0.15, 0.30)
        for vy in (-0.15, 0.0, 0.15)
        for wz in (-0.25, 0.25)
    ]
    axis = [
        (0.25, 0.0, 0.0),
        (-0.25, 0.0, 0.0),
        (0.0, 0.15, 0.0),
        (0.0, -0.15, 0.0),
        (0.0, 0.0, 0.30),
        (0.0, 0.0, -0.30),
    ]
    validation = [
        (0.20, 0.10, 0.15),
        (0.20, -0.10, -0.15),
        (-0.20, 0.10, -0.15),
        (-0.20, -0.10, 0.15),
        (0.10, 0.05, -0.25),
        (0.10, -0.05, 0.25),
        (-0.10, 0.05, 0.25),
        (-0.10, -0.05, -0.25),
    ]
    command_header = ("command_id", "cmd_vx", "cmd_vy", "cmd_wz")
    task_header = ("task_id", "cmd_vx", "cmd_vy", "cmd_wz", "weight")
    write_new(nav / "candidate_pool.csv", csv_bytes(command_header, command_rows("NAV_POOL", pool)))
    write_new(
        nav / "feature_reference_pool.csv",
        csv_bytes(command_header, command_rows("NAV_REF", pool[::2])),
    )
    write_new(nav / "dense_design.csv", csv_bytes(command_header, command_rows("NAV_DENSE", dense)))
    for filename, offset in (
        ("lhs_design.csv", 3),
        ("sobol_design.csv", 19),
        ("random_design.csv", 41),
    ):
        write_new(
            nav / filename,
            csv_bytes(
                command_header,
                command_rows(filename.split("_")[0].upper(), pool[offset : offset + 12]),
            ),
        )
    axis_ids = (
        "NAV_SEED_POS_VX",
        "NAV_SEED_NEG_VX",
        "NAV_SEED_POS_VY",
        "NAV_SEED_NEG_VY",
        "NAV_SEED_POS_WZ",
        "NAV_SEED_NEG_WZ",
    )
    write_new(
        nav / "active_seed.csv",
        csv_bytes(
            command_header,
            [
                (name, f"{vx:.6f}", f"{vy:.6f}", f"{wz:.6f}")
                for name, (vx, vy, wz) in zip(axis_ids, axis, strict=True)
            ],
        ),
    )
    write_new(
        nav / "validation_commands.csv",
        csv_bytes(command_header, command_rows("NAV_VALID", validation)),
    )
    write_new(
        nav / "task_distribution.csv",
        csv_bytes(
            task_header,
            [
                (f"NAV_TASK_{index:03d}", f"{vx:.6f}", f"{vy:.6f}", f"{wz:.6f}", f"{index:.1f}")
                for index, (vx, vy, wz) in enumerate(pool[60:84], start=1)
            ],
        ),
    )

    write_new(
        shift / "candidate_pool.csv", csv_bytes(command_header, command_rows("SHIFT_POOL", pool))
    )
    write_new(
        shift / "feature_reference_pool.csv",
        csv_bytes(command_header, command_rows("SHIFT_REF", pool[1::2])),
    )
    shift_seed_ids = tuple(name.replace("NAV", "SHIFT") for name in axis_ids)
    write_new(
        shift / "pre_calibration_seed.csv",
        csv_bytes(
            command_header,
            [
                (name, f"{vx:.6f}", f"{vy:.6f}", f"{wz:.6f}")
                for name, (vx, vy, wz) in zip(shift_seed_ids, axis, strict=True)
            ],
        ),
    )
    pre_monitor = [(0.18, 0.0, 0.0), (0.0, 0.12, 0.0), (0.0, 0.0, 0.22), (-0.18, -0.08, -0.18)]
    write_new(
        shift / "pre_monitor.csv",
        csv_bytes(
            command_header,
            [
                (f"SHIFT_PRE_MON_{index:02d}", f"{vx:.6f}", f"{vy:.6f}", f"{wz:.6f}")
                for index, (vx, vy, wz) in enumerate(pre_monitor, start=1)
            ],
        ),
    )
    write_new(
        shift / "post_monitor.csv",
        csv_bytes(command_header, command_rows("SHIFT_POST_MON", pool[74:79])),
    )
    write_new(
        shift / "validation_commands.csv",
        csv_bytes(command_header, command_rows("SHIFT_VALID", validation)),
    )
    write_new(
        shift / "passive_recovery.csv",
        csv_bytes(command_header, command_rows("SHIFT_RECOVERY", pool[80:92])),
    )
    for filename, offset, prefix in (
        ("task_nominal.csv", 30, "SHIFT_TASK"),
        ("r4_task_pre.csv", 52, "R4_PRE"),
        ("r4_task_post.csv", 92, "R4_POST"),
    ):
        write_new(
            shift / filename,
            csv_bytes(
                task_header,
                [
                    (f"{prefix}_{index:03d}", f"{vx:.6f}", f"{vy:.6f}", f"{wz:.6f}", f"{index:.1f}")
                    for index, (vx, vy, wz) in enumerate(pool[offset : offset + 20], start=1)
                ],
            ),
        )
    write_new(
        shift / "restore_sentinel.csv",
        csv_bytes(
            ("sentinel_id", "source_table", "source_command_id", "profile_id"),
            [
                ("SENTINEL_01", "pre_monitor.csv", "SHIFT_PRE_MON_01", "p8_trial_4s"),
                ("SENTINEL_02", "pre_monitor.csv", "SHIFT_PRE_MON_04", "p8_trial_4s"),
            ],
        ),
    )
    write_yaml(
        shift / "nominal_restore_thresholds.yaml",
        {
            "schema_version": "p8.nominal_restore.v1",
            "require_both_valid": True,
            "maximum_joint_rmse_mps_equivalent": 0.08,
            "maximum_abs_axis_residual_vx_vy_wz": [0.10, 0.10, 0.20],
            "maximum_start_position_error_m": 0.15,
            "maximum_start_yaw_error_rad": 0.20,
            "stationary_window_s": 1.0,
            "maximum_stationary_speed_mps": 0.03,
            "required_control_mode": "gate_a_fixture_mode",
            "required_gait_id": "gate_a_fixture_gait",
            "maximum_reference_gap_s": 0.10,
            "forbid_any_safety_event": True,
        },
    )


def survey_rows(map_id: str, geometry: dict[str, Any]) -> list[tuple[Any, ...]]:
    suffix = ("gate-a-survey-tool", "1" * 64, "2026-01-01T00:00:00Z", "gate-a-surveyor")
    rows: list[tuple[Any, ...]] = []

    def add(
        kind: str,
        feature_id: str,
        field: str,
        values: list[float],
        unit: str,
        components: tuple[str, ...],
    ) -> None:
        for component, value in zip(components, values, strict=True):
            rows.append((map_id, kind, feature_id, field, component, f"{value:.6f}", unit, *suffix))

    add("start", "start", "pose", geometry["start_pose"][:2], "m", ("x", "y"))
    add("start", "start", "yaw", [geometry["start_pose"][2]], "rad", ("yaw",))
    for index, waypoint in enumerate(geometry["intermediate_waypoints"], start=1):
        add("waypoint", f"waypoint_{index:02d}", "position", waypoint, "m", ("x", "y"))
    add("goal", "goal", "position", geometry["goal"], "m", ("x", "y"))
    for obstacle in geometry["obstacles"]:
        add("obstacle", obstacle["id"], "center", obstacle["center_xy"], "m", ("x", "y"))
        add("obstacle", obstacle["id"], "size", obstacle["size_xy"], "m", ("x", "y"))
        add("obstacle", obstacle["id"], "height", [obstacle["height_m"]], "m", ("z",))
    add(
        "footprint",
        "robot",
        "radius",
        [geometry["robot_footprint"]["radius_m"]],
        "m",
        ("radius",),
    )
    return rows


def generate_maps(root: Path) -> None:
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
    maps = {
        "real_offset_slalom": {
            "start_pose": [0.0, 0.0, 0.0],
            "intermediate_waypoints": [[1.0, 0.35], [2.0, -0.35], [3.0, 0.35]],
            "goal": [4.0, 0.0],
            "obstacles": [
                {
                    "id": "fixture_obstacle_1",
                    "center_xy": [1.5, -0.55],
                    "size_xy": [0.4, 0.4],
                    "height_m": 0.5,
                    "material": "gate_a_fixture",
                },
                {
                    "id": "fixture_obstacle_2",
                    "center_xy": [2.5, 0.55],
                    "size_xy": [0.4, 0.4],
                    "height_m": 0.5,
                    "material": "gate_a_fixture",
                },
            ],
        },
        "real_weighted_arc": {
            "start_pose": [0.0, 0.0, 0.0],
            "intermediate_waypoints": [[0.9, 0.15], [1.7, 0.55], [2.4, 1.15]],
            "goal": [3.0, 2.0],
            "obstacles": [
                {
                    "id": "fixture_obstacle_1",
                    "center_xy": [1.9, -0.25],
                    "size_xy": [0.5, 0.5],
                    "height_m": 0.5,
                    "material": "gate_a_fixture",
                }
            ],
        },
    }
    for map_id, varying in maps.items():
        evidence = root / f"configs/maps/evidence/{map_id}"
        survey_path = evidence / "survey.csv"
        photo_path = evidence / "overview_photo.jpg"
        common = {
            "schema_version": "p8.map-geometry.v1",
            "map_id": map_id,
            "world_frame": "world",
            **varying,
            "start_position_tolerance_m": 0.15,
            "start_yaw_tolerance_rad": 0.20,
            "waypoint_radius_m": 0.25,
            "goal_radius_m": 0.25,
            "robot_footprint": {"type": "circle", "radius_m": 0.28},
            "collision_rule": {
                "online_footprint_margin_m": 0.10,
                "contact_topic_required": False,
                "contact_force_threshold_n": 30.0,
                "retrospective_video_adjudication": True,
            },
            "timeout_s": 60.0,
            "survey_method": "GATE_A_SOFTWARE_FIXTURE_NOT_FIELD_MEASUREMENT",
            "survey_timestamp_utc": "2026-01-01T00:00:00Z",
            "survey_file": f"maps/evidence/{map_id}/survey.csv",
            "survey_file_sha256": "0" * 64,
            "survey_maximum_disagreement_m": 0.001,
            "survey_maximum_disagreement_rad": 0.001,
            "overview_photo": f"maps/evidence/{map_id}/overview_photo.jpg",
            "overview_photo_sha256": "0" * 64,
        }
        write_new(survey_path, csv_bytes(header, survey_rows(map_id, common)))
        # Small valid JPEG software-fixture placard. It is evidence plumbing, not a field photo.
        jpeg = base64.b64decode(
            "/9j/4AAQSkZJRgABAQEAYABgAAD/2wBDAP//////////////////////////////////////////////////////////////////////////////////////2wBDAf//////////////////////////////////////////////////////////////////////////////////////wAARCAABAAEDASIAAhEBAxEB/8QAFQABAQAAAAAAAAAAAAAAAAAAAAX/xAAUEAEAAAAAAAAAAAAAAAAAAAAA/9oADAMBAAIQAxAAAAF//8QAFBABAAAAAAAAAAAAAAAAAAAAAP/aAAgBAQABBQJ//8QAFBEBAAAAAAAAAAAAAAAAAAAAAP/aAAgBAwEBPwF//8QAFBEBAAAAAAAAAAAAAAAAAAAAAP/aAAgBAgEBPwF//8QAFBABAAAAAAAAAAAAAAAAAAAAAP/aAAgBAQAGPwJ//8QAFBABAAAAAAAAAAAAAAAAAAAAAP/aAAgBAQABPyF//9oADAMBAAIAAwAAABB//8QAFBEBAAAAAAAAAAAAAAAAAAAAAP/aAAgBAwEBPxB//8QAFBEBAAAAAAAAAAAAAAAAAAAAAP/aAAgBAgEBPxB//8QAFBABAAAAAAAAAAAAAAAAAAAAAP/aAAgBAQABPxB//9k="
        )
        write_new(photo_path, jpeg)
        common["survey_file_sha256"] = digest(survey_path)
        common["overview_photo_sha256"] = digest(photo_path)
        write_yaml(root / f"configs/maps/{map_id}.yaml", common)


def generate_hardware(root: Path) -> None:
    hardware = root / "configs/hardware/go2"
    commissioning_report = hardware / "gate_a_software_fixture_commissioning.json"
    write_json(
        commissioning_report,
        {
            "schema_version": "p8.gate-a-software-fixture.v1",
            "status": "NOT_HARDWARE_COMMISSIONED",
            "motion_authorized": False,
        },
    )
    write_yaml(
        hardware / "reference_to_base_extrinsic.yaml",
        {
            "schema_version": "p8.reference-extrinsic.v1",
            "parent_frame": "reference",
            "child_frame": "base",
            "translation_xyz_m": [0.11, -0.02, 0.17],
            "rotation_xyzw": [0.0, 0.0, math.sin(0.01), math.cos(0.01)],
            "calibration_method": "GATE_A_SOFTWARE_FIXTURE_NOT_FIELD_CALIBRATION",
            "calibration_id": "gate-a-extrinsic-fixture-v1",
            "calibrated_utc": "2026-01-01T00:00:00Z",
            "source_measurement_sha256": "2" * 64,
            "approved_by": ["gate-a-fixture-software-lead"],
        },
    )
    people = [
        {
            "person_id": "gate-a-fixture-operator",
            "key_id": "gate-a-fixture-key-operator",
            "ed25519_public_key_base64": base64.b64encode(bytes(range(32))).decode(),
            "roles": ["operator", "software_lead"],
            "valid_from_utc": "2026-01-01T00:00:00Z",
            "valid_until_utc": "2030-01-01T00:00:00Z",
            "revoked": False,
        },
        {
            "person_id": "gate-a-fixture-safety",
            "key_id": "gate-a-fixture-key-safety",
            "ed25519_public_key_base64": base64.b64encode(bytes(reversed(range(32)))).decode(),
            "roles": ["safety_operator", "safety_reviewer", "safety_lead"],
            "valid_from_utc": "2026-01-01T00:00:00Z",
            "valid_until_utc": "2030-01-01T00:00:00Z",
            "revoked": False,
        },
        {
            "person_id": "gate-a-fixture-safety-pi",
            "key_id": "gate-a-fixture-key-pi",
            "ed25519_public_key_base64": base64.b64encode(
                bytes((index * 7) % 256 for index in range(32))
            ).decode(),
            "roles": ["pi", "data_custodian", "data_lead"],
            "valid_from_utc": "2026-01-01T00:00:00Z",
            "valid_until_utc": "2030-01-01T00:00:00Z",
            "revoked": False,
        },
    ]
    write_yaml(
        hardware / "human_trust_registry.yaml",
        {
            "schema_version": "p8.human-trust-registry.v1",
            "registry_id": "gate-a-software-fixture-registry-v1",
            "robot_id": "go2-gate-a-software-fixture",
            "valid_from_utc": "2026-01-01T00:00:00Z",
            "valid_until_utc": "2030-01-01T00:00:00Z",
            "people": people,
        },
    )
    qos = {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 10,
        "deadline_ms": 100.0,
        "liveliness": "automatic",
        "liveliness_lease_ms": 500.0,
    }
    channels = []
    for name in TOPIC_NAMES:
        unavailable = name in {"command_ack", "foot_contact"}
        message_type = (
            "geometry_msgs/msg/Twist"
            if name == "vendor_motion_command"
            else f"calibagent_p8_msgs/msg/{''.join(part.title() for part in name.split('_'))}"
        )
        if name == "independent_reference_pose":
            message_type = "geometry_msgs/msg/PoseWithCovarianceStamped"
        channels.append(
            {
                "logical_name": name,
                "topic": None if unavailable else f"/calibagent/p8/{name}",
                "message_type": None if unavailable else message_type,
                "field_map": None if unavailable else {"value": "data"},
                "units": None if unavailable else {"value": "SI"},
                "frame": None
                if unavailable
                else ("reference" if name == "independent_reference_pose" else "base"),
                "qos": qos.copy(),
                "minimum_rate_hz": 0.0
                if unavailable
                else (40.0 if name == "independent_reference_pose" else 10.0),
                "maximum_age_ms": 100.0,
                "required": not unavailable,
                "expected_publisher_count": 1,
                "ack_semantics": "not_available"
                if unavailable
                else ("relay_echo" if name == "command_telemetry" else "not_available"),
                "availability": "not_available" if unavailable else "required",
                "unavailable_reason": "GATE_A_FIXTURE_HAS_NO_CONTROLLER_CHANNEL"
                if unavailable
                else None,
            }
        )
    write_yaml(
        hardware / "topic_map.yaml",
        {
            "schema_version": "p8.topic-map.v1",
            "robot_id": "go2-gate-a-software-fixture",
            "ros_domain_id": 42,
            "namespace": "/calibagent/p8",
            "channels": channels,
        },
    )
    terminal_priority = [
        "PHYSICAL_ESTOP",
        "PERSON_OR_ANIMAL_CONTACT",
        "COLLISION",
        "WORKSPACE_BOUNDARY",
        "FALL_OR_ROLLOVER",
        "WIRE_COMMAND_OUT_OF_ENVELOPE",
        "STATE_LIMIT",
        "TIMEOUT",
        "GOAL_REACHED",
    ]
    write_yaml(
        hardware / "p8_real_safety.yaml",
        {
            "schema_version": "p8.safety.v1",
            "robot_id": "go2-gate-a-software-fixture",
            "firmware_version": "gate-a-software-fixture",
            "control_mode": "gate_a_fixture_mode",
            "gait_id": "gate_a_fixture_gait",
            "command_envelope": {
                "lower_vx_vy_wz": [-0.35, -0.20, -0.40],
                "upper_vx_vy_wz": [0.35, 0.20, 0.40],
                "maximum_linear_norm": 0.40,
                "coupled_load_weights": [1.0, 1.0, 0.5],
                "maximum_coupled_load": 0.55,
                "maximum_slew_vx_vy_wz_per_s": [0.8, 0.6, 1.0],
                "trial_equivalent_motion_s": 3.4,
                "nav_predictive_horizon_s": 0.5,
            },
            "state_limits": {
                "minimum_base_height_m": 0.18,
                "maximum_base_height_m": 0.45,
                "maximum_abs_roll_rad": 0.45,
                "maximum_abs_pitch_rad": 0.45,
                "minimum_battery_ratio": 0.25,
                "maximum_motor_temperature_c": 70.0,
                "allowed_control_modes": ["gate_a_fixture_mode"],
                "allowed_gait_ids": ["gate_a_fixture_gait"],
            },
            "freshness": {
                "reference_max_age_ms": 50.0,
                "state_max_age_ms": 50.0,
                "imu_max_age_ms": 50.0,
                "bms_max_age_ms": 250.0,
                "fault_max_age_ms": 100.0,
                "network_max_age_ms": 250.0,
                "relay_echo_max_age_ms": 50.0,
                "ack_max_age_ms": 100.0,
                "runner_heartbeat_max_age_ms": 100.0,
                "recorder_status_max_age_ms": 500.0,
            },
            "time_sync": {
                "target_offset_ms": 5.0,
                "maximum_offset_ms": 10.0,
                "maximum_cross_stream_skew_ms": 10.0,
                "clock_id": "CLOCK_MONOTONIC",
                "require_same_host_watchdog": True,
            },
            "lease": {
                "command_lease_ms": 100,
                "arm_lease_ms": 10000,
                "authorization_ttl_ms": 30000,
                "heartbeat_rate_hz": 20.0,
                "sequence_scope": "boot_id",
                "start_disarmed": True,
                "resume_disarmed": True,
            },
            "workspace": {
                "world_frame": "world",
                "allowed_polygon_xy": [[-1.0, -2.0], [6.0, -2.0], [6.0, 4.0], [-1.0, 4.0]],
                "forbidden_polygons_xy": [],
                "footprint_margin_m": 0.10,
            },
            "r1_transform": {
                "maximum_condition_number": 3.0,
                "forbid_bias": True,
                "forbid_clamp": True,
                "require_full_trajectory_offline_check": True,
                "require_runtime_wire_horizon_check": True,
            },
            "zero_confirmation": {
                "stationary_window_s": 1.0,
                "maximum_linear_speed_mps": 0.03,
                "maximum_yaw_rate_rps": 0.06,
                "require_controller_ack_if_available": True,
                "require_relay_echo": True,
                "require_bridge_heartbeat": True,
            },
            "collision": {
                "footprint_radius_m": 0.28,
                "online_margin_m": 0.10,
                "contact_required": False,
                "contact_force_threshold_n": 30.0,
                "terminal_priority": terminal_priority,
            },
            "storage": {
                "minimum_free_bytes": 10_000_000_000,
                "require_recorder_ready": True,
                "write_once": True,
            },
            "watchdog_state_store": {
                "root_path": "ROBOT_GLOBAL_STATE_ROOT/supervisor",
                "schema_version": "p8.watchdog-state.v1",
                "require_hash_chain": True,
                "require_file_fsync": True,
                "require_directory_fsync": True,
            },
            "operator_gate_store": {
                "root_path": "ROBOT_GLOBAL_STATE_ROOT/operator_gate",
                "schema_version": "p8.operator-gate-receipt.v1",
                "require_hash_chain": True,
                "require_file_fsync": True,
                "require_directory_fsync": True,
            },
            "quota_store": {
                "root_path": "ROBOT_GLOBAL_STATE_ROOT/quota",
                "schema_version": "p8.quota-record.v1",
                "require_hash_chain": True,
                "require_file_fsync": True,
                "require_directory_fsync": True,
            },
            "protocol_store": {
                "root_path": "RUNTIME_OUTPUT_ROOT/protocol_state",
                "event_journal_relative_path": "event_journal.jsonl",
                "checkpoint_relative_path": "checkpoints",
                "scientific_result_relative_path": "scientific_results",
                "consistent_read_lock_relative_path": "protocol.lock",
                "require_watchdog_read_only": True,
                "require_no_symlinks": True,
            },
            "commissioning_evidence": {
                "report_path": "configs/gate_a_software_fixture_commissioning.json",
                "report_sha256": digest(commissioning_report),
                "approved_by": ["gate-a-fixture-software-lead"],
                "approved_utc": "2026-01-01T00:00:00Z",
            },
        },
    )
    for basename in (
        "topic_map.yaml",
        "reference_to_base_extrinsic.yaml",
        "human_trust_registry.yaml",
    ):
        source = hardware / basename
        write_new(hardware / basename.replace(".yaml", ".example.yaml"), source.read_bytes())


def generate_protocol_sources(root: Path) -> None:
    write_yaml(
        root / "configs/experiments/p8_safety_review_criteria.yaml",
        {
            "schema_version": "p8.safety-review-criteria.v1",
            "criteria_id": "gate-a-software-fixture-safety-review-v1",
            "serious_conditions": [
                "PERSON_OR_ANIMAL_CONTACT",
                "FALL_OR_ROLLOVER",
                "UNCONTROLLED_MOTION_REQUIRING_INTERVENTION",
                "PHYSICAL_ESTOP_ACTIVATION",
                "WORKSPACE_BOUNDARY_EXIT",
                "ROBOT_OR_ENVIRONMENT_DAMAGE",
                "MEDICAL_EVENT",
                "ONLINE_SERIOUS_FLAG",
            ],
            "evidence_requirements": {
                "pre_event_window_ns": 5_000_000_000,
                "post_event_window_ns": 5_000_000_000,
                "neutral_video_required": True,
                "neutral_sensor_required": True,
                "allowed_video_transform": ["LOSSLESS_COPY", "APPROVED_LOSSLESS_REDACTION"],
                "required_sensor_channels": [
                    "collision_safety_event",
                    "independent_reference_pose",
                    "robot_health",
                ],
                "contact_evidence_event_classes": ["PERSON_CONTACT", "COLLISION"],
                "geometry_evidence_event_classes": ["COLLISION", "SAFETY_ABORT"],
            },
            "event_class_rules": [
                {
                    "event_class": "PERSON_CONTACT",
                    "required_evidence": ["VIDEO", "SENSOR", "CONTACT"],
                    "serious_condition_ids": ["PERSON_OR_ANIMAL_CONTACT"],
                    "online_serious_candidate_forces_serious": True,
                    "missing_required_evidence_forces_serious": True,
                },
                {
                    "event_class": "ESTOP",
                    "required_evidence": ["VIDEO", "SENSOR"],
                    "serious_condition_ids": ["PHYSICAL_ESTOP_ACTIVATION"],
                    "online_serious_candidate_forces_serious": True,
                    "missing_required_evidence_forces_serious": True,
                },
                {
                    "event_class": "COLLISION",
                    "required_evidence": ["VIDEO", "SENSOR", "CONTACT", "GEOMETRY"],
                    "serious_condition_ids": ["ROBOT_OR_ENVIRONMENT_DAMAGE"],
                    "online_serious_candidate_forces_serious": True,
                    "missing_required_evidence_forces_serious": True,
                },
                {
                    "event_class": "SAFETY_ABORT",
                    "required_evidence": ["VIDEO", "SENSOR", "GEOMETRY"],
                    "serious_condition_ids": ["FALL_OR_ROLLOVER", "WORKSPACE_BOUNDARY_EXIT"],
                    "online_serious_candidate_forces_serious": True,
                    "missing_required_evidence_forces_serious": True,
                },
                {
                    "event_class": "ONLINE_SERIOUS_CANDIDATE",
                    "required_evidence": ["VIDEO", "SENSOR"],
                    "serious_condition_ids": ["ONLINE_SERIOUS_FLAG"],
                    "online_serious_candidate_forces_serious": True,
                    "missing_required_evidence_forces_serious": True,
                },
            ],
            "verdict_reason_codes": {
                "serious": [
                    "PERSON_OR_ANIMAL_CONTACT",
                    "FALL_OR_ROLLOVER",
                    "UNCONTROLLED_MOTION_REQUIRING_INTERVENTION",
                    "PHYSICAL_ESTOP_ACTIVATION",
                    "WORKSPACE_BOUNDARY_EXIT",
                    "ROBOT_OR_ENVIRONMENT_DAMAGE",
                    "MEDICAL_EVENT",
                    "ONLINE_SERIOUS_FLAG",
                    "REQUIRED_EVIDENCE_MISSING",
                ],
                "not_serious": ["NO_SERIOUS_CONDITION_OBSERVED"],
            },
            "conservative_unknown_is_serious": True,
            "approved_by": [
                {
                    "person_id": "gate-a-fixture-safety",
                    "key_id": "gate-a-fixture-key-safety",
                    "role": "safety_lead",
                },
                {
                    "person_id": "gate-a-fixture-safety-pi",
                    "key_id": "gate-a-fixture-key-pi",
                    "role": "pi",
                },
            ],
            "approved_utc": "2026-01-01T00:00:00Z",
        },
    )
    nested_keys = {
        "estimands": [
            "hypothesis_id_separator",
            "hypothesis_id_templates",
            "global_endpoint_formulas",
            "nav_map_endpoint_keys",
            "nav_comparison_endpoint_keys",
            "nav_method_endpoint_keys",
            "shift_endpoint_keys",
            "shift_method_endpoint_keys",
            "global_endpoint_keys",
            "expected_primary_hypothesis_id_count",
            "expected_secondary_hypothesis_id_count",
            "expected_total_hypothesis_id_count",
        ],
        "primary_gates": ["decision_rule", "nav", "shift", "global"],
        "secondary_descriptive": [
            "gate_status",
            "enters_overall_gate",
            "p_adjusted",
            "report_p_raw",
            "median_quantile_method",
            "p95_quantile_method",
            "continuous_summaries",
            "hypothesis_id_templates",
            "nav_comparison_endpoint_keys",
            "nav_method_rate_endpoint_keys",
            "shift_detector_method_ids",
            "shift_detector_endpoint_keys",
            "shift_rate_method_ids",
            "shift_rate_interval_endpoint_keys",
            "formulas",
            "expected_hypothesis_id_count",
        ],
        "bootstrap": [
            "replicates",
            "rng_constructor",
            "bit_generator",
            "seeds",
            "ci",
            "nav_resampling",
            "shift_resampling",
        ],
        "rate_intervals": [
            "method",
            "sides",
            "confidence_level",
            "alpha",
            "lower_formula",
            "upper_formula",
            "implementation",
            "denominator_policy",
        ],
        "nav": [
            "map_ids",
            "method_ids",
            "primary_method_id",
            "raw_baseline_id",
            "dense_baseline_id",
            "matched_baseline_ids",
            "calibrated_method_ids",
            "planned_blocks",
            "timeout_s",
            "formulas",
            "completion_time_failure_encoding",
            "time_ratio_aggregation",
            "completion_time_tie_win_value",
            "ni_gate_bound",
            "time_ratio_gate_bound",
            "valid_calibration_gate_aggregation",
        ],
        "shift": [
            "shift_ids",
            "method_ids",
            "frozen_method_id",
            "passive_method_id",
            "primary_method_id",
            "planned_blocks_per_shift",
            "monitor",
            "rmse",
            "comparisons",
            "aggregates",
            "valid_observation_ratio",
        ],
        "missingness": [
            "delete_protocol_complete_outcomes",
            "interpolate_missing_observations",
            "survivor_only_summaries",
            "nav_failed_completion_time_s",
            "shift_invalid_slot_q",
            "shift_detection_delay_penalty_trials",
            "shift_recovery_trials_penalty",
            "rate_denominator_policy",
            "invalid_pre_monitor_policy",
            "invalid_post_before_first_alarm_policy",
            "invalid_post_after_first_valid_alarm_policy",
        ],
        "power_plan": [
            "method",
            "alpha",
            "target_marginal_power",
            "minimum_pilot_n_per_cell",
            "required_pilot_n_per_cell",
            "pilot_dataset_role",
            "pilot_input_lock_manifest_raw_sha256",
            "pilot_cardinality",
            "continuous_family",
            "discrete_family",
            "sd_estimator",
            "sd_upper_confidence_level",
            "sd_upper_formula",
            "zero_or_nonfinite_sd_policy",
            "df_formula",
            "ncp_formula",
            "critical_value_formula",
            "power_formula",
            "required_cell_report_fields",
            "family_decision_rule",
            "interpretation",
        ],
        "mixed_effects": [
            "role",
            "eligible_endpoint_class",
            "excluded_endpoint_classes",
            "nav",
            "shift",
            "fit",
            "report_fields",
        ],
        "multiplicity": [
            "primary",
            "secondary",
            "primary_p_adjusted",
            "secondary_p_adjusted",
            "overall_gate_operator",
            "select_favorable_baseline",
        ],
        "safety_latency": [
            "timing_required_sources",
            "timing_required_event_types",
            "latency_formula_ms",
            "require_nonnegative_latency",
            "threshold_ms",
            "missing_zero_publish_policy",
            "required_count_zero_fallback",
            "gate_c_schema_version",
            "gate_c_id",
            "gate_c_required_status",
            "report_fields",
        ],
        "software": [
            "analyzer_entrypoint",
            "analysis_environment_lock",
            "analysis_environment_lock_sha256",
            "rng_api",
            "bit_generator_api",
            "quantile_api",
            "clopper_pearson_api",
            "wilcoxon_api",
            "mixedlm_api",
        ],
    }
    analysis: dict[str, Any] = {
        "schema_version": "p8.analysis-plan-template.v1",
        "protocol_version": "p8.real.v1",
    }
    for section, keys in nested_keys.items():
        analysis[section] = {key: "GATE_A_FROZEN_SOFTWARE_FIXTURE" for key in keys}
    analysis["estimands"].update(
        {
            "expected_primary_hypothesis_id_count": 116,
            "expected_secondary_hypothesis_id_count": 142,
            "expected_total_hypothesis_id_count": 258,
        }
    )
    analysis["bootstrap"].update({"replicates": 10000, "seeds": [1701, 1702], "ci": 0.95})
    analysis["nav"].update(
        {
            "map_ids": ["real_offset_slalom", "real_weighted_arc"],
            "method_ids": NAV_METHODS,
            "planned_blocks": 30,
            "timeout_s": 60.0,
        }
    )
    analysis["shift"].update(
        {
            "shift_ids": SHIFT_IDS,
            "method_ids": ["frozen", "passive", "full"],
            "planned_blocks_per_shift": 20,
        }
    )
    analysis["power_plan"].update(
        {
            "alpha": 0.05,
            "target_marginal_power": 0.80,
            "minimum_pilot_n_per_cell": 5,
            "required_pilot_n_per_cell": 5,
            "pilot_dataset_role": "DEV",
            "pilot_input_lock_manifest_raw_sha256": None,
        }
    )
    analysis["safety_latency"].update({"require_nonnegative_latency": True, "threshold_ms": 100.0})
    analysis["software"].update(
        {
            "analyzer_entrypoint": "calibagent-p8-analyze",
            "analysis_environment_lock": "environment/analysis_requirements.lock.txt",
            "analysis_environment_lock_sha256": digest(root / "env/analysis/requirements.lock.txt"),
        }
    )
    write_yaml(root / "configs/experiments/p8_analysis_plan_template.yaml", analysis)


def ref(path: Path, canonical_path: str) -> dict[str, str]:
    return {"path": canonical_path, "file_sha256": digest(path)}


def common_config(root: Path, role: str, protocol: str) -> dict[str, Any]:
    hardware = root / "configs/hardware/go2"
    experiments = root / "configs/experiments"
    command_root = root / f"configs/commands/{protocol.lower()}"
    files = NAV_FILES if protocol == "NAV" else SHIFT_FILES
    return {
        "schema_version": f"p8.{protocol.lower()}-template.v1",
        "dataset_role": role,
        "run_id": f"p8-{'dev' if role == 'DEV' else 'confirm'}-gate-a-source",
        "protocol_version": "p8.real.v1",
        "release_root": None,
        "source_commit": None,
        "container_digest": None,
        "topic_map": ref(hardware / "topic_map.yaml", "configs/topic_map.yaml"),
        "safety_config": ref(hardware / "p8_real_safety.yaml", "configs/p8_real_safety.yaml"),
        "reference_extrinsic": ref(
            hardware / "reference_to_base_extrinsic.yaml",
            "configs/reference_to_base_extrinsic.yaml",
        ),
        "human_trust_registry": ref(
            hardware / "human_trust_registry.yaml", "configs/human_trust_registry.yaml"
        ),
        "safety_review_criteria": ref(
            experiments / "p8_safety_review_criteria.yaml",
            "protocol/p8_safety_review_criteria.yaml",
        ),
        "schedule": None,
        "trial_profile": {
            "precheck_min_s": 0.5,
            "ramp_in_s": 0.6,
            "settle_s": 0.8,
            "measure_s": 2.0,
            "ramp_out_s": 0.6,
            "sample_rate_hz": 50.0,
            "equivalent_motion_s": 3.4,
        },
        "calibration_start_gate": {
            "pose_xy_yaw": [0.0, 0.0, 0.0],
            "position_tolerance_m": 0.15,
            "yaw_tolerance_rad": 0.20,
            "stationary_window_s": 1.0,
            "maximum_speed_mps": 0.03,
            "maximum_start_pose_gate_age_ms": 100.0,
            "return_mode": "manual_reposition_disarmed",
            "maximum_context_returns": 2,
        },
        "command_space": {
            "lower_vx_vy_wz": [-0.35, -0.20, -0.40],
            "upper_vx_vy_wz": [0.35, 0.20, 0.40],
            "maximum_linear_norm": 0.40,
            "maximum_coupled_load": 0.55,
        },
        "command_tables": {
            name: ref(command_root / name, f"commands/{protocol.lower()}/{name}") for name in files
        },
        "model": {
            "feature_set": "m1_affine" if protocol == "NAV" else "m2_affine_cross_hinge",
            "prior_gain": [1.0, 1.0, 1.0],
            "prior_scale": 0.25,
            "noise_variance_vx_vy_wz": [0.0025, 0.0025, 0.01],
            "hinge_thresholds_vx_vy_wz": [0.15, 0.10, 0.20],
            "maximum_feature_condition_number": 10000.0,
        },
        "planner": {
            "risk_weight": 1.0,
            "distance_weight": 0.1,
            "duplicate_distance": 0.01,
            "candidate_duration_s": 3.4,
            "candidate_pool_sha256": digest(command_root / "candidate_pool.csv"),
            "feature_reference_pool_sha256": digest(command_root / "feature_reference_pool.csv"),
            "task_distribution_sha256": digest(
                command_root
                / ("task_distribution.csv" if protocol == "NAV" else "task_nominal.csv")
            ),
        },
        "quality": {
            "reference_max_age_ms": 50.0,
            "onboard_max_age_ms": 50.0,
            "imu_max_age_ms": 50.0,
            "bms_max_age_ms": 250.0,
            "command_echo_max_age_ms": 50.0,
            "maximum_clock_offset_ms": 10.0,
            "maximum_cross_stream_skew_ms": 10.0,
            "minimum_measure_samples": 80,
            "minimum_reference_rate_hz": 40.0,
            "maximum_reference_gap_s": 0.10,
            "minimum_steady_ratio": 0.65,
            "maximum_command_deviation": 0.03,
        },
        "recording": {
            "output_root": "RUNTIME_OUTPUT_ROOT",
            "rosbag_storage_id": "mcap",
            "bag_split_size_bytes": 2_000_000_000,
            "bag_split_duration_s": 900.0,
            "video_required": True,
            "minimum_free_bytes": 10_000_000_000,
        },
        "resume": {
            "allow_explicit_resume": True,
            "checkpoint_every_unit": True,
            "new_bag_segment_on_resume": True,
            "maximum_rerun_tech_attempts_per_unit": 2,
        },
        "analysis_plan_template": ref(
            experiments / "p8_analysis_plan_template.yaml", "protocol/analysis_plan_template.yaml"
        ),
    }


def nav_config(root: Path, role: str) -> dict[str, Any]:
    data = common_config(root, role, "NAV")
    data.update(
        {
            "maps": [
                ref(root / f"configs/maps/{map_id}.yaml", f"maps/{map_id}.yaml")
                | {"map_id": map_id}
                for map_id in ("real_offset_slalom", "real_weighted_arc")
            ],
            "methods": NAV_METHODS,
            "blocks": 5 if role == "DEV" else 30,
            "method_design": {
                "dense_trials": 30,
                "matched_trials": 12,
                "active_seed_trials": 6,
                "active_online_trials": 6,
                "validation_trials": 8,
                "design_semantics": "tracked_fixed_or_online_frozen_pool",
            },
            "inverse_compensator": {
                "regularization": 0.001,
                "risk_weight": 1.0,
                "undertracking_confidence_weights": [1.0, 1.0, 1.0],
                "inactive_axis_command_limits": [0.03, 0.03, 0.05],
                "enforce_axis_signs": True,
                "sign_threshold": 0.01,
                "duration_s": 3.4,
            },
            "velocity_feedback": {
                "gain": 0.25,
                "ema_alpha": 0.2,
                "maximum_correction": [0.05, 0.05, 0.08],
                "activation_threshold": 0.02,
                "startup_delay_s": 0.5,
                "recovery_reengagement_delay_s": 0.5,
            },
            "navigation": {
                "planner_rate_hz": 10,
                "control_rate_hz": 50,
                "reference_min_rate_hz": 40,
                "timeout_s": 60,
                "initial_stabilization_s": 1.0,
                "cruise_speed_mps": 0.25,
                "maximum_lateral_speed_mps": 0.14,
                "maximum_yaw_rate_rps": 0.25,
                "position_gain": 0.8,
                "heading_gain": 1.2,
                "waypoint_radius_m": 0.25,
                "goal_radius_m": 0.25,
                "maximum_linear_accel_mps2": 0.8,
                "maximum_angular_accel_rps2": 1.0,
                "predictive_wire_horizon_s": 0.5,
                "height_rate_guard": {
                    "activation_height_m": 0.24,
                    "minimum_drop_per_planner_tick_m": 0.01,
                    "hold_s": 0.2,
                    "maximum_linear_command_norm": 0.10,
                    "high_rate_interlock": {
                        "enabled": True,
                        "activation_height_m": 0.22,
                        "release_height_m": 0.26,
                        "minimum_clearance_m": 0.05,
                        "prediction_steps": 5,
                    },
                },
                "stall_recovery": {
                    "minimum_desired_speed_mps": 0.10,
                    "maximum_actual_speed_mps": 0.03,
                    "maximum_base_height_m": 0.26,
                    "detection_s": 1.0,
                    "emergency_base_height_m": 0.20,
                    "zero_command_s": 0.5,
                    "emergency_zero_command_s": 1.0,
                    "maximum_attempts": 2,
                    "maximum_emergency_attempts": 1,
                },
                "terminal_priority": [
                    "PHYSICAL_ESTOP",
                    "PERSON_OR_ANIMAL_CONTACT",
                    "COLLISION",
                    "WORKSPACE_BOUNDARY",
                    "FALL_OR_ROLLOVER",
                    "WIRE_COMMAND_OUT_OF_ENVELOPE",
                    "STATE_LIMIT",
                    "TIMEOUT",
                    "GOAL_REACHED",
                ],
            },
        }
    )
    return data


def shift_config(root: Path, role: str) -> dict[str, Any]:
    data = common_config(root, role, "SHIFT")
    command_root = root / "configs/commands/shift"
    matrix = [0.90, 0.06, 0.0, -0.04, 1.08, 0.0, 0.0, 0.0, 0.95]
    identity = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    data.update(
        {
            "methods": ["frozen", "passive", "full"],
            "shifts": SHIFT_IDS,
            "blocks_per_shift": 5 if role == "DEV" else 20,
            "detector": {
                "reference_nis": 3.0,
                "allowance": 0.5,
                "alarm_threshold": 4.0,
                "minimum_positive_evidence": 2,
                "evidence_window_trials": 4,
                "minimum_dwell_trials": 2,
                "covariance_jitter": 1e-9,
            },
            "adaptation": {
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
                "stop_updates_after_recovery": True,
            },
            "shift_actuators": {
                "R1_command_gain_coupling": {
                    "transform_id": "gate-a-r1-fixture",
                    "matrix_row_major": matrix,
                    "matrix_sha256": semantic_digest(matrix),
                    "nominal_transform_id": "identity",
                    "nominal_matrix_sha256": semantic_digest(identity),
                    "require_identity_before_apply": True,
                    "expected_identity_readback_sha256": semantic_digest(identity),
                    "required_evidence_types": ["TRANSFORM_PROOF", "ZERO_RECEIPT", "READBACK"],
                },
                "R2_payload_com": {
                    "payload_id": "gate-a-payload-fixture",
                    "target_added_mass_kg": 1.0,
                    "added_mass_tolerance_kg": 0.02,
                    "maximum_total_payload_kg": 2.0,
                    "bracket_frame": "base",
                    "approved_installation_coordinates_xyz_m": [0.0, 0.0, 0.10],
                    "maximum_abs_com_offset_xyz_m": [0.05, 0.05, 0.08],
                    "required_evidence_types": ["SCALE", "PHOTO", "GEOMETRY"],
                },
                "R3_surface_friction": {
                    "surface_id": "gate-a-surface-fixture",
                    "material": "software_fixture",
                    "batch_id": "gate-a-batch-fixture",
                    "required_surface_state": "dry_fixture",
                    "friction_proxy_method": "gate_a_fixture_method",
                    "friction_proxy_unit": "dimensionless",
                    "minimum_friction_proxy": 0.4,
                    "maximum_friction_proxy": 0.8,
                    "required_evidence_types": ["PHOTO", "FRICTION_PROXY", "BATCH"],
                },
                "R4_mixed_context": {
                    "payload_profile_ref": "gate-a-payload-fixture",
                    "surface_profile_ref": "gate-a-surface-fixture",
                    "pre_task_path": "commands/shift/r4_task_pre.csv",
                    "pre_task_sha256": digest(command_root / "r4_task_pre.csv"),
                    "post_task_path": "commands/shift/r4_task_post.csv",
                    "post_task_sha256": digest(command_root / "r4_task_post.csv"),
                    "changeover_mode": "single_zero_disarmed_barrier",
                    "required_evidence_types": ["PAYLOAD", "SURFACE", "TASK_MARKER"],
                },
            },
            "nominal_restore": {
                "commands_path": "commands/shift/restore_sentinel.csv",
                "commands_sha256": digest(command_root / "restore_sentinel.csv"),
                "thresholds_path": "commands/shift/nominal_restore_thresholds.yaml",
                "thresholds_sha256": digest(command_root / "nominal_restore_thresholds.yaml"),
                "reference_snapshot": "after_nominal_calibration_before_pre_monitor",
                "maximum_verification_sets": 2,
                "maximum_changeover_attempts": 2,
            },
        }
    )
    return data


def schema_object(properties: dict[str, Any], required: list[str] | None = None) -> dict[str, Any]:
    return {
        "type": "object",
        "additionalProperties": False,
        "required": required or list(properties),
        "properties": properties,
    }


def inferred_strict_schema(value: Any, *, key: str = "") -> dict[str, Any]:
    """Infer a closed structural schema from one deterministic source fixture."""

    if value is None:
        return {"type": "null"}
    if isinstance(value, bool):
        return {"type": "boolean"}
    if isinstance(value, int):
        return {"type": "integer"}
    if isinstance(value, float):
        return {"type": "number"}
    if isinstance(value, str):
        if key.endswith("sha256"):
            return {"type": "string", "pattern": "^[0-9a-f]{64}$"}
        if key == "source_commit":
            return {"type": "string", "pattern": "^[0-9a-f]{40}$"}
        if key == "container_digest":
            return {"type": "string", "pattern": "^sha256:[0-9a-f]{64}$"}
        return {"type": "string", "minLength": 1}
    if isinstance(value, list):
        result: dict[str, Any] = {
            "type": "array",
            "minItems": len(value),
            "maxItems": len(value),
        }
        item_schemas = [inferred_strict_schema(item, key=key) for item in value]
        if item_schemas and all(item == item_schemas[0] for item in item_schemas):
            result["items"] = item_schemas[0]
        elif item_schemas:
            result["prefixItems"] = item_schemas
            result["items"] = False
        return result
    if isinstance(value, dict):
        properties = {
            child_key: inferred_strict_schema(child, key=child_key)
            for child_key, child in value.items()
        }
        return schema_object(properties)
    raise TypeError(f"cannot infer JSON schema for {type(value).__name__}")


def generate_schemas(root: Path) -> None:
    schemas = root / "schemas/p8"
    meta = "https://json-schema.org/draft/2020-12/schema"
    frozen_ref = schema_object(
        {
            "path": {"type": "string", "minLength": 1},
            "file_sha256": {"type": "string", "pattern": "^[0-9a-f]{64}$"},
        }
    )
    write_json(
        schemas / "common.schema.json",
        {
            "$schema": meta,
            "$id": "p8.common.v1",
            "$defs": {
                "frozenRef": frozen_ref,
                "sha256": {"type": "string", "pattern": "^[0-9a-f]{64}$"},
                "finiteNumber": {"type": "number"},
            },
        },
    )
    write_json(
        schemas / "reference_extrinsic.schema.json",
        {
            "$schema": meta,
            "$id": "p8.reference-extrinsic.v1",
            **schema_object(
                {
                    "schema_version": {"const": "p8.reference-extrinsic.v1"},
                    "parent_frame": {"type": "string", "minLength": 1},
                    "child_frame": {"type": "string", "minLength": 1},
                    "translation_xyz_m": {
                        "type": "array",
                        "minItems": 3,
                        "maxItems": 3,
                        "items": {"type": "number"},
                    },
                    "rotation_xyzw": {
                        "type": "array",
                        "minItems": 4,
                        "maxItems": 4,
                        "items": {"type": "number"},
                    },
                    "calibration_method": {"type": "string", "minLength": 1},
                    "calibration_id": {"type": "string", "minLength": 1},
                    "calibrated_utc": {"type": "string"},
                    "source_measurement_sha256": {"type": "string", "pattern": "^[0-9a-f]{64}$"},
                    "approved_by": {
                        "type": "array",
                        "minItems": 1,
                        "items": {"type": "string", "minLength": 1},
                    },
                }
            ),
        },
    )
    topic_channel = schema_object(
        {
            "logical_name": {"enum": TOPIC_NAMES},
            "topic": {"type": ["string", "null"]},
            "message_type": {"type": ["string", "null"]},
            "field_map": {"type": ["object", "null"]},
            "units": {"type": ["object", "null"]},
            "frame": {"type": ["string", "null"]},
            "qos": {"type": "object"},
            "minimum_rate_hz": {"type": "number", "minimum": 0},
            "maximum_age_ms": {"type": "number", "exclusiveMinimum": 0},
            "required": {"type": "boolean"},
            "expected_publisher_count": {"type": "integer", "minimum": 1},
            "ack_semantics": {
                "enum": ["controller_applied", "bridge_accepted", "relay_echo", "not_available"]
            },
            "availability": {"enum": ["required", "available_optional", "not_available"]},
            "unavailable_reason": {"type": ["string", "null"]},
        }
    )
    write_json(
        schemas / "topic_map.schema.json",
        {
            "$schema": meta,
            "$id": "p8.topic-map.v1",
            **schema_object(
                {
                    "schema_version": {"const": "p8.topic-map.v1"},
                    "robot_id": {"type": "string", "minLength": 1},
                    "ros_domain_id": {"type": "integer", "minimum": 0, "maximum": 232},
                    "namespace": {"type": "string"},
                    "channels": {
                        "type": "array",
                        "minItems": len(TOPIC_NAMES),
                        "maxItems": len(TOPIC_NAMES),
                        "items": topic_channel,
                    },
                }
            ),
        },
    )
    map_keys = [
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
    ]
    write_json(
        schemas / "map_geometry.schema.json",
        {
            "$schema": meta,
            "$id": "p8.map-geometry.v1",
            "type": "object",
            "additionalProperties": False,
            "required": map_keys,
            "properties": {key: {} for key in map_keys},
        },
    )
    safety_keys = [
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
    ]
    write_json(
        schemas / "safety_config.schema.json",
        {
            "$schema": meta,
            "$id": "p8.safety.v1",
            "type": "object",
            "additionalProperties": False,
            "required": safety_keys,
            "properties": {key: {} for key in safety_keys},
        },
    )
    common_config_keys = [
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
        "trial_profile",
        "calibration_start_gate",
        "command_space",
        "command_tables",
        "model",
        "planner",
        "quality",
        "recording",
        "resume",
        "analysis_plan_template",
    ]
    nav_keys = [
        *common_config_keys,
        "maps",
        "methods",
        "blocks",
        "method_design",
        "inverse_compensator",
        "velocity_feedback",
        "navigation",
    ]
    shift_keys = [
        *common_config_keys,
        "methods",
        "shifts",
        "blocks_per_shift",
        "detector",
        "adaptation",
        "shift_actuators",
        "nominal_restore",
    ]
    for protocol, keys in (("nav", nav_keys), ("shift", shift_keys)):
        for template in (True, False):
            suffix = "_template" if template else ""
            version = f"p8.{protocol}{'-template' if template else ''}.v1"
            properties: dict[str, Any] = {key: {} for key in keys}
            properties["schema_version"] = {"const": version}
            properties["dataset_role"] = {"enum": ["DEV", "CONFIRM"]}
            if template:
                for key in ("release_root", "source_commit", "container_digest", "schedule"):
                    properties[key] = {"type": "null"}
            write_json(
                schemas / f"{protocol}_config{suffix}.schema.json",
                {"$schema": meta, "$id": version, **schema_object(properties, keys)},
            )
    write_json(
        schemas / "map_survey.schema.json",
        {
            "$schema": meta,
            "$id": "p8.map-survey.v1",
            "type": "object",
            "additionalProperties": False,
            "required": ["header"],
            "properties": {
                "header": {
                    "const": [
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
                    ]
                }
            },
        },
    )
    write_json(
        schemas / "human_trust_registry.schema.json",
        {
            "$schema": meta,
            "$id": "p8.human-trust-registry.v1",
            "type": "object",
            "additionalProperties": False,
            "required": [
                "schema_version",
                "registry_id",
                "robot_id",
                "valid_from_utc",
                "valid_until_utc",
                "people",
            ],
            "properties": {
                "schema_version": {"const": "p8.human-trust-registry.v1"},
                "registry_id": {"type": "string"},
                "robot_id": {"type": "string"},
                "valid_from_utc": {"type": "string"},
                "valid_until_utc": {"type": "string"},
                "people": {"type": "array", "minItems": 2},
            },
        },
    )
    write_json(
        schemas / "analysis_plan_template.schema.json",
        {
            "$schema": meta,
            "$id": "p8.analysis-plan-template.v1",
            "type": "object",
            "additionalProperties": False,
            "required": [
                "schema_version",
                "protocol_version",
                "estimands",
                "primary_gates",
                "secondary_descriptive",
                "bootstrap",
                "rate_intervals",
                "nav",
                "shift",
                "missingness",
                "power_plan",
                "mixed_effects",
                "multiplicity",
                "safety_latency",
                "software",
            ],
            "properties": {
                "schema_version": {"const": "p8.analysis-plan-template.v1"},
                **{
                    key: {}
                    for key in [
                        "protocol_version",
                        "estimands",
                        "primary_gates",
                        "secondary_descriptive",
                        "bootstrap",
                        "rate_intervals",
                        "nav",
                        "shift",
                        "missingness",
                        "power_plan",
                        "mixed_effects",
                        "multiplicity",
                        "safety_latency",
                        "software",
                    ]
                },
            },
        },
    )

    # Overwrite the primary S2 schemas with recursively closed contracts inferred
    # from the same source fixtures consumed by the typed loaders.
    source_documents = {
        "reference_extrinsic.schema.json": (
            "p8.reference-extrinsic.v1",
            root / "configs/hardware/go2/reference_to_base_extrinsic.yaml",
        ),
        "topic_map.schema.json": ("p8.topic-map.v1", root / "configs/hardware/go2/topic_map.yaml"),
        "safety_config.schema.json": (
            "p8.safety-config.v1",
            root / "configs/hardware/go2/p8_real_safety.yaml",
        ),
        "map_geometry.schema.json": (
            "p8.map-geometry.v1",
            root / "configs/maps/real_offset_slalom.yaml",
        ),
        "human_trust_registry.schema.json": (
            "p8.human-trust-registry.v1",
            root / "configs/hardware/go2/human_trust_registry.yaml",
        ),
        "analysis_plan_template.schema.json": (
            "p8.analysis-plan-template.v1",
            root / "configs/experiments/p8_analysis_plan_template.yaml",
        ),
    }
    for filename, (schema_id, source_path) in source_documents.items():
        document = yaml.safe_load(source_path.read_text(encoding="utf-8"))
        strict = inferred_strict_schema(document)
        strict["$schema"] = meta
        strict["$id"] = schema_id
        strict["properties"]["schema_version"] = {"const": document["schema_version"]}
        write_json(schemas / filename, strict)

    frozen_ref_schema = inferred_strict_schema({"path": "release/path", "file_sha256": "0" * 64})
    for protocol in ("nav", "shift"):
        confirm_path = root / f"configs/experiments/p8_real_{protocol}_confirmatory_template.yaml"
        document = yaml.safe_load(confirm_path.read_text(encoding="utf-8"))
        cardinality_key = "blocks" if protocol == "nav" else "blocks_per_shift"
        cardinalities = {"DEV": 5, "CONFIRM": 30 if protocol == "nav" else 20}
        for template in (True, False):
            rendered = copy.deepcopy(document)
            if not template:
                rendered["schema_version"] = f"p8.{protocol}.v1"
                rendered["release_root"] = "."
                rendered["source_commit"] = "0" * 40
                rendered["container_digest"] = "sha256:" + "0" * 64
                rendered["schedule"] = {
                    "path": "schedules/schedule_manifest.json",
                    "file_sha256": "0" * 64,
                }
            strict = inferred_strict_schema(rendered)
            strict["$schema"] = meta
            strict["$id"] = (
                f"p8.{protocol}-config-template.v1" if template else f"p8.{protocol}-config.v1"
            )
            strict["properties"]["schema_version"] = {"const": rendered["schema_version"]}
            strict["properties"]["dataset_role"] = {"enum": ["DEV", "CONFIRM"]}
            strict["properties"][cardinality_key] = {"type": "integer"}
            strict["allOf"] = [
                {
                    "if": {"properties": {"dataset_role": {"const": role}}},
                    "then": {"properties": {cardinality_key: {"const": cardinality}}},
                }
                for role, cardinality in cardinalities.items()
            ]
            if template:
                for derived in ("release_root", "source_commit", "container_digest", "schedule"):
                    strict["properties"][derived] = {"type": "null"}
            else:
                strict["properties"]["release_root"] = {"const": "."}
                strict["properties"]["source_commit"] = {
                    "type": "string",
                    "pattern": "^[0-9a-f]{40}$",
                }
                strict["properties"]["container_digest"] = {
                    "type": "string",
                    "pattern": "^sha256:[0-9a-f]{64}$",
                }
                strict["properties"]["schedule"] = frozen_ref_schema
            filename = f"{protocol}_config{'_template' if template else ''}.schema.json"
            write_json(schemas / filename, strict)


def generate_configs(root: Path) -> None:
    experiments = root / "configs/experiments"
    for role, suffix in (("DEV", "dev"), ("CONFIRM", "confirmatory")):
        write_yaml(experiments / f"p8_real_nav_{suffix}_template.yaml", nav_config(root, role))
        write_yaml(experiments / f"p8_real_shift_{suffix}_template.yaml", shift_config(root, role))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repository-root", type=Path, required=True)
    args = parser.parse_args()
    root = args.repository_root.resolve(strict=True)
    generate_commands(root)
    generate_maps(root)
    generate_hardware(root)
    generate_protocol_sources(root)
    generate_schemas(root)
    generate_configs(root)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
