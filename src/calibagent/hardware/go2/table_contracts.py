"""Single source of truth for the eighteen P8 exported-table contracts."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class TableContract:
    filename: str
    columns: tuple[str, ...]
    primary_key: tuple[str, ...]


def _columns(value: str) -> tuple[str, ...]:
    return tuple(item.strip() for item in value.replace("\n", "").split(",") if item.strip())


COMMON_ATTEMPT = _columns(
    """dataset_role,attempt_role,run_id,session_id,block_id,shift_id,map_id,method_id,
    scientific_unit_id,unit_type,attempt_uid,attempt_index,retry_of_attempt_uid,
    selected_for_export,protocol_complete,valid,invalid_reason,
    observation_available,observation_valid,prediction_available"""
)


def _attempt_table(filename: str, suffix: str, primary_key: tuple[str, ...]) -> TableContract:
    return TableContract(filename, COMMON_ATTEMPT + _columns(suffix), primary_key)


TABLE_CONTRACTS = (
    TableContract(
        "session_metadata.csv",
        _columns(
            """dataset_role,run_id,session_id,date_id,start_utc,end_utc,robot_id,robot_model,
            robot_serial,firmware_version,sdk_version,source_commit,container_digest,
            config_sha256,reference_sensor,reference_serial,reference_config_sha256,
            extrinsic_sha256,time_sync_method,time_offset_ms,time_jitter_ms,terrain_id,
            surface_id,payload_total_kg,payload_added_kg,payload_com_x_m,payload_com_y_m,
            gait_id,battery_id,battery_start_ratio,battery_end_ratio,operator_id,
            safety_operator_id,location,weather_or_indoor,floor_temperature_c,notes"""
        ),
        ("dataset_role", "run_id", "session_id"),
    ),
    TableContract(
        "block_schedule_executed.csv",
        _columns(
            """dataset_role,run_id,session_id,block_id,robot_id,date_id,shift_id,schedule_id,
            planned_method_order,executed_method_order,planned_map_order_by_method_json,
            executed_map_order_by_method_json,schedule_seed,schedule_sha256,
            date_order_schedule_sha256,start_utc,end_utc,deviation,approved_deviation_reason"""
        ),
        ("dataset_role", "run_id", "block_id", "shift_id", "schedule_id"),
    ),
    TableContract(
        "attempt_ledger.csv",
        _columns(
            """dataset_role,attempt_role,run_id,session_id,block_id,shift_id,map_id,method_id,
            scientific_unit_id,unit_type,trial_or_episode_id,attempt_uid,attempt_index,
            retry_of_attempt_uid,retry_request_uuid,execution_order,bag_path,video_path,
            start_timestamp_ns,end_timestamp_ns,physical_status,physical_terminal_reason,
            physical_technical_failure_code,physical_measurement_constructed,status,terminal_reason,
            technical_failure_code,algorithm_outcome,posterior_transition_kind,
            posterior_transition_factor,selected_for_export,protocol_complete,valid,invalid_reason,
            observation_available,observation_valid,prediction_available,reference_valid,
            command_log_valid,safety_abort,collision,online_serious_safety_event,
            serious_safety_event,safety_review_commit_sha256,operator_notes"""
        ),
        ("attempt_uid",),
    ),
    _attempt_table(
        "calibration_samples.csv.gz",
        """trial_id,phase,sample_index,source_timestamp_ns,receive_timestamp_ns,monotonic_ns,
        command_boot_id,command_sequence,command_requested_monotonic_ns,
        relay_receive_monotonic_ns,command_published_monotonic_ns,ack_monotonic_ns,
        posterior_version,planned_vx,planned_vy,planned_wz,candidate_vx,candidate_vy,
        candidate_wz,safe_vx,safe_vy,safe_wz,model_input_vx,model_input_vy,
        model_input_wz,post_transform_vx,post_transform_vy,post_transform_wz,
        transmitted_vx,transmitted_vy,transmitted_wz,ack_vx,ack_vy,ack_wz,
        ack_available,ref_pose_x,ref_pose_y,ref_pose_yaw,ref_cov_xx,ref_cov_xy,
        ref_cov_xyaw,ref_cov_yy,ref_cov_yyaw,ref_cov_yawyaw,reference_tracking_state,
        reference_frame_id,onboard_pose_x,onboard_pose_y,onboard_pose_yaw,velocity_vx,
        velocity_vy,velocity_wz,base_height,roll,pitch,battery_ratio,localization_valid,
        safety_accepted,safety_reason_codes,aborted,abort_reason""",
        ("attempt_uid", "phase", "sample_index"),
    ),
    _attempt_table(
        "calibration_trials.csv",
        """trial_id,source,posterior_version,posterior_transition_kind,
        posterior_transition_factor,cmd_vx,cmd_vy,cmd_wz,post_transform_cmd_vx,
        post_transform_cmd_vy,post_transform_cmd_wz,transmitted_cmd_vx,
        transmitted_cmd_vy,transmitted_cmd_wz,transform_id,transform_sha256,
        measured_vx,measured_vy,measured_wz,predicted_vx,predicted_vy,predicted_wz,
        residual_vx,residual_vy,residual_wz,cov_xx,cov_xy,cov_xw,cov_yy,cov_yw,
        cov_ww,sample_count,duration_s,median_rate_hz,max_gap_s,clock_offset_ms,
        steady_ratio,command_deviation,safety_events,raw_bag_ref,raw_time_start_ns,
        raw_time_end_ns""",
        ("attempt_uid",),
    ),
    _attempt_table(
        "validation_trials.csv",
        """trial_id,source,posterior_version,posterior_transition_kind,
        posterior_transition_factor,cmd_vx,cmd_vy,cmd_wz,post_transform_cmd_vx,
        post_transform_cmd_vy,post_transform_cmd_wz,transmitted_cmd_vx,
        transmitted_cmd_vy,transmitted_cmd_wz,transform_id,transform_sha256,
        measured_vx,measured_vy,measured_wz,predicted_vx,predicted_vy,predicted_wz,
        residual_vx,residual_vy,residual_wz,cov_xx,cov_xy,cov_xw,cov_yy,cov_yw,
        cov_ww,sample_count,duration_s,median_rate_hz,max_gap_s,clock_offset_ms,
        steady_ratio,command_deviation,safety_events,raw_bag_ref,raw_time_start_ns,
        raw_time_end_ns""",
        ("attempt_uid",),
    ),
    _attempt_table(
        "planner_candidates.csv.gz",
        """trial_id,planner_step,posterior_version,candidate_rank,cmd_vx,cmd_vy,cmd_wz,
        score,information_gain,cost,task_weighted,safety_accepted,safety_reason_codes,
        selected,candidate_pool_sha256,planner_config_sha256""",
        ("attempt_uid", "planner_step", "candidate_rank"),
    ),
    _attempt_table(
        "navigation_trace.csv.gz",
        """episode_id,sample_index,source_timestamp_ns,receive_timestamp_ns,monotonic_ns,
        posterior_version,command_boot_id,command_sequence,command_requested_monotonic_ns,
        relay_receive_monotonic_ns,command_published_monotonic_ns,ack_monotonic_ns,
        waypoint_index,target_x,target_y,desired_vx,desired_vy,desired_wz,
        inverse_target_vx,inverse_target_vy,inverse_target_wz,compensated_vx,
        compensated_vy,compensated_wz,model_input_vx,model_input_vy,model_input_wz,
        post_transform_vx,post_transform_vy,post_transform_wz,transmitted_vx,
        transmitted_vy,transmitted_wz,ack_vx,ack_vy,ack_wz,ack_available,
        velocity_feedback_active,height_guard_active,high_rate_interlock_active,
        stall_recovery_active,stall_recovery_attempts,ref_pose_x,ref_pose_y,ref_pose_yaw,
        ref_cov_xx,ref_cov_xy,ref_cov_xyaw,ref_cov_yy,ref_cov_yyaw,ref_cov_yawyaw,
        reference_tracking_state,reference_frame_id,onboard_pose_x,onboard_pose_y,
        onboard_pose_yaw,base_height,roll,pitch,velocity_vx,velocity_vy,velocity_wz,
        localization_valid,collision,success,finished,safety_accepted,safety_reason_codes,
        serious_safety_event""",
        ("attempt_uid", "sample_index"),
    ),
    _attempt_table(
        "episode_metrics.csv",
        """episode_id,terminal_reason,success,collision,timeout,safety_abort,arrival_time_s,
        completion_time_s,path_length_m,arrival_x,arrival_y,goal_distance_at_arrival_m,
        final_x,final_y,goal_distance_m,stall_recovery_attempts,height_guard_updates,
        high_rate_interlock_updates,minimum_base_height_m,maximum_abs_roll_rad,
        maximum_abs_pitch_rad,maximum_zero_command_latency_ms,reference_valid_ratio,
        serious_safety_event,raw_bag_ref,video_ref""",
        ("attempt_uid",),
    ),
    _attempt_table(
        "shift_monitor_metrics.csv",
        """monitor_trial_id,context_stage,monitor_trial,cmd_vx,cmd_vy,cmd_wz,measured_vx,
        measured_vy,measured_wz,predicted_vx,predicted_vy,predicted_wz,normalized_nis,
        cusum,positive_evidence_count,alarm,detected,detection_delay_trials,
        posterior_before_version,posterior_after_version,posterior_transition_kind,
        posterior_transition_factor,post_transform_vx,post_transform_vy,post_transform_wz,
        transmitted_vx,transmitted_vy,transmitted_wz,transform_id,transform_sha256,
        safety_events,shift_marker_timestamp_ns,raw_bag_ref,raw_time_start_ns,raw_time_end_ns""",
        ("attempt_uid",),
    ),
    _attempt_table(
        "shift_recovery_metrics.csv",
        """recovery_trial,phase,trial_id,source,cmd_vx,cmd_vy,cmd_wz,measured_vx,
        measured_vy,measured_wz,predicted_vx,predicted_vy,predicted_wz,rolling_rmse,
        target_rmse,post_transform_vx,post_transform_vy,post_transform_wz,
        transmitted_vx,transmitted_vy,transmitted_wz,transform_id,transform_sha256,
        recovered,posterior_version,posterior_transition_kind,posterior_transition_factor,
        safety_events,raw_bag_ref,raw_time_start_ns,raw_time_end_ns""",
        ("attempt_uid",),
    ),
    _attempt_table(
        "nominal_restore_sentinel_metrics.csv",
        """sentinel_id,verification_set_id,source_command_id,
        nominal_reference_posterior_version,nominal_reference_posterior_sha256,
        cmd_vx,cmd_vy,cmd_wz,measured_vx,measured_vy,measured_wz,predicted_vx,
        predicted_vy,predicted_wz,residual_vx,residual_vy,residual_wz,joint_set_rmse,
        post_transform_vx,post_transform_vy,post_transform_wz,transmitted_vx,
        transmitted_vy,transmitted_wz,transform_id,transform_sha256,set_passed,
        safety_events,raw_bag_ref,raw_time_start_ns,raw_time_end_ns""",
        ("attempt_uid",),
    ),
    TableContract(
        "changeover_evidence_index.csv",
        _columns(
            """dataset_role,run_id,session_id,block_id,shift_id,method_id,
            changeover_unit_id,changeover_kind,changeover_attempt_index,changeover_uid,
            retry_of_changeover_uid,parent_changeover_uid,action,context_from,context_to,
            start_monotonic_ns,effective_monotonic_ns,end_monotonic_ns,zero_confirmed,
            motion_inhibited,pre_evidence_bundle_sha256,post_evidence_bundle_sha256,
            transform_readback_sha256,transform_activation_record_sha256,operator_id,
            safety_operator_id,operator_gate_receipt_sha256,status,failure_code,
            protocol_complete,effective_for_protocol,gate_passed,reason_codes,journal_event_id,
            changeover_result_commit_sha256,changeover_marker_ack_sha256,
            changeover_checkpoint_commit_sha256"""
        ),
        ("changeover_uid",),
    ),
    TableContract(
        "safety_events.csv",
        _columns(
            """event_id,identity_kind,dataset_role,attempt_role,run_id,session_id,block_id,
            method_id,shift_id,map_id,scientific_unit_id,unit_type,trial_or_episode_id,
            attempt_uid,attempt_index,retry_of_attempt_uid,selected_for_export,protocol_complete,
            valid,invalid_reason,observation_available,observation_valid,prediction_available,
            decision_available,zero_publish_available,event_timestamp_ns,event_source,boot_id,
            event_type,reason_codes,decision_timestamp_ns,zero_command_timestamp_ns,
            zero_command_latency_ms,measured_stop_timestamp_ns,physical_stop_latency_ms,
            manual_estop,collision,online_serious_safety_event,serious_safety_event,
            safety_review_commit_sha256,operator_confirmation,bag_ref,video_ref,notes"""
        ),
        ("event_id",),
    ),
    TableContract(
        "safety_review_index.csv",
        _columns(
            """review_id,identity_kind,run_id,safety_event_id,run_level_journal_event_sha256,
            scientific_unit_id,attempt_uid,physical_commit_sha256,scientific_commit_sha256,
            review_token,blinded_bundle_sha256,blind_decision_sha256,
            blind_review_receipt_sha256,approval_request_sha256,reviewer_approval_sha256,
            safety_reviewer_approval_sha256,custodian_link_sha256,
            online_serious_safety_event,reviewer_id,safety_reviewer_id,
            method_and_metric_blinding_attested,criteria_path,criteria_sha256,video_uri,
            video_sha256,video_start_ns,video_end_ns,sensor_evidence_sha256,
            contact_evidence_sha256,geometry_evidence_sha256,review_verdict_serious,
            verdict_reason_codes,reviewed_utc,previous_safety_review_sha256,
            safety_review_sha256,safety_review_commit_sha256"""
        ),
        ("review_id",),
    ),
    TableContract(
        "state_machine_trace.csv",
        COMMON_ATTEMPT
        + _columns(
            """transition_index,timestamp_ns,previous_state,event,next_state,transition_legal,
            reason_code,posterior_version,trial_or_episode_id,safety_latched,operator_action"""
        ),
        ("attempt_uid", "transition_index"),
    ),
    TableContract(
        "time_sync_diagnostics.csv",
        _columns(
            """dataset_role,run_id,session_id,diagnostic_index,timestamp_ns,clock_source,
            peer_or_sensor_id,offset_ms,jitter_ms,round_trip_ms,sync_locked,
            source_timestamp_valid,diagnostic_source,valid,invalid_reason"""
        ),
        ("dataset_role", "run_id", "session_id", "diagnostic_index"),
    ),
    TableContract(
        "posterior_index.csv",
        _columns(
            """dataset_role,run_id,session_id,block_id,shift_id,map_id,method_id,
            posterior_version,posterior_transition_kind,posterior_transition_factor,
            created_timestamp_ns,source_scientific_unit_id,source_unit_type,
            source_attempt_uid,source_attempt_index,source_selected_for_export,
            source_protocol_complete,valid,invalid_reason,source_observation_available,
            source_observation_valid,transition_source_trial_id,feature_set,prior_scale,
            mean_shape,covariance_shape,noise_variance_json,snapshot_path,snapshot_sha256,
            planner_config_sha256,validation_leakage_check"""
        ),
        ("dataset_role", "run_id", "session_id", "method_id", "posterior_version"),
    ),
)

CONTRACT_BY_FILENAME = {contract.filename: contract for contract in TABLE_CONTRACTS}
if len(CONTRACT_BY_FILENAME) != 18:
    raise RuntimeError("the P8 handoff requires exactly eighteen uniquely named tables")


def schema_filename(table_filename: str) -> str:
    stem = table_filename.removesuffix(".gz").removesuffix(".csv")
    return f"{stem}.schema.json"


def schema_document(contract: TableContract) -> dict[str, object]:
    scalar = {"type": ["string", "number", "integer", "boolean", "null"]}
    return {
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "$id": f"https://calibagent.local/p8/exported_tables/{schema_filename(contract.filename)}",
        "title": contract.filename,
        "type": "object",
        "additionalProperties": False,
        "properties": {column: scalar for column in contract.columns},
        "required": list(contract.columns),
        "x-p8-column-order": list(contract.columns),
        "x-p8-primary-key": list(contract.primary_key),
    }


def write_schema_documents(root: Path) -> None:
    """Materialize the normative JSON schemas from this immutable contract table."""

    root.mkdir(parents=True, exist_ok=True)
    for contract in TABLE_CONTRACTS:
        path = root / schema_filename(contract.filename)
        raw = (json.dumps(schema_document(contract), indent=2, sort_keys=True) + "\n").encode()
        if path.exists() and path.read_bytes() == raw:
            continue
        path.write_bytes(raw)


def load_schema_contracts(root: Path) -> dict[str, TableContract]:
    """Load and cross-check schemas, preventing exporter/validator contract drift."""

    loaded: dict[str, TableContract] = {}
    expected_names = {schema_filename(name) for name in CONTRACT_BY_FILENAME}
    actual_names = {path.name for path in root.glob("*.schema.json")}
    if actual_names != expected_names:
        raise ValueError("exported table schema allowlist differs from the frozen eighteen files")
    for expected in TABLE_CONTRACTS:
        path = root / schema_filename(expected.filename)
        value = json.loads(path.read_bytes())
        if not isinstance(value, dict) or value.get("additionalProperties") is not False:
            raise ValueError(f"schema {path.name} is not a closed object")
        columns = tuple(value.get("x-p8-column-order", ()))
        primary_key = tuple(value.get("x-p8-primary-key", ()))
        required = tuple(value.get("required", ()))
        properties = value.get("properties")
        if (
            columns != expected.columns
            or primary_key != expected.primary_key
            or required != expected.columns
            or not isinstance(properties, dict)
            or set(properties) != set(expected.columns)
        ):
            raise ValueError(f"schema {path.name} differs from its normative table contract")
        loaded[expected.filename] = expected
    return loaded
