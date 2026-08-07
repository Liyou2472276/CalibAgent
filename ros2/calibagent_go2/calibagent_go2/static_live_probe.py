"""Commissioned ROS observation cut for the P8 Gate B static preflight.

The probe publishes one empty, dedicated zero-challenge trigger.  It never
creates an arm authorization, lease, or nonzero command.  Missing graph,
health, acknowledgement, or commissioning data remains an explicit failure.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import time
from pathlib import Path
from typing import Any

import yaml

ZERO_CHALLENGE_TOPIC = "/calibagent/p8/static_zero_challenge"
WATCHDOG_STATUS_TOPIC = "/calibagent/p8/watchdog_status"
ZERO_RECEIPT_TOPIC = "/calibagent/p8/zero_receipt"
OBSERVATION_SECONDS = 5.0


def _mapping(path: Path) -> dict[str, Any]:
    value = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"expected YAML object: {path}")
    return value


def _channels(stage_root: Path) -> tuple[dict[str, Any], dict[str, Any]]:
    topic_map = _mapping(stage_root / "common/configs/topic_map.yaml")
    safety = _mapping(stage_root / "common/configs/p8_real_safety.yaml")
    raw_channels = topic_map.get("channels")
    if not isinstance(raw_channels, list):
        raise ValueError("topic map channels must be an array")
    channels: dict[str, Any] = {}
    for item in raw_channels:
        if not isinstance(item, dict) or not isinstance(item.get("logical_name"), str):
            raise ValueError("topic map contains a malformed channel")
        logical = str(item["logical_name"])
        if logical in channels:
            raise ValueError(f"duplicate topic-map channel: {logical}")
        channels[logical] = item
    return {"header": topic_map, "channels": channels}, safety


def _policy_matches(actual: Any, expected: str, *, kind: str) -> bool:
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        LivelinessPolicy,
        ReliabilityPolicy,
    )

    table = {
        ("reliability", "reliable"): ReliabilityPolicy.RELIABLE,
        ("reliability", "best_effort"): ReliabilityPolicy.BEST_EFFORT,
        ("durability", "volatile"): DurabilityPolicy.VOLATILE,
        ("durability", "transient_local"): DurabilityPolicy.TRANSIENT_LOCAL,
        ("history", "keep_last"): HistoryPolicy.KEEP_LAST,
        ("history", "keep_all"): HistoryPolicy.KEEP_ALL,
        ("liveliness", "automatic"): LivelinessPolicy.AUTOMATIC,
        ("liveliness", "manual_by_topic"): LivelinessPolicy.MANUAL_BY_TOPIC,
    }
    return actual == table.get((kind, expected))


def _duration_ms_matches(actual: Any, expected: Any) -> bool:
    if isinstance(expected, bool) or not isinstance(expected, (int, float)):
        return False
    expected_ns = float(expected) * 1_000_000.0
    return (
        math.isfinite(expected_ns)
        and expected_ns >= 0.0
        and expected_ns.is_integer()
        and getattr(actual, "nanoseconds", None) == int(expected_ns)
    )


def _qos_matches(profile: Any, expected: dict[str, Any]) -> bool:
    depth = expected.get("depth")
    if type(depth) is not int or depth <= 0:
        return False
    return (
        _policy_matches(
            profile.reliability,
            str(expected.get("reliability")),
            kind="reliability",
        )
        and _policy_matches(
            profile.durability,
            str(expected.get("durability")),
            kind="durability",
        )
        and _policy_matches(profile.history, str(expected.get("history")), kind="history")
        and profile.depth == depth
        and _duration_ms_matches(profile.deadline, expected.get("deadline_ms"))
        and _policy_matches(
            profile.liveliness,
            str(expected.get("liveliness")),
            kind="liveliness",
        )
        and _duration_ms_matches(
            profile.liveliness_lease_duration,
            expected.get("liveliness_lease_ms"),
        )
    )


def _graph_checks(node: Any, topic_contract: dict[str, Any]) -> tuple[bool, bool, bool]:
    names_and_types = {name: tuple(types) for name, types in node.get_topic_names_and_types()}
    channel_values = topic_contract["channels"]
    topic_ok = True
    qos_ok = True
    for channel in channel_values.values():
        if channel.get("availability") == "not_available" or not channel.get("required"):
            continue
        topic = channel.get("topic")
        message_type = channel.get("message_type")
        expected_publishers = channel.get("expected_publisher_count")
        if (
            not isinstance(topic, str)
            or not isinstance(message_type, str)
            or names_and_types.get(topic) != (message_type,)
        ):
            topic_ok = False
            qos_ok = False
            continue
        publishers = node.get_publishers_info_by_topic(topic)
        if len(publishers) != expected_publishers:
            topic_ok = False
        expected_qos = channel.get("qos")
        if not isinstance(expected_qos, dict) or not publishers:
            qos_ok = False
            continue
        for endpoint in publishers:
            profile = endpoint.qos_profile
            if not _qos_matches(profile, expected_qos):
                qos_ok = False

    vendor = channel_values.get("vendor_motion_command")
    single_writer = False
    if isinstance(vendor, dict) and isinstance(vendor.get("topic"), str):
        publishers = node.get_publishers_info_by_topic(vendor["topic"])
        single_writer = (
            len(publishers) == 1
            and publishers[0].node_name == "p8_watchdog_relay"
            and publishers[0].node_namespace in {"", "/"}
        )
    return topic_ok, qos_ok, single_writer


def _finite_fields(message: Any, names: tuple[str, ...]) -> bool:
    return all(math.isfinite(float(getattr(message, name))) for name in names)


def _fresh_monotonic(stamp: Any, now_ns: int, maximum_age_ms: Any) -> bool:
    if (
        isinstance(stamp, bool)
        or not isinstance(stamp, int)
        or stamp <= 0
        or stamp > now_ns
        or isinstance(maximum_age_ms, bool)
        or not isinstance(maximum_age_ms, (int, float))
    ):
        return False
    limit = float(maximum_age_ms)
    return math.isfinite(limit) and limit >= 0.0 and (now_ns - stamp) / 1_000_000.0 <= limit


def _nonnegative_finite_fields(message: Any, names: tuple[str, ...]) -> bool:
    return _finite_fields(message, names) and all(
        float(getattr(message, name)) >= 0.0 for name in names
    )


def _evaluate_health(
    message: Any | None,
    safety: dict[str, Any],
    now_monotonic_ns: int,
) -> tuple[bool, bool, bool]:
    if message is None:
        return False, False, False
    limits = safety.get("state_limits")
    freshness = safety.get("freshness")
    if not isinstance(limits, dict) or not isinstance(freshness, dict):
        return False, False, False
    reasons = set(str(value) for value in message.reason_codes)
    received_fresh = _fresh_monotonic(
        message.receive_monotonic_ns,
        now_monotonic_ns,
        freshness.get("state_max_age_ms"),
    )
    state_ready = (
        received_fresh
        and bool(message.state_finite)
        and bool(message.imu_valid)
        and _finite_fields(
            message,
            (
                "state_age_ms",
                "imu_age_ms",
                "roll",
                "pitch",
                "yaw_rate",
                "base_height_m",
                "body_velocity_vx",
                "body_velocity_vy",
                "body_velocity_wz",
            ),
        )
        and float(message.state_age_ms) <= float(freshness["state_max_age_ms"])
        and float(message.imu_age_ms) <= float(freshness["imu_max_age_ms"])
    )
    estop = state_ready and bool(message.physical_estop_ready)
    firmware = (
        state_ready
        and str(message.control_mode) in limits.get("allowed_control_modes", ())
        and str(message.gait_id) in limits.get("allowed_gait_ids", ())
        and "FIRMWARE_VERSION_UNAVAILABLE" not in reasons
        and "ROBOT_SERIAL_UNAVAILABLE" not in reasons
        and not any(reason.startswith("UNITREE_SPORT_ERROR_") for reason in reasons)
    )
    finite = _finite_fields(
        message,
        (
            "battery_ratio",
            "battery_voltage_v",
            "maximum_motor_temperature_c",
        ),
    )
    battery = (
        received_fresh
        and finite
        and bool(message.bms_valid)
        and float(message.battery_ratio) >= float(limits["minimum_battery_ratio"])
        and float(message.maximum_motor_temperature_c)
        <= float(limits["maximum_motor_temperature_c"])
        and float(message.bms_age_ms) <= float(freshness["bms_max_age_ms"])
        and float(message.fault_age_ms) <= float(freshness["fault_max_age_ms"])
        and not message.bms_faults
        and not message.motor_faults
    )
    return estop, firmware, battery


def _evaluate_reference(
    message: Any | None, safety: dict[str, Any], now_monotonic_ns: int
) -> tuple[bool, bool]:
    if message is None:
        return False, False
    freshness = safety.get("freshness")
    if not isinstance(freshness, dict):
        return False, False
    reasons = tuple(str(value) for value in message.reason_codes)
    clock_bad = any(
        token in reason for reason in reasons for token in ("CLOCK", "SKEW", "TIMESTAMP")
    )
    fresh = _fresh_monotonic(
        message.receive_monotonic_ns,
        now_monotonic_ns,
        freshness.get("reference_max_age_ms"),
    )
    covariance = tuple(float(value) for value in message.covariance_se2)
    reference = (
        fresh
        and bool(message.boot_id)
        and int(message.source_timestamp_ns) > 0
        and int(message.receive_timestamp_ns) > 0
        and bool(message.frame_id)
        and bool(message.child_frame_id)
        and bool(message.valid)
        and str(message.tracking_state) == "TRACKING"
        and not reasons
        and _finite_fields(message, ("x", "y", "yaw"))
        and len(covariance) == 9
        and all(math.isfinite(value) for value in covariance)
        and covariance[0] > 0.0
        and covariance[4] > 0.0
        and covariance[8] > 0.0
    )
    return not clock_bad and reference, reference


def _sha256_or_empty(value: Any, *, allow_empty: bool) -> bool:
    text = str(value)
    return (allow_empty and not text) or (
        len(text) == 64 and all(character in "0123456789abcdef" for character in text)
    )


def _evaluate_watchdog(
    message: Any | None, safety: dict[str, Any], now_monotonic_ns: int
) -> tuple[bool, bool]:
    if message is None:
        return False, False
    freshness = safety.get("freshness")
    if not isinstance(freshness, dict):
        return False, False
    age_limits = {
        "reference_age_ms": "reference_max_age_ms",
        "state_age_ms": "state_max_age_ms",
        "imu_age_ms": "imu_max_age_ms",
        "bms_age_ms": "bms_max_age_ms",
        "fault_age_ms": "fault_max_age_ms",
        "network_age_ms": "network_max_age_ms",
        "heartbeat_age_ms": "runner_heartbeat_max_age_ms",
        "recorder_age_ms": "recorder_status_max_age_ms",
    }
    ages_ready = _nonnegative_finite_fields(message, tuple(age_limits)) and all(
        float(getattr(message, field)) <= float(freshness[limit])
        for field, limit in age_limits.items()
    )
    ack_ready = (
        bool(message.ack_available)
        and math.isfinite(float(message.ack_age_ms))
        and 0.0 <= float(message.ack_age_ms) <= float(freshness["ack_max_age_ms"])
    ) or (not bool(message.ack_available) and float(message.ack_age_ms) == 0.0)
    hashes_ready = (
        _sha256_or_empty(message.state_sha256, allow_empty=False)
        and _sha256_or_empty(message.quota_state_sha256, allow_empty=False)
        and _sha256_or_empty(message.operator_gate_receipt_tail_sha256, allow_empty=False)
        and _sha256_or_empty(message.active_scope_authorization_sha256, allow_empty=True)
        and _sha256_or_empty(message.last_consumed_reset_authorization_sha256, allow_empty=True)
        and _sha256_or_empty(message.last_reset_target_state_sha256, allow_empty=True)
        and bool(message.transform_id)
        and _sha256_or_empty(message.transform_sha256, allow_empty=False)
    )
    watchdog = (
        _fresh_monotonic(
            message.monotonic_ns,
            now_monotonic_ns,
            freshness.get("state_max_age_ms"),
        )
        and bool(message.boot_id)
        and int(message.state_sequence) > 0
        and hashes_ready
        and ages_ready
        and ack_ready
        and str(message.state) in {"DISARMED", "READY"}
        and not bool(message.armed)
        and not bool(message.executing)
        and not str(message.lease_id)
        and int(message.lease_deadline_ns) == 0
        and bool(message.single_vendor_writer)
        and bool(message.recorder_ready)
        and bool(message.storage_ready)
        and bool(message.zero_confirmed)
        and bool(message.robot_stationary)
        and not str(message.latch_reason)
        and not message.reason_codes
    )
    return watchdog, bool(message.physical_estop_ready)


def _evaluate_zero(message: Any | None, challenge_monotonic_ns: int) -> bool:
    return bool(
        message is not None
        and bool(message.boot_id)
        and not str(message.hil_case_nonce_hex)
        and str(message.action) == "STATIC_NO_MOTION"
        and str(message.reason) == "GATE_B_STATIC_ZERO_CHALLENGE"
        and int(message.decision_monotonic_ns) >= challenge_monotonic_ns > 0
        and int(message.zero_publish_monotonic_ns) >= int(message.decision_monotonic_ns)
        and (
            (
                bool(message.bridge_ack_available)
                and int(message.bridge_ack_monotonic_ns) >= int(message.zero_publish_monotonic_ns)
            )
            or (
                not bool(message.bridge_ack_available) and int(message.bridge_ack_monotonic_ns) == 0
            )
        )
        and bool(message.measured_stop_available)
        and int(message.measured_stop_monotonic_ns) >= int(message.zero_publish_monotonic_ns)
        and bool(message.zero_confirmed)
        and bool(message.robot_stationary)
        and str(message.watchdog_state) in {"DISARMED", "READY"}
        and not message.reason_codes
    )


def collect_live_values(
    stage_root: Path,
    _config: Path,
    _schedule: Path,
    _robot_state_root: Path,
) -> dict[str, object]:
    """Take one same-process graph/message cut and one zero-only challenge."""

    import rclpy
    from calibagent_p8_msgs.msg import (
        CommandTelemetry,
        ReferenceState,
        RobotHealth,
        WatchdogStatus,
        ZeroReceipt,
    )
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from std_msgs.msg import Empty

    topic_contract, safety = _channels(stage_root)
    configured_domain = topic_contract["header"].get("ros_domain_id")
    try:
        active_domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    except ValueError:
        active_domain = -1
    domain_ok = active_domain == configured_domain

    rclpy.init(args=[])
    node = Node(f"p8_static_live_probe_{os.getpid()}")
    samples: dict[str, Any] = {}
    nonzero_count = 0

    def remember(key: str):
        def callback(message: Any) -> None:
            samples[key] = message

        return callback

    def telemetry(message: Any) -> None:
        nonlocal nonzero_count
        samples["telemetry"] = message
        values = (
            message.transmitted_vx,
            message.transmitted_vy,
            message.transmitted_wz,
        )
        if any(float(value) != 0.0 for value in values):
            nonzero_count += 1

    best_effort = QoSProfile(
        depth=20,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    reliable = QoSProfile(
        depth=20,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    subscriptions = [
        node.create_subscription(
            RobotHealth, "/calibagent/p8/robot_health", remember("health"), best_effort
        ),
        node.create_subscription(
            ReferenceState,
            "/calibagent/p8/reference_state",
            remember("reference"),
            best_effort,
        ),
        node.create_subscription(
            WatchdogStatus, WATCHDOG_STATUS_TOPIC, remember("watchdog"), reliable
        ),
        node.create_subscription(ZeroReceipt, ZERO_RECEIPT_TOPIC, remember("zero"), reliable),
        node.create_subscription(
            CommandTelemetry,
            "/calibagent/p8/command_telemetry",
            telemetry,
            reliable,
        ),
    ]
    del subscriptions
    challenge = node.create_publisher(Empty, ZERO_CHALLENGE_TOPIC, reliable)
    deadline = time.monotonic() + OBSERVATION_SECONDS
    challenge_sent = False
    challenge_sent_ns = 0
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not challenge_sent and time.monotonic() + 0.5 < deadline:
                challenge_sent_ns = time.monotonic_ns()
                challenge.publish(Empty())
                challenge_sent = True
        observation_ns = time.monotonic_ns()
        topic_ok, qos_ok, single_writer = _graph_checks(node, topic_contract)
        health_estop, firmware, battery = _evaluate_health(
            samples.get("health"), safety, observation_ns
        )
        clock, reference = _evaluate_reference(samples.get("reference"), safety, observation_ns)
        watchdog, watchdog_estop = _evaluate_watchdog(
            samples.get("watchdog"), safety, observation_ns
        )
        zero = _evaluate_zero(samples.get("zero"), challenge_sent_ns)
        estop = health_estop and watchdog_estop
        checks = {
            "topic_contract_passed": domain_ok and topic_ok,
            "qos_passed": domain_ok and qos_ok,
            "single_writer_passed": single_writer,
            "zero_readback_passed": zero,
            "estop_ready": estop,
            "watchdog_ready": watchdog,
            "clock_ready": clock,
            "reference_ready": reference,
            "firmware_ready": firmware,
            "battery_ready": battery,
        }
        reasons = {
            {
                "topic_contract_passed": "ROS_TOPIC_CONTRACT_MISMATCH",
                "qos_passed": "ROS_QOS_CONTRACT_MISMATCH",
                "single_writer_passed": "VENDOR_COMMAND_WRITER_NOT_EXCLUSIVE",
                "zero_readback_passed": "ZERO_CHALLENGE_READBACK_MISSING",
                "estop_ready": "PHYSICAL_ESTOP_NOT_CONFIRMED",
                "watchdog_ready": "WATCHDOG_STATUS_NOT_READY",
                "clock_ready": "REFERENCE_CLOCK_NOT_READY",
                "reference_ready": "REFERENCE_STATE_NOT_READY",
                "firmware_ready": "FIRMWARE_OR_MODE_NOT_READY",
                "battery_ready": "BATTERY_OR_MOTOR_HEALTH_NOT_READY",
            }[field]
            for field, passed in checks.items()
            if not passed
        }
        if not domain_ok:
            reasons.add("ROS_DOMAIN_ID_MISMATCH")
        return {
            **checks,
            "nonzero_command_count": nonzero_count,
            "reason_codes": sorted(reasons, key=lambda value: value.encode("utf-8")),
        }
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv: list[str] | None = None) -> int:
    """Run the ROS-side probe and emit exactly one strict JSON object."""

    parser = argparse.ArgumentParser()
    parser.add_argument("--stage-root", required=True, type=Path)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--schedule", required=True, type=Path)
    parser.add_argument("--robot-state-root", required=True, type=Path)
    args = parser.parse_args(argv)
    values = collect_live_values(
        args.stage_root,
        args.config,
        args.schedule,
        args.robot_state_root,
    )
    print(json.dumps(values, sort_keys=True, separators=(",", ":")))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
