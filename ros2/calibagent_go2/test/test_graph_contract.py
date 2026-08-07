import pytest
from calibagent_go2.qos import COMMAND_QOS, EVENT_QOS, QosContract, require_qos
from calibagent_go2.static_live_probe import _qos_matches
from calibagent_go2.topic_contract import (
    ExpectedTopic,
    ObservedTopic,
    audit_graph,
    require_single_vendor_writer,
)
from rclpy.duration import Duration
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    LivelinessPolicy,
    QoSProfile,
    ReliabilityPolicy,
)


def graph():
    return {
        "/internal/command": ObservedTopic(
            ("calibagent_p8_msgs/msg/CommandPacket",), 1, 1, COMMAND_QOS
        ),
        "/vendor/cmd_vel": ObservedTopic(("geometry_msgs/msg/Twist",), 1, 0, COMMAND_QOS),
        "/events": ObservedTopic(("calibagent_p8_msgs/msg/SafetyEvent",), 1, 1, EVENT_QOS),
    }


def test_graph_audit_and_vendor_single_writer_pass_only_exact_contract():
    expected = (
        ExpectedTopic(
            "command_packet",
            "/internal/command",
            "calibagent_p8_msgs/msg/CommandPacket",
            "command",
            1,
        ),
        ExpectedTopic(
            "safety_event", "/events", "calibagent_p8_msgs/msg/SafetyEvent", "safety_event", 1
        ),
    )
    assert audit_graph(expected, graph()).passed
    require_single_vendor_writer(
        graph(), vendor_topic="/vendor/cmd_vel", expected_message_type="geometry_msgs/msg/Twist"
    )

    duplicate = (*expected, expected[0])
    assert (
        "DUPLICATE_EXPECTED_TOPIC:/internal/command" in audit_graph(duplicate, graph()).violations
    )
    wrong = dict(graph())
    wrong["/vendor/cmd_vel"] = ObservedTopic(("geometry_msgs/msg/Twist",), 2, 0, COMMAND_QOS)
    with pytest.raises(RuntimeError, match="exactly one"):
        require_single_vendor_writer(
            wrong, vendor_topic="/vendor/cmd_vel", expected_message_type="geometry_msgs/msg/Twist"
        )


def test_missing_type_count_and_qos_each_produce_a_stable_violation():
    expected = (
        ExpectedTopic("missing", "/missing", "T", "command", 1),
        ExpectedTopic("command", "/internal/command", "wrong", "command", 2),
        ExpectedTopic("event", "/events", "calibagent_p8_msgs/msg/SafetyEvent", "command", 1),
    )
    violations = audit_graph(expected, graph()).violations
    assert violations == (
        "MISSING_TOPIC:missing",
        "PUBLISHER_COUNT:command",
        "QOS_MISMATCH:event",
        "TYPE_MISMATCH:command",
    )
    with pytest.raises(ValueError, match="QoS"):
        require_qos("unknown", QosContract("reliable", "volatile", "keep_last", 1))
    with pytest.raises(RuntimeError, match="absent"):
        require_single_vendor_writer(graph(), vendor_topic="/absent", expected_message_type="T")


def test_static_probe_qos_requires_every_frozen_policy_field():
    profile = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        deadline=Duration(nanoseconds=100_000_000),
        liveliness=LivelinessPolicy.AUTOMATIC,
        liveliness_lease_duration=Duration(nanoseconds=500_000_000),
    )
    expected = {
        "history": "keep_last",
        "depth": 5,
        "reliability": "reliable",
        "durability": "volatile",
        "deadline_ms": 100.0,
        "liveliness": "automatic",
        "liveliness_lease_ms": 500.0,
    }
    assert _qos_matches(profile, expected)

    for field, bad_value in (
        ("depth", 10),
        ("deadline_ms", 99.0),
        ("liveliness_lease_ms", 499.0),
        ("history", "keep_all"),
    ):
        changed = dict(expected)
        changed[field] = bad_value
        assert not _qos_matches(profile, changed)
