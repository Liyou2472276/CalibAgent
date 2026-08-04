import pytest
from calibagent_go2.qos import COMMAND_QOS, EVENT_QOS, QosContract, require_qos
from calibagent_go2.topic_contract import (
    ExpectedTopic,
    ObservedTopic,
    audit_graph,
    require_single_vendor_writer,
)


def graph():
    return {
        "/internal/command": ObservedTopic(("calibagent_p8_msgs/msg/CommandPacket",), 1, 1, COMMAND_QOS),
        "/vendor/cmd_vel": ObservedTopic(("geometry_msgs/msg/Twist",), 1, 0, COMMAND_QOS),
        "/events": ObservedTopic(("calibagent_p8_msgs/msg/SafetyEvent",), 1, 1, EVENT_QOS),
    }


def test_graph_audit_and_vendor_single_writer_pass_only_exact_contract():
    expected = (
        ExpectedTopic("command_packet", "/internal/command", "calibagent_p8_msgs/msg/CommandPacket", "command", 1),
        ExpectedTopic("safety_event", "/events", "calibagent_p8_msgs/msg/SafetyEvent", "safety_event", 1),
    )
    assert audit_graph(expected, graph()).passed
    require_single_vendor_writer(
        graph(), vendor_topic="/vendor/cmd_vel", expected_message_type="geometry_msgs/msg/Twist"
    )

    duplicate = (*expected, expected[0])
    assert "DUPLICATE_EXPECTED_TOPIC:/internal/command" in audit_graph(duplicate, graph()).violations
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
