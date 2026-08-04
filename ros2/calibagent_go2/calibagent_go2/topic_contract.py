"""Strict graph/type/QoS and single-writer checks before robot contact."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

from calibagent_go2.qos import QosContract, require_qos


@dataclass(frozen=True)
class ExpectedTopic:
    logical_name: str
    topic: str
    message_type: str
    channel_class: str
    publisher_count: int


@dataclass(frozen=True)
class ObservedTopic:
    message_types: tuple[str, ...]
    publisher_count: int
    subscriber_count: int
    qos: QosContract


@dataclass(frozen=True)
class GraphAudit:
    passed: bool
    violations: tuple[str, ...]


def audit_graph(
    expected: Sequence[ExpectedTopic], observed: Mapping[str, ObservedTopic]
) -> GraphAudit:
    violations = []
    expected_topics = set()
    for contract in expected:
        if contract.topic in expected_topics:
            violations.append(f"DUPLICATE_EXPECTED_TOPIC:{contract.topic}")
            continue
        expected_topics.add(contract.topic)
        actual = observed.get(contract.topic)
        if actual is None:
            violations.append(f"MISSING_TOPIC:{contract.logical_name}")
            continue
        if actual.message_types != (contract.message_type,):
            violations.append(f"TYPE_MISMATCH:{contract.logical_name}")
        if actual.publisher_count != contract.publisher_count:
            violations.append(f"PUBLISHER_COUNT:{contract.logical_name}")
        try:
            require_qos(contract.channel_class, actual.qos)
        except ValueError:
            violations.append(f"QOS_MISMATCH:{contract.logical_name}")
    return GraphAudit(not violations, tuple(sorted(set(violations))))


def require_single_vendor_writer(
    observed: Mapping[str, ObservedTopic], *, vendor_topic: str, expected_message_type: str
) -> None:
    endpoint = observed.get(vendor_topic)
    if endpoint is None:
        raise RuntimeError("vendor command topic is absent")
    if endpoint.message_types != (expected_message_type,) or endpoint.publisher_count != 1:
        raise RuntimeError("vendor command topic does not have exactly one typed writer")
