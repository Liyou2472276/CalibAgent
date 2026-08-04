"""Frozen P8 QoS classes; numeric deadline/liveliness values come from topic_map."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class QosContract:
    reliability: str
    durability: str
    history: str
    depth: int


COMMAND_QOS = QosContract("reliable", "volatile", "keep_last", 1)
STATE_QOS = QosContract("best_effort", "volatile", "keep_last", 5)
EVENT_QOS = QosContract("reliable", "transient_local", "keep_last", 100)

QOS_BY_CHANNEL_CLASS = {
    "command": COMMAND_QOS,
    "telemetry": COMMAND_QOS,
    "heartbeat": COMMAND_QOS,
    "status": COMMAND_QOS,
    "reference": STATE_QOS,
    "robot_health": STATE_QOS,
    "safety_event": EVENT_QOS,
    "experiment_marker": EVENT_QOS,
    "navigation_marker": EVENT_QOS,
    "changeover_marker": EVENT_QOS,
}


def require_qos(channel_class: str, observed: QosContract) -> None:
    expected = QOS_BY_CHANNEL_CLASS.get(channel_class)
    if expected is None or observed != expected:
        raise ValueError(f"QoS differs for channel class {channel_class!r}")
