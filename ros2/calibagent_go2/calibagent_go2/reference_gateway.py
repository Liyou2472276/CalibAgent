"""Mechanical ReferenceState wire projection."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol


class ReferenceMessage(Protocol):
    source_timestamp_ns: int
    receive_timestamp_ns: int
    receive_monotonic_ns: int
    frame_id: str
    child_frame_id: str
    x: float
    y: float
    yaw: float
    covariance_se2: list[float]
    tracking_state: str
    valid: bool


@dataclass(frozen=True)
class ReferenceSampleView:
    source_timestamp_ns: int
    receive_timestamp_ns: int
    monotonic_ns: int
    frame_id: str
    child_frame_id: str
    pose_se2: tuple[float, float, float]
    covariance_se2: tuple[float, ...]
    tracking_state: str


def project_reference(message: ReferenceMessage) -> ReferenceSampleView:
    if not message.valid or len(message.covariance_se2) != 9:
        raise RuntimeError("independent reference is invalid or has malformed covariance")
    return ReferenceSampleView(
        message.source_timestamp_ns,
        message.receive_timestamp_ns,
        message.receive_monotonic_ns,
        message.frame_id,
        message.child_frame_id,
        (message.x, message.y, message.yaw),
        tuple(message.covariance_se2),
        message.tracking_state,
    )
