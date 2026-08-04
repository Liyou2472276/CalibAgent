"""Internal CommandPacket/CommandTelemetry correlation without a vendor publisher."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class PacketView:
    boot_id: str
    sequence: int
    monotonic_ns: int
    logical: tuple[float, float, float]
    lease_id: str
    lease_deadline_ns: int


@dataclass(frozen=True)
class TelemetryView:
    boot_id: str
    sequence: int
    requested_monotonic_ns: int
    relay_receive_monotonic_ns: int
    published_monotonic_ns: int
    ack_available: bool
    ack_monotonic_ns: int
    logical: tuple[float, float, float]
    post_transform: tuple[float, float, float]
    transmitted: tuple[float, float, float]
    ack: tuple[float, float, float]
    transform_id: str
    transform_sha256: str
    accepted: bool
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class CommandReceiptView:
    boot_id: str
    sequence: int
    requested_monotonic_ns: int
    relay_receive_monotonic_ns: int
    published_monotonic_ns: int
    logical_command: tuple[float, float, float]
    post_transform_command: tuple[float, float, float]
    transmitted_command: tuple[float, float, float]
    ack_command: Optional[tuple[float, float, float]]
    ack_monotonic_ns: Optional[int]
    transform_id: str
    transform_sha256: str
    accepted: bool
    reason_codes: tuple[str, ...]


def correlate_telemetry(packet: PacketView, telemetry: TelemetryView) -> CommandReceiptView:
    values = (*packet.logical, *telemetry.logical, *telemetry.post_transform, *telemetry.transmitted)
    if not all(math.isfinite(value) for value in values):
        raise RuntimeError("command telemetry contains a non-finite command")
    if (telemetry.boot_id, telemetry.sequence, telemetry.requested_monotonic_ns) != (
        packet.boot_id,
        packet.sequence,
        packet.monotonic_ns,
    ):
        raise RuntimeError("command telemetry identity does not match its packet")
    if telemetry.logical != packet.logical:
        raise RuntimeError("relay changed the pre-transform logical command")
    if not packet.lease_id or packet.monotonic_ns >= packet.lease_deadline_ns:
        raise RuntimeError("command packet lease is empty or expired")
    times = (
        packet.monotonic_ns,
        telemetry.relay_receive_monotonic_ns,
        telemetry.published_monotonic_ns,
    )
    if not times[0] <= times[1] <= times[2]:
        raise RuntimeError("relay monotonic timestamps are out of order")
    if telemetry.ack_available:
        if telemetry.ack_monotonic_ns < telemetry.published_monotonic_ns:
            raise RuntimeError("ACK timestamp precedes publish")
        ack_command = telemetry.ack
        ack_monotonic_ns = telemetry.ack_monotonic_ns
    else:
        if telemetry.ack_monotonic_ns != 0 or telemetry.ack != (0.0, 0.0, 0.0):
            raise RuntimeError("unavailable ACK contains invented values")
        ack_command = None
        ack_monotonic_ns = None
    return CommandReceiptView(
        telemetry.boot_id,
        telemetry.sequence,
        telemetry.requested_monotonic_ns,
        telemetry.relay_receive_monotonic_ns,
        telemetry.published_monotonic_ns,
        telemetry.logical,
        telemetry.post_transform,
        telemetry.transmitted,
        ack_command,
        ack_monotonic_ns,
        telemetry.transform_id,
        telemetry.transform_sha256,
        telemetry.accepted,
        telemetry.reason_codes,
    )
