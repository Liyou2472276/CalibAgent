"""Pure command-boundary, R1 transform, and final wire-safety logic."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

import numpy as np

from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.contracts import AttemptIdentity, CommandIntent

ZERO_VECTOR = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class CommandEnvelope:
    lower_vx_vy_wz: tuple[float, float, float]
    upper_vx_vy_wz: tuple[float, float, float]
    maximum_linear_norm: float
    coupled_load_weights: tuple[float, float, float]
    maximum_coupled_load: float
    maximum_slew_vx_vy_wz_per_s: tuple[float, float, float]
    allowed_polygon_xy: tuple[tuple[float, float], ...]
    forbidden_polygons_xy: tuple[tuple[tuple[float, float], ...], ...]
    footprint_margin_m: float

    def __post_init__(self) -> None:
        arrays = (
            self.lower_vx_vy_wz,
            self.upper_vx_vy_wz,
            self.coupled_load_weights,
            self.maximum_slew_vx_vy_wz_per_s,
        )
        if any(len(item) != 3 or not all(math.isfinite(value) for value in item) for item in arrays):
            raise ValueError("command envelope vectors must contain three finite values")
        if any(
            low >= high
            for low, high in zip(self.lower_vx_vy_wz, self.upper_vx_vy_wz, strict=True)
        ):
            raise ValueError("command lower bounds must be below upper bounds")
        positive = (
            self.maximum_linear_norm,
            self.maximum_coupled_load,
            *self.coupled_load_weights,
            *self.maximum_slew_vx_vy_wz_per_s,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in positive):
            raise ValueError("wire limits and weights must be finite and positive")
        if not math.isfinite(self.footprint_margin_m) or self.footprint_margin_m < 0.0:
            raise ValueError("footprint margin must be finite and nonnegative")
        _validate_polygon(self.allowed_polygon_xy, "allowed polygon")
        for polygon in self.forbidden_polygons_xy:
            _validate_polygon(polygon, "forbidden polygon")


@dataclass(frozen=True)
class R1Transform:
    transform_id: str
    matrix: tuple[float, ...]
    transform_sha256: str

    @classmethod
    def create(
        cls,
        transform_id: str,
        matrix_row_major: tuple[float, ...],
        *,
        maximum_condition_number: float,
        expected_sha256: str | None = None,
    ) -> R1Transform:
        if not transform_id:
            raise ValueError("transform_id cannot be empty")
        if len(matrix_row_major) != 9:
            raise ValueError("R1 matrix must contain exactly nine row-major values")
        matrix = np.asarray(matrix_row_major, dtype=np.float64).reshape(3, 3)
        if not np.all(np.isfinite(matrix)):
            raise ValueError("R1 matrix must be finite")
        determinant = float(np.linalg.det(matrix))
        condition = float(np.linalg.cond(matrix, p=2))
        if determinant == 0.0 or not math.isfinite(condition):
            raise ValueError("R1 matrix must be invertible")
        if not math.isfinite(maximum_condition_number) or maximum_condition_number < 1.0:
            raise ValueError("maximum R1 condition number must be finite and at least one")
        if condition > maximum_condition_number:
            raise ValueError("R1 matrix condition number exceeds the frozen limit")
        digest = semantic_sha256(list(matrix_row_major))
        if expected_sha256 is not None and digest != expected_sha256:
            raise ValueError("R1 matrix semantic SHA-256 mismatch")
        return cls(transform_id, matrix_row_major, digest)

    @classmethod
    def identity(cls) -> R1Transform:
        return cls.create(
            "identity",
            (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
            maximum_condition_number=1.0,
        )

    def apply(self, model_input: tuple[float, float, float]) -> tuple[float, float, float]:
        vector = np.asarray(model_input, dtype=np.float64)
        if vector.shape != (3,) or not np.all(np.isfinite(vector)):
            raise ValueError("model_input must contain three finite values")
        transformed = np.asarray(self.matrix, dtype=np.float64).reshape(3, 3) @ vector
        return tuple(float(value) for value in transformed)  # type: ignore[return-value]


@dataclass(frozen=True)
class CommandPacket:
    monotonic_ns: int
    boot_id: str
    sequence: int
    identity: AttemptIdentity
    phase: str
    logical_command: tuple[float, float, float]
    motion_horizon_s: float
    lease_id: str
    lease_deadline_ns: int


@dataclass(frozen=True)
class CommandTelemetry:
    requested_monotonic_ns: int
    relay_receive_monotonic_ns: int
    published_monotonic_ns: int
    ack_monotonic_ns: int | None
    boot_id: str
    sequence: int
    logical_command: tuple[float, float, float]
    post_transform_command: tuple[float, float, float]
    transmitted_command: tuple[float, float, float]
    ack_command: tuple[float, float, float] | None
    transform_id: str
    transform_sha256: str
    accepted: bool
    reason_codes: tuple[str, ...]


@dataclass(frozen=True)
class RelayArmBinding:
    boot_id: str
    run_id: str
    attempt_uid: str
    authorization_sha256: str
    lease_id: str
    lease_deadline_ns: int


def _validate_polygon(polygon: tuple[tuple[float, float], ...], label: str) -> None:
    if len(polygon) < 3:
        raise ValueError(f"{label} requires at least three vertices")
    if any(len(point) != 2 or not all(math.isfinite(value) for value in point) for point in polygon):
        raise ValueError(f"{label} vertices must be finite xy pairs")


def _point_in_polygon(point: tuple[float, float], polygon: tuple[tuple[float, float], ...]) -> bool:
    x, y = point
    inside = False
    previous = polygon[-1]
    for current in polygon:
        x1, y1 = previous
        x2, y2 = current
        crosses = (y1 > y) != (y2 > y)
        if crosses:
            intersection_x = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < intersection_x:
                inside = not inside
        previous = current
    return inside


def _distance_to_segment(
    point: tuple[float, float], start: tuple[float, float], end: tuple[float, float]
) -> float:
    point_array = np.asarray(point, dtype=np.float64)
    start_array = np.asarray(start, dtype=np.float64)
    direction = np.asarray(end, dtype=np.float64) - start_array
    denominator = float(direction @ direction)
    if denominator == 0.0:
        return float(np.linalg.norm(point_array - start_array))
    fraction = float(np.clip(((point_array - start_array) @ direction) / denominator, 0.0, 1.0))
    return float(np.linalg.norm(point_array - (start_array + fraction * direction)))


def _minimum_edge_distance(
    point: tuple[float, float], polygon: tuple[tuple[float, float], ...]
) -> float:
    return min(
        _distance_to_segment(point, polygon[index - 1], polygon[index])
        for index in range(len(polygon))
    )


def _workspace_safe(
    pose_se2: tuple[float, float, float],
    command: tuple[float, float, float],
    horizon_s: float,
    envelope: CommandEnvelope,
) -> bool:
    if not all(math.isfinite(value) for value in (*pose_se2, horizon_s)) or horizon_s < 0.0:
        return False
    x, y, yaw = pose_se2
    vx, vy, _ = command
    for fraction in np.linspace(0.0, 1.0, 21):
        elapsed = float(fraction) * horizon_s
        projected = (
            x + elapsed * (math.cos(yaw) * vx - math.sin(yaw) * vy),
            y + elapsed * (math.sin(yaw) * vx + math.cos(yaw) * vy),
        )
        if not _point_in_polygon(projected, envelope.allowed_polygon_xy):
            return False
        if _minimum_edge_distance(projected, envelope.allowed_polygon_xy) < envelope.footprint_margin_m:
            return False
        for forbidden in envelope.forbidden_polygons_xy:
            if _point_in_polygon(projected, forbidden) or _minimum_edge_distance(
                projected, forbidden
            ) < envelope.footprint_margin_m:
                return False
    return True


def trial_remaining_equivalent_motion_s(
    phase: Literal["RAMP_IN", "SETTLE", "MEASURE", "RAMP_OUT", "DONE"],
    phase_elapsed_s: float,
    *,
    ramp_in_s: float = 0.6,
    settle_s: float = 0.8,
    measure_s: float = 2.0,
    ramp_out_s: float = 0.6,
) -> float:
    """Return the exact remaining integral of the frozen command scale."""

    durations = (ramp_in_s, settle_s, measure_s, ramp_out_s)
    if not all(math.isfinite(value) and value > 0.0 for value in durations):
        raise ValueError("trial phase durations must be finite and positive")
    if not math.isfinite(phase_elapsed_s) or phase_elapsed_s < 0.0:
        raise ValueError("phase elapsed time must be finite and nonnegative")
    full_ramp_in = ramp_in_s / 2.0
    full_ramp_out = ramp_out_s / 2.0
    if phase == "RAMP_IN":
        elapsed = min(phase_elapsed_s, ramp_in_s)
        remaining_ramp = full_ramp_in - elapsed * elapsed / (2.0 * ramp_in_s)
        return remaining_ramp + settle_s + measure_s + full_ramp_out
    if phase == "SETTLE":
        return max(settle_s - phase_elapsed_s, 0.0) + measure_s + full_ramp_out
    if phase == "MEASURE":
        return max(measure_s - phase_elapsed_s, 0.0) + full_ramp_out
    if phase == "RAMP_OUT":
        elapsed = min(phase_elapsed_s, ramp_out_s)
        return max(full_ramp_out - elapsed + elapsed * elapsed / (2.0 * ramp_out_s), 0.0)
    if phase == "DONE":
        return 0.0
    raise ValueError(f"unsupported trial phase: {phase}")


class RelayCommandLane:
    """Single-writer relay model with a priority zero lane and wire history."""

    def __init__(
        self,
        *,
        boot_id: str,
        envelope: CommandEnvelope,
        transform: R1Transform | None = None,
    ) -> None:
        if not boot_id:
            raise ValueError("boot_id cannot be empty")
        self.boot_id = boot_id
        self.envelope = envelope
        self.transform = transform if transform is not None else R1Transform.identity()
        self.state = "DISARMED"
        self.binding: RelayArmBinding | None = None
        self.last_sequence = 0
        self.last_wire_command = ZERO_VECTOR
        self.last_publish_monotonic_ns: int | None = None
        self.zero_publish_count = 0
        self.latch_reason: str | None = None

    def activate_transform(
        self, transform: R1Transform, *, zero_confirmed: bool, motion_inhibited: bool
    ) -> None:
        if self.state != "DISARMED" or not zero_confirmed or not motion_inhibited:
            raise RuntimeError("transform activation requires zero-confirmed DISARMED inhibition")
        self.transform = transform

    def arm(self, binding: RelayArmBinding, *, now_ns: int) -> None:
        if self.state != "DISARMED" or self.binding is not None:
            raise RuntimeError("relay can arm only from an unbound DISARMED state")
        if binding.boot_id != self.boot_id or binding.lease_deadline_ns <= now_ns:
            raise RuntimeError("relay arm binding is stale or belongs to another boot")
        self.binding = binding
        self.state = "ARMED_IDLE"
        self.last_wire_command = ZERO_VECTOR
        self.last_publish_monotonic_ns = now_ns

    def begin_execution(self, identity: AttemptIdentity) -> None:
        if self.state != "ARMED_IDLE" or self.binding is None:
            raise RuntimeError("relay is not ARMED_IDLE")
        if (identity.run_id, identity.attempt_uid) != (
            self.binding.run_id,
            self.binding.attempt_uid,
        ):
            raise RuntimeError("attempt identity does not match the armed relay binding")
        self.state = "EXECUTING"

    def publish_zero(self, *, now_ns: int, reason: str) -> CommandTelemetry:
        self.zero_publish_count += 1
        self.last_wire_command = ZERO_VECTOR
        self.last_publish_monotonic_ns = now_ns
        return CommandTelemetry(
            requested_monotonic_ns=now_ns,
            relay_receive_monotonic_ns=now_ns,
            published_monotonic_ns=now_ns,
            ack_monotonic_ns=None,
            boot_id=self.boot_id,
            sequence=self.last_sequence,
            logical_command=ZERO_VECTOR,
            post_transform_command=ZERO_VECTOR,
            transmitted_command=ZERO_VECTOR,
            ack_command=None,
            transform_id=self.transform.transform_id,
            transform_sha256=self.transform.transform_sha256,
            accepted=True,
            reason_codes=(reason,),
        )

    def _reject(
        self,
        packet: CommandPacket,
        *,
        now_ns: int,
        post_transform: tuple[float, float, float],
        reason: str,
    ) -> CommandTelemetry:
        self.latch_reason = reason
        self.state = "SAFETY_ABORT_LATCHED"
        self.zero_publish_count += 1
        self.last_wire_command = ZERO_VECTOR
        self.last_publish_monotonic_ns = now_ns
        return CommandTelemetry(
            requested_monotonic_ns=packet.monotonic_ns,
            relay_receive_monotonic_ns=now_ns,
            published_monotonic_ns=now_ns,
            ack_monotonic_ns=None,
            boot_id=self.boot_id,
            sequence=packet.sequence,
            logical_command=packet.logical_command,
            post_transform_command=post_transform,
            transmitted_command=ZERO_VECTOR,
            ack_command=None,
            transform_id=self.transform.transform_id,
            transform_sha256=self.transform.transform_sha256,
            accepted=False,
            reason_codes=(reason,),
        )

    def process(
        self,
        packet: CommandPacket,
        *,
        now_ns: int,
        reference_pose_se2: tuple[float, float, float],
    ) -> CommandTelemetry:
        if packet.logical_command == ZERO_VECTOR:
            return self.publish_zero(now_ns=now_ns, reason="ZERO_PRIORITY")
        post_transform = ZERO_VECTOR
        binding = self.binding
        if self.state != "EXECUTING" or binding is None:
            return self._reject(
                packet, now_ns=now_ns, post_transform=post_transform, reason="COMMAND_NOT_AUTHORIZED"
            )
        if packet.boot_id != self.boot_id or binding.boot_id != self.boot_id:
            return self._reject(
                packet, now_ns=now_ns, post_transform=post_transform, reason="BOOT_ID_MISMATCH"
            )
        if (packet.identity.run_id, packet.identity.attempt_uid) != (
            binding.run_id,
            binding.attempt_uid,
        ):
            return self._reject(
                packet, now_ns=now_ns, post_transform=post_transform, reason="ATTEMPT_IDENTITY_MISMATCH"
            )
        if packet.lease_id != binding.lease_id:
            return self._reject(
                packet, now_ns=now_ns, post_transform=post_transform, reason="LEASE_ID_MISMATCH"
            )
        if (
            packet.lease_deadline_ns > binding.lease_deadline_ns
            or packet.lease_deadline_ns <= now_ns
            or binding.lease_deadline_ns <= now_ns
        ):
            return self._reject(
                packet, now_ns=now_ns, post_transform=post_transform, reason="COMMAND_LEASE_EXPIRED"
            )
        if packet.sequence <= self.last_sequence:
            return self._reject(
                packet, now_ns=now_ns, post_transform=post_transform, reason="COMMAND_SEQUENCE_INVALID"
            )
        if packet.monotonic_ns > now_ns:
            return self._reject(
                packet, now_ns=now_ns, post_transform=post_transform, reason="COMMAND_TIME_INVALID"
            )
        if not math.isfinite(packet.motion_horizon_s) or packet.motion_horizon_s < 0.0:
            return self._reject(
                packet, now_ns=now_ns, post_transform=post_transform, reason="COMMAND_HORIZON_INVALID"
            )
        try:
            post_transform = self.transform.apply(packet.logical_command)
        except ValueError:
            return self._reject(
                packet, now_ns=now_ns, post_transform=ZERO_VECTOR, reason="WIRE_COMMAND_OUT_OF_ENVELOPE"
            )
        if any(
            value < low or value > high
            for value, low, high in zip(
                post_transform,
                self.envelope.lower_vx_vy_wz,
                self.envelope.upper_vx_vy_wz,
                strict=True,
            )
        ):
            return self._reject(
                packet,
                now_ns=now_ns,
                post_transform=post_transform,
                reason="WIRE_COMMAND_OUT_OF_ENVELOPE",
            )
        if math.hypot(post_transform[0], post_transform[1]) > self.envelope.maximum_linear_norm:
            return self._reject(
                packet,
                now_ns=now_ns,
                post_transform=post_transform,
                reason="WIRE_COMMAND_OUT_OF_ENVELOPE",
            )
        coupled_load = math.fsum(
            abs(value) * weight
            for value, weight in zip(
                post_transform, self.envelope.coupled_load_weights, strict=True
            )
        )
        if coupled_load > self.envelope.maximum_coupled_load:
            return self._reject(
                packet,
                now_ns=now_ns,
                post_transform=post_transform,
                reason="WIRE_COMMAND_OUT_OF_ENVELOPE",
            )
        if self.last_publish_monotonic_ns is None or now_ns <= self.last_publish_monotonic_ns:
            return self._reject(
                packet, now_ns=now_ns, post_transform=post_transform, reason="COMMAND_TIME_INVALID"
            )
        elapsed_s = (now_ns - self.last_publish_monotonic_ns) / 1_000_000_000
        if any(
            abs(value - previous) > maximum_slew * elapsed_s + 1e-12
            for value, previous, maximum_slew in zip(
                post_transform,
                self.last_wire_command,
                self.envelope.maximum_slew_vx_vy_wz_per_s,
                strict=True,
            )
        ):
            return self._reject(
                packet,
                now_ns=now_ns,
                post_transform=post_transform,
                reason="WIRE_COMMAND_OUT_OF_ENVELOPE",
            )
        if not _workspace_safe(
            reference_pose_se2, post_transform, packet.motion_horizon_s, self.envelope
        ):
            return self._reject(
                packet,
                now_ns=now_ns,
                post_transform=post_transform,
                reason="WORKSPACE_LIMIT",
            )
        self.last_sequence = packet.sequence
        self.last_wire_command = post_transform
        self.last_publish_monotonic_ns = now_ns
        return CommandTelemetry(
            requested_monotonic_ns=packet.monotonic_ns,
            relay_receive_monotonic_ns=now_ns,
            published_monotonic_ns=now_ns,
            ack_monotonic_ns=None,
            boot_id=self.boot_id,
            sequence=packet.sequence,
            logical_command=packet.logical_command,
            post_transform_command=post_transform,
            transmitted_command=post_transform,
            ack_command=None,
            transform_id=self.transform.transform_id,
            transform_sha256=self.transform.transform_sha256,
            accepted=True,
            reason_codes=(),
        )


def packet_from_intent(
    identity: AttemptIdentity,
    intent: CommandIntent,
    *,
    monotonic_ns: int,
    boot_id: str,
    sequence: int,
    lease_id: str,
    lease_deadline_ns: int,
) -> CommandPacket:
    """Build a wire packet exclusively from the pre-R1 model_input layer."""

    return CommandPacket(
        monotonic_ns=monotonic_ns,
        boot_id=boot_id,
        sequence=sequence,
        identity=identity,
        phase=intent.phase,
        logical_command=(intent.model_input.vx, intent.model_input.vy, intent.model_input.wz),
        motion_horizon_s=intent.motion_horizon_s,
        lease_id=lease_id,
        lease_deadline_ns=lease_deadline_ns,
    )
