"""Frozen P8 trial timing and scientific lifecycle replay helpers."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Literal

from calibagent.core.runtime import RuntimeEvent, TrialStateMachine
from calibagent.interfaces.types import TrialPolicy

PhysicalPhase = Literal["RAMP_IN", "EXCITE", "MEASURE", "RAMP_OUT"]

PHYSICAL_PHASE_TRACE = (
    "PRECHECK_PASSED",
    "RAMP_REACHED",
    "SETTLED",
    "MEASUREMENT_COMPLETE",
    "RAMPED_OUT",
)

_PHASES: tuple[tuple[PhysicalPhase, str], ...] = (
    ("RAMP_IN", "ramp_in_s"),
    ("EXCITE", "settle_s"),
    ("MEASURE", "measure_s"),
    ("RAMP_OUT", "ramp_out_s"),
)


@dataclass(frozen=True)
class AbsolutePhase:
    name: PhysicalPhase
    start_deadline_ns: int
    end_deadline_ns: int
    deadlines_ns: tuple[int, ...]


def _policy_values(policy: TrialPolicy) -> tuple[float, ...]:
    return (
        policy.ramp_in_s,
        policy.settle_s,
        policy.measure_s,
        policy.ramp_out_s,
        policy.sample_rate_hz,
    )


def validate_frozen_policy(policy: TrialPolicy, frozen: TrialPolicy) -> None:
    if not all(math.isfinite(value) and value > 0.0 for value in _policy_values(policy)):
        raise ValueError("trial policy values must be finite and positive")
    if policy != frozen:
        raise ValueError("trial policy differs from the frozen trial policy")


def absolute_profile(start_ns: int, policy: TrialPolicy) -> tuple[AbsolutePhase, ...]:
    """Build one non-overlapping half-open tick grid from an absolute origin."""

    if start_ns < 0:
        raise ValueError("profile start must be a nonnegative monotonic timestamp")
    values = _policy_values(policy)
    if not all(math.isfinite(value) and value > 0.0 for value in values):
        raise ValueError("trial policy values must be finite and positive")
    rate_hz = policy.sample_rate_hz
    period_ns_float = 1_000_000_000 / rate_hz
    period_ns = round(period_ns_float)
    if not math.isclose(period_ns_float, period_ns, rel_tol=0.0, abs_tol=1e-9):
        raise ValueError("sample rate must map to an integer nanosecond period")
    phases: list[AbsolutePhase] = []
    cursor_ns = start_ns
    for name, field in _PHASES:
        duration_s = float(getattr(policy, field))
        tick_count_float = duration_s * rate_hz
        tick_count = round(tick_count_float)
        if not math.isclose(tick_count_float, tick_count, rel_tol=0.0, abs_tol=1e-12):
            raise ValueError("each trial phase must contain an integer number of ticks")
        end_ns = cursor_ns + tick_count * period_ns
        deadlines = tuple(cursor_ns + index * period_ns for index in range(tick_count))
        phases.append(AbsolutePhase(name, cursor_ns, end_ns, deadlines))
        cursor_ns = end_ns
    return tuple(phases)


def phase_command_scale(phase: str, elapsed_s: float, policy: TrialPolicy) -> float:
    if not math.isfinite(elapsed_s) or elapsed_s < 0.0:
        raise ValueError("phase elapsed time must be finite and nonnegative")
    if phase == "RAMP_IN":
        return min(elapsed_s / policy.ramp_in_s, 1.0)
    if phase in {"EXCITE", "MEASURE"}:
        return 1.0
    if phase == "RAMP_OUT":
        return max(1.0 - elapsed_s / policy.ramp_out_s, 0.0)
    raise ValueError(f"unsupported physical phase: {phase}")


def replay_physical_phase_trace(
    trace: Sequence[str], *, update_enabled: bool
) -> TrialStateMachine:
    """Validate physical evidence and replay it into a fresh scientific machine."""

    if tuple(trace) != PHYSICAL_PHASE_TRACE:
        raise ValueError("physical phase trace is incomplete or out of order")
    machine = TrialStateMachine()
    for event in (
        RuntimeEvent.PRECHECK_PASSED,
        RuntimeEvent.RAMP_REACHED,
        RuntimeEvent.SETTLED,
        RuntimeEvent.MEASUREMENT_COMPLETE,
        RuntimeEvent.RAMPED_OUT,
    ):
        machine.apply(event)
    if update_enabled:
        machine.apply(RuntimeEvent.OBSERVATION_VALID)
        machine.apply(RuntimeEvent.MODEL_UPDATED)
    else:
        machine.apply(RuntimeEvent.OBSERVATION_RECORDED_NO_UPDATE)
    return machine
