"""Pure P8 real-run evaluation guards; this module never imports ROS."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass


@dataclass(frozen=True)
class GateSummary:
    attempted: int
    valid: int
    serious_safety_events: int
    valid_ratio: float
    passed: bool


def summarize_gate(
    validity: Sequence[bool], *, serious_safety_events: int, minimum_valid_ratio: float
) -> GateSummary:
    """Compute a fail-closed aggregate without dropping invalid observations."""

    if not validity:
        raise ValueError("evaluation requires at least one planned observation")
    if serious_safety_events < 0:
        raise ValueError("serious safety-event count cannot be negative")
    if not math.isfinite(minimum_valid_ratio) or not 0.0 <= minimum_valid_ratio <= 1.0:
        raise ValueError("minimum valid ratio must be finite and within [0, 1]")
    valid = sum(validity)
    ratio = valid / len(validity)
    return GateSummary(
        attempted=len(validity),
        valid=valid,
        serious_safety_events=serious_safety_events,
        valid_ratio=ratio,
        passed=ratio >= minimum_valid_ratio and serious_safety_events == 0,
    )
