from __future__ import annotations

import numpy as np
import pytest

from calibagent.core.runtime import RuntimeEvent
from calibagent.hardware.go2.trial_executor import (
    PHYSICAL_PHASE_TRACE,
    absolute_profile,
    phase_command_scale,
    replay_physical_phase_trace,
)
from calibagent.interfaces.types import TrialPolicy


def test_absolute_profile_uses_half_open_integer_tick_grids() -> None:
    policy = TrialPolicy(sample_rate_hz=10.0)
    phases = absolute_profile(1_000_000_000, policy)

    assert [phase.name for phase in phases] == ["RAMP_IN", "EXCITE", "MEASURE", "RAMP_OUT"]
    assert [len(phase.deadlines_ns) for phase in phases] == [6, 8, 20, 6]
    assert phases[0].deadlines_ns[0] == 1_000_000_000
    assert phases[0].deadlines_ns[-1] == 1_500_000_000
    assert phases[1].deadlines_ns[0] == 1_600_000_000
    assert phases[-1].end_deadline_ns == 5_000_000_000
    assert len({tick for phase in phases for tick in phase.deadlines_ns}) == 40


@pytest.mark.parametrize(
    ("phase", "elapsed_s", "expected"),
    [
        ("RAMP_IN", 0.0, 0.0),
        ("RAMP_IN", 0.3, 0.5),
        ("EXCITE", 0.4, 1.0),
        ("MEASURE", 1.0, 1.0),
        ("RAMP_OUT", 0.0, 1.0),
        ("RAMP_OUT", 0.3, 0.5),
    ],
)
def test_phase_command_scale_is_frozen(phase: str, elapsed_s: float, expected: float) -> None:
    assert phase_command_scale(phase, elapsed_s, TrialPolicy()) == pytest.approx(expected)


def test_physical_trace_replay_supports_recorded_no_update_without_fake_update() -> None:
    machine = replay_physical_phase_trace(PHYSICAL_PHASE_TRACE, update_enabled=False)

    assert machine.transitions[-1].event is RuntimeEvent.OBSERVATION_RECORDED_NO_UPDATE
    assert all(transition.event is not RuntimeEvent.MODEL_UPDATED for transition in machine.transitions)


def test_physical_trace_replay_rejects_missing_or_reordered_events() -> None:
    with pytest.raises(ValueError, match="physical phase trace"):
        replay_physical_phase_trace(PHYSICAL_PHASE_TRACE[:-1], update_enabled=True)
    reordered = list(PHYSICAL_PHASE_TRACE)
    reordered[1], reordered[2] = reordered[2], reordered[1]
    with pytest.raises(ValueError, match="physical phase trace"):
        replay_physical_phase_trace(tuple(reordered), update_enabled=True)


def test_profile_rejects_nonintegral_tick_count_and_nonfinite_policy() -> None:
    with pytest.raises(ValueError, match="integer number of ticks"):
        absolute_profile(0, TrialPolicy(ramp_in_s=0.65, sample_rate_hz=10.0))
    with pytest.raises(ValueError, match="finite"):
        absolute_profile(0, TrialPolicy(sample_rate_hz=np.nan))
    with pytest.raises(ValueError, match="nonnegative"):
        absolute_profile(-1, TrialPolicy())
    with pytest.raises(ValueError, match="nanosecond period"):
        absolute_profile(0, TrialPolicy(sample_rate_hz=3.0))
    with pytest.raises(ValueError, match="finite"):
        phase_command_scale("MEASURE", np.nan, TrialPolicy())
    with pytest.raises(ValueError, match="unsupported"):
        phase_command_scale("UNKNOWN", 0.0, TrialPolicy())
