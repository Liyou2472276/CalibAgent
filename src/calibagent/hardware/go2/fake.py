"""Deterministic P8 fakes used by unit, integration, replay, and ROS graph tests."""

from __future__ import annotations

from dataclasses import dataclass, field

from calibagent.hardware.go2.clock import FakeMonotonicClock
from calibagent.hardware.go2.contracts import ReferenceSample, RichRobotState


@dataclass
class FakeIndependentReferenceReader:
    samples: list[ReferenceSample] = field(default_factory=list)

    def append(self, sample: ReferenceSample) -> None:
        if self.samples and sample.monotonic_ns <= self.samples[-1].monotonic_ns:
            raise ValueError("fake reference samples must be monotonic")
        self.samples.append(sample)

    def latest(self, now_ns: int) -> ReferenceSample:
        eligible = [sample for sample in self.samples if sample.monotonic_ns <= now_ns]
        if not eligible:
            raise LookupError("no causal reference sample is available")
        return eligible[-1]

    def window(self, start_monotonic_ns: int, end_monotonic_ns: int) -> tuple[ReferenceSample, ...]:
        if end_monotonic_ns < start_monotonic_ns:
            raise ValueError("reference window must be ordered")
        return tuple(
            sample
            for sample in self.samples
            if start_monotonic_ns <= sample.monotonic_ns <= end_monotonic_ns
        )


@dataclass
class FakeSnapshotReader:
    states: list[RichRobotState] = field(default_factory=list)
    requested_cuts: list[int] = field(default_factory=list)

    def append(self, state: RichRobotState) -> None:
        if self.states and state.cut_monotonic_ns <= self.states[-1].cut_monotonic_ns:
            raise ValueError("fake rich states must be monotonic")
        self.states.append(state)

    def latest_cut(self, cut_monotonic_ns: int) -> RichRobotState:
        self.requested_cuts.append(cut_monotonic_ns)
        eligible = [state for state in self.states if state.cut_monotonic_ns <= cut_monotonic_ns]
        if not eligible:
            raise LookupError("no causal rich state is available")
        return eligible[-1]


__all__ = ["FakeIndependentReferenceReader", "FakeMonotonicClock", "FakeSnapshotReader"]
