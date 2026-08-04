from __future__ import annotations

from dataclasses import replace

import pytest

from calibagent.hardware.go2.fake import (
    FakeIndependentReferenceReader,
    FakeSnapshotReader,
)
from calibagent.hardware.go2.state_reader import (
    LockedSensorSnapshotReader,
    SnapshotLimits,
)


def test_fake_reference_reader_is_causal_and_preserves_order(reference_factory) -> None:
    reader = FakeIndependentReferenceReader()
    for index in range(3):
        reader.append(reference_factory(index))
    assert reader.latest(20_002_000) == reader.samples[1]
    assert reader.window(10_000_000, 40_002_000) == tuple(reader.samples[1:3])


def test_fake_reference_reader_rejects_nonmonotonic_append(reference_factory) -> None:
    reader = FakeIndependentReferenceReader([reference_factory(2)])
    with pytest.raises(ValueError, match="monotonic"):
        reader.append(reference_factory(1))


def test_fake_reference_reader_rejects_empty_or_reversed_queries(reference_factory) -> None:
    reader = FakeIndependentReferenceReader()
    with pytest.raises(LookupError, match="no causal"):
        reader.latest(10)
    reader.append(reference_factory(1))
    with pytest.raises(ValueError, match="ordered"):
        reader.window(20, 10)


def rich_state(reference_factory, onboard_factory, health_factory, cut_ns: int):
    limits = SnapshotLimits(100, 100, 100, 100, 100, 10, 10, 0.04)
    reader = LockedSensorSnapshotReader(limits)
    for index in range(3):
        reader.push_reference(reference_factory(index, pose=(0.01 * index, 0.0, 0.0)))
        reader.push_onboard(onboard_factory(index))
        reader.push_health(health_factory(index))
    reader.update_runner_heartbeat(40_002_000)
    reader.update_clock_sync(offset_ms=0.0, locked=True)
    return replace(reader.latest_cut(40_002_200), cut_monotonic_ns=cut_ns)


def test_fake_snapshot_reader_returns_latest_causal_cut(
    reference_factory, onboard_factory, health_factory
) -> None:
    first = rich_state(reference_factory, onboard_factory, health_factory, 100)
    second = replace(first, cut_monotonic_ns=200)
    reader = FakeSnapshotReader([first, second])
    assert reader.latest_cut(150) == first
    assert reader.requested_cuts == [150]


def test_fake_snapshot_reader_rejects_nonmonotonic_append(
    reference_factory, onboard_factory, health_factory
) -> None:
    state = rich_state(reference_factory, onboard_factory, health_factory, 100)
    reader = FakeSnapshotReader([state])
    with pytest.raises(ValueError, match="monotonic"):
        reader.append(state)


def test_fake_snapshot_reader_rejects_empty_causal_cut() -> None:
    reader = FakeSnapshotReader()
    with pytest.raises(LookupError, match="no causal"):
        reader.latest_cut(100)
