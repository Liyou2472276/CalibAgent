from __future__ import annotations

import pytest

from calibagent.hardware.go2.clock import FakeMonotonicClock, SystemMonotonicClock


def test_fake_clock_advances_only_when_explicitly_requested() -> None:
    clock = FakeMonotonicClock(10)
    assert clock.now_ns() == clock.now_ns() == 10
    assert clock.advance_ns(5) == 15
    assert clock.advance_s(0.000000002) == 17


@pytest.mark.parametrize("operation", ["advance_ns", "advance_s", "set_ns"])
def test_fake_clock_rejects_backwards_time(operation: str) -> None:
    clock = FakeMonotonicClock(10)
    argument: int | float = -1 if operation != "set_ns" else 9
    with pytest.raises(ValueError, match="backwards"):
        getattr(clock, operation)(argument)


def test_system_clock_is_monotonic() -> None:
    clock = SystemMonotonicClock()
    first = clock.now_ns()
    second = clock.now_ns()
    assert second >= first > 0


def test_fake_clock_absolute_deadline_advances_once_and_rejects_missed_deadline() -> None:
    clock = FakeMonotonicClock(10)
    clock.sleep_until_ns(20)
    assert clock.now_ns() == 20
    with pytest.raises(RuntimeError, match="missed"):
        clock.sleep_until_ns(19)
    with pytest.raises(ValueError, match="negative"):
        clock.sleep_until_ns(-1)


def test_clock_constructors_and_system_deadline_validate_negative_time() -> None:
    with pytest.raises(ValueError, match="negative"):
        FakeMonotonicClock(-1)
    with pytest.raises(ValueError, match="negative"):
        SystemMonotonicClock().sleep_until_ns(-1)


def test_system_clock_sleeps_only_until_absolute_deadline(monkeypatch) -> None:
    readings = iter((0, 10))
    sleeps: list[float] = []
    monkeypatch.setattr("calibagent.hardware.go2.clock.time.monotonic_ns", lambda: next(readings))
    monkeypatch.setattr("calibagent.hardware.go2.clock.time.sleep", sleeps.append)

    SystemMonotonicClock().sleep_until_ns(10)

    assert sleeps == [pytest.approx(1e-8)]
