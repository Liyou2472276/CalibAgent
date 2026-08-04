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
