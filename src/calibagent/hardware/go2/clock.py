"""Monotonic clocks used for P8 safety, ordering, leases, and tests."""

from __future__ import annotations

import time
from dataclasses import dataclass
from threading import Lock


class SystemMonotonicClock:
    """CLOCK_MONOTONIC-backed production clock."""

    def now_ns(self) -> int:
        return time.monotonic_ns()

    def sleep_until_ns(self, deadline_ns: int) -> None:
        if deadline_ns < 0:
            raise ValueError("monotonic deadline cannot be negative")
        while True:
            remaining_ns = deadline_ns - time.monotonic_ns()
            if remaining_ns <= 0:
                return
            time.sleep(remaining_ns / 1_000_000_000)


@dataclass
class FakeMonotonicClock:
    """Deterministic, thread-safe clock that never advances implicitly."""

    initial_ns: int = 0

    def __post_init__(self) -> None:
        if self.initial_ns < 0:
            raise ValueError("initial monotonic time cannot be negative")
        self._now_ns = self.initial_ns
        self._lock = Lock()

    def now_ns(self) -> int:
        with self._lock:
            return self._now_ns

    def advance_ns(self, delta_ns: int) -> int:
        if delta_ns < 0:
            raise ValueError("monotonic clock cannot move backwards")
        with self._lock:
            self._now_ns += delta_ns
            return self._now_ns

    def advance_s(self, delta_s: float) -> int:
        if delta_s < 0.0:
            raise ValueError("monotonic clock cannot move backwards")
        delta_ns = round(delta_s * 1_000_000_000)
        return self.advance_ns(delta_ns)

    def set_ns(self, value_ns: int) -> None:
        with self._lock:
            if value_ns < self._now_ns:
                raise ValueError("monotonic clock cannot move backwards")
            self._now_ns = value_ns

    def sleep_until_ns(self, deadline_ns: int) -> None:
        if deadline_ns < 0:
            raise ValueError("monotonic deadline cannot be negative")
        with self._lock:
            if deadline_ns < self._now_ns:
                raise RuntimeError("absolute monotonic deadline was missed")
            self._now_ns = deadline_ns
