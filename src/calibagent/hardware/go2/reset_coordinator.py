"""Immutable reset challenges and compare-and-swap coordination helpers."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Literal

from calibagent.hardware.go2.canonical import semantic_sha256

ResetMode = Literal["technical-ack", "safety-reset"]


class ResetConflict(RuntimeError):
    """The watchdog state changed after the human reset challenge was signed."""


@dataclass(frozen=True)
class ResetChallenge:
    robot_id: str
    run_id: str
    dataset_role: Literal["DEV", "CONFIRM"]
    mode: ResetMode
    boot_id: str
    state_sequence: int
    state_sha256: str
    latch_reason: str
    stationary: bool
    zero_confirmed: bool
    quota_state_sha256: str
    operator_gate_tail_sha256: str

    def __post_init__(self) -> None:
        for field in (self.state_sha256, self.quota_state_sha256, self.operator_gate_tail_sha256):
            if len(field) != 64 or any(character not in "0123456789abcdef" for character in field):
                raise ValueError("reset challenge hashes must be lowercase SHA-256")
        if self.state_sequence < 0 or not self.boot_id or not self.latch_reason:
            raise ValueError("reset challenge identity is incomplete")
        if not self.stationary or not self.zero_confirmed:
            raise ValueError("reset challenge requires stationary, confirmed-zero state")

    @property
    def challenge_sha256(self) -> str:
        return semantic_sha256(asdict(self))


def require_unchanged(expected: ResetChallenge, observed: ResetChallenge) -> None:
    """Reject stale approvals instead of redirecting them to a newer latch state."""

    if expected != observed or expected.challenge_sha256 != observed.challenge_sha256:
        raise ResetConflict("watchdog reset target changed; prepare a new approval request")
