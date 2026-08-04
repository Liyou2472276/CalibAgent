"""Fail-closed P8 contracts and pure helpers for the Unitree Go2 integration."""

from calibagent.hardware.go2.clock import SystemMonotonicClock
from calibagent.hardware.go2.contracts import AttemptIdentity, RichRobotState

__all__ = ["AttemptIdentity", "RichRobotState", "SystemMonotonicClock"]
