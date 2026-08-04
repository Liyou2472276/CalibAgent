"""Recorder-only SHIFT changeover marker gate."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ShiftMarkerView:
    changeover_uid: str
    changeover_kind: str
    phase: str
    result_event_sha256: str


def validate_recorder_only_marker(marker: ShiftMarkerView, subscriptions: tuple[str, ...]) -> None:
    if marker.changeover_kind not in {"APPLY", "RESTORE", "RECOVER_NOMINAL"}:
        raise ValueError("changeover marker kind is invalid")
    if marker.phase not in {"precheck", "actuate", "postcheck"}:
        raise ValueError("changeover marker phase is invalid")
    if not marker.changeover_uid or len(marker.result_event_sha256) != 64:
        raise ValueError("changeover marker identity/hash is invalid")
    forbidden = {"shift_id", "context_stage", "command_transform", "changeover_marker"}
    if forbidden.intersection(subscriptions):
        raise RuntimeError("blind detector subscription leaks a SHIFT ground-truth channel")
