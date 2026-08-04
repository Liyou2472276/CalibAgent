"""Write-once rosbag segment lifecycle independent of the watchdog path."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class BagSegment:
    segment_id: str
    output_uri: str
    start_monotonic_ns: int
    end_monotonic_ns: int


class RecorderLifecycle:
    def __init__(self) -> None:
        self._active_id: Optional[str] = None
        self._active_uri: Optional[str] = None
        self._start_ns: Optional[int] = None
        self._used_uris: set[str] = set()

    def begin(self, segment_id: str, output_uri: str, monotonic_ns: int) -> None:
        if self._active_id is not None or not segment_id or not output_uri:
            raise RuntimeError("recorder already active or segment identity is empty")
        if output_uri in self._used_uris:
            raise RuntimeError("crash resume cannot append to an old rosbag directory")
        self._active_id = segment_id
        self._active_uri = output_uri
        self._start_ns = monotonic_ns
        self._used_uris.add(output_uri)

    def finish(self, segment_id: str, monotonic_ns: int) -> BagSegment:
        if segment_id != self._active_id or self._active_uri is None or self._start_ns is None:
            raise RuntimeError("recorder segment finish does not match the active segment")
        if monotonic_ns < self._start_ns:
            raise RuntimeError("recorder segment timestamps are reversed")
        result = BagSegment(segment_id, self._active_uri, self._start_ns, monotonic_ns)
        self._active_id = None
        self._active_uri = None
        self._start_ns = None
        return result
